"""넘어짐 보조 지표 (experiment_design 4.6, E6).

평소에는 포즈 모델을 켜지 않고(Lewandowski et al. RO-MAN 2017), 추적이 HOLDING 이상으로
떨어졌거나 사람 박스가 급격히 낮아질 때만 활성화한다.
2초 창에서 score > theta가 1초 유지되면 '넘어짐 의심', 10초 안에 회복 없으면 SOS 연계.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np

from mr_person.ekf_fusion import STATE_HOLDING, STATE_LOST, STATE_SEARCHING


@dataclass
class FallConfig:
    score_threshold: float = 0.55
    window_s: float = 2.0
    persist_s: float = 1.0
    sos_no_recovery_s: float = 10.0
    aspect_ratio_thresh: float = 1.10     # width / height 역전
    bbox_drop_px_per_s: float = 180.0     # 박스 상단 급락 속도
    aruco_z_drop_m: float = 0.35          # 마커 높이 급락량
    lidar_wide_min_m: float = 0.35        # 누운 몸 라이다 군집 최소 폭


@dataclass(frozen=True)
class FallInputs:
    timestamp_s: float
    fusion_state: str
    # 카메라 박스 [x1, y1, x2, y2], 없으면 None
    bbox_xyxy: Optional[tuple[float, float, float, float]] = None
    image_height_px: int = 720
    # COCO 17x3 키포인트 (옵션): hip=(11,12), knee=(13,14), shoulder=(5,6)
    keypoints_xyc: Optional[np.ndarray] = None
    # 라이다 단서
    legs_present_near_target: bool = True
    wide_cluster_width_m: float = 0.0     # 타깃 근처 폭 >= 0.35 m 군집 폭 (없으면 0)
    # 아루코 높이 z [m] (없으면 NaN)
    aruco_z_m: float = float('nan')


@dataclass(frozen=True)
class FallOutput:
    pose_trigger: bool
    instant_score: float
    window_mean_score: float
    fall_suspected: bool
    sos_escalation: bool
    cue_camera: float
    cue_lidar: float
    cue_aruco: float


class FallDetector:
    """다중 단서 규칙/점수 기반 넘어짐 보조 감지기."""

    def __init__(self, config: FallConfig | None = None) -> None:
        self.config = config or FallConfig()
        self.reset()

    def reset(self) -> None:
        self._prev_top_y: Optional[float] = None
        self._prev_t: Optional[float] = None
        self._baseline_aruco_z: Optional[float] = None
        self._was_legs_present = False
        self._score_history: deque[tuple[float, float]] = deque()
        self._suspected_since: Optional[float] = None

    def should_trigger_pose(self, inp: FallInputs) -> bool:
        """포즈 추정을 켤지 판정한다(평소 꺼둠 -> Pi 5 연산 절약)."""
        if inp.fusion_state in (STATE_HOLDING, STATE_SEARCHING, STATE_LOST):
            return True
        if inp.bbox_xyxy is not None:
            x1, y1, x2, y2 = inp.bbox_xyxy
            w = max(1.0, x2 - x1)
            h = max(1.0, y2 - y1)
            if (w / h) >= self.config.aspect_ratio_thresh:
                return True
            if self._prev_top_y is not None and self._prev_t is not None:
                dt = max(1e-3, inp.timestamp_s - self._prev_t)
                if (y1 - self._prev_top_y) / dt >= self.config.bbox_drop_px_per_s:
                    return True
        if inp.wide_cluster_width_m >= self.config.lidar_wide_min_m:
            return True
        return False

    def update(self, inp: FallInputs) -> FallOutput:
        cfg = self.config
        t = inp.timestamp_s
        pose_trigger = self.should_trigger_pose(inp)

        # ---- 1) 카메라 단서
        cue_cam = 0.0
        if inp.bbox_xyxy is not None:
            x1, y1, x2, y2 = inp.bbox_xyxy
            w = max(1.0, x2 - x1)
            h = max(1.0, y2 - y1)
            aspect = w / h
            if aspect >= cfg.aspect_ratio_thresh:
                cue_cam = max(cue_cam, min(1.0, 0.55 + 0.45 * (aspect - cfg.aspect_ratio_thresh)))
            # 박스 상단이 화면 아래쪽으로 급락
            if self._prev_top_y is not None and self._prev_t is not None:
                dt = max(1e-3, t - self._prev_t)
                drop_rate = (y1 - self._prev_top_y) / dt
                if drop_rate >= cfg.bbox_drop_px_per_s:
                    cue_cam = max(cue_cam, min(1.0, 0.50 + 0.30 * (drop_rate / cfg.bbox_drop_px_per_s - 1.0)))
            # 하단 절반 아래에만 낮게 깔린 박스
            if y1 > 0.58 * inp.image_height_px and h < 0.35 * inp.image_height_px:
                cue_cam = max(cue_cam, 0.65)
            self._prev_top_y = y1
            self._prev_t = t
        elif self._prev_top_y is not None and self._prev_top_y > 0.55 * inp.image_height_px:
            # 아래로 빠지며 사라진 경우 (근거리 1.23 m 안쪽 뒤로 넘어짐 가능성)
            if inp.fusion_state in (STATE_HOLDING, STATE_SEARCHING):
                cue_cam = max(cue_cam, 0.40)

        # 포즈 관절이 들어온 경우: 엉덩이/무릎/어깨 높이 급락 및 수평화
        if inp.keypoints_xyc is not None and inp.keypoints_xyc.size >= 51:
            kp = inp.keypoints_xyc.reshape(17, 3)
            # hip(11,12), knee(13,14), ankle(15,16)
            valid_hips = [kp[i, 1] for i in (11, 12) if kp[i, 2] > 0.3]
            valid_knees = [kp[i, 1] for i in (13, 14) if kp[i, 2] > 0.3]
            valid_shoulders = [kp[i, 1] for i in (5, 6) if kp[i, 2] > 0.3]
            if valid_hips:
                hip_y = float(np.mean(valid_hips)) / max(1, inp.image_height_px)
                if hip_y > 0.72:
                    cue_cam = max(cue_cam, 0.80)
                if valid_shoulders:
                    sh_y = float(np.mean(valid_shoulders)) / max(1, inp.image_height_px)
                    if abs(hip_y - sh_y) < 0.12:  # 몸통이 수평에 가까움
                        cue_cam = max(cue_cam, 0.90)
                if valid_knees:
                    kn_y = float(np.mean(valid_knees)) / max(1, inp.image_height_px)
                    if abs(hip_y - kn_y) < 0.08 and hip_y > 0.65:
                        cue_cam = max(cue_cam, 0.85)

        # ---- 2) 라이다 단서
        cue_lidar = 0.0
        if not inp.legs_present_near_target and inp.wide_cluster_width_m >= cfg.lidar_wide_min_m:
            cue_lidar = min(1.0, 0.75 + 0.25 * min(1.0, (inp.wide_cluster_width_m - cfg.lidar_wide_min_m) / 0.45))
        elif self._was_legs_present and not inp.legs_present_near_target and inp.fusion_state in (STATE_HOLDING, STATE_SEARCHING):
            cue_lidar = 0.35
        if inp.legs_present_near_target:
            self._was_legs_present = True

        # ---- 3) 아루코 높이 급락 단서
        cue_aruco = 0.0
        if math.isfinite(inp.aruco_z_m):
            if self._baseline_aruco_z is None:
                self._baseline_aruco_z = inp.aruco_z_m
            else:
                # 천천히 기준선 추적 (정상 서 있음)
                if inp.aruco_z_m >= self._baseline_aruco_z - 0.15:
                    self._baseline_aruco_z = 0.98 * self._baseline_aruco_z + 0.02 * inp.aruco_z_m
                drop_m = self._baseline_aruco_z - inp.aruco_z_m
                if drop_m >= cfg.aruco_z_drop_m:
                    cue_aruco = min(1.0, 0.65 + 0.35 * min(1.0, (drop_m - cfg.aruco_z_drop_m) / 0.35))

        # 가중 결합 + 강한 단일 센서(누운 몸 라이다 or 수평 포즈) 보강
        weighted = 0.45 * cue_cam + 0.35 * cue_lidar + 0.20 * cue_aruco
        instant_score = float(np.clip(max(weighted, 0.85 * max(cue_cam, cue_lidar, cue_aruco) if max(cue_cam, cue_lidar, cue_aruco) >= 0.75 else weighted), 0.0, 1.0))

        # ---- 4) 시간 필터: 2초 창에서 score > theta가 1초 이상 유지
        self._score_history.append((t, instant_score))
        while self._score_history and (t - self._score_history[0][0]) > cfg.window_s:
            self._score_history.popleft()

        window_mean = float(np.mean([s for _, s in self._score_history]))
        high_dur = 0.0
        pts = list(self._score_history)
        for i in range(1, len(pts)):
            dt_i = pts[i][0] - pts[i - 1][0]
            if pts[i][1] >= cfg.score_threshold and pts[i - 1][1] >= cfg.score_threshold:
                high_dur += dt_i

        fall_suspected = high_dur >= cfg.persist_s
        if fall_suspected:
            if self._suspected_since is None:
                self._suspected_since = t
            sos_escalation = (t - self._suspected_since) >= cfg.sos_no_recovery_s
        else:
            # 확실히 정상 회복(점수 < 0.25)이면 리셋
            if window_mean < 0.25:
                self._suspected_since = None
            sos_escalation = False

        return FallOutput(
            pose_trigger=pose_trigger,
            instant_score=instant_score,
            window_mean_score=window_mean,
            fall_suspected=fall_suspected,
            sos_escalation=sos_escalation,
            cue_camera=cue_cam,
            cue_lidar=cue_lidar,
            cue_aruco=cue_aruco,
        )
