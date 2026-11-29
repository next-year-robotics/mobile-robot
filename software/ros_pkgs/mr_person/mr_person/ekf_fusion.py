"""ROS 비의존 다중센서 칼만 퓨전(EKF, odom 좌표계) + 5상태 머신 (experiment_design 4.2, 4.5).

상태 벡터 (odom 프레임): x = [px, py, vx, vy]^T, 등속(CV) 모델.
센서 입력 (모두 base_footprint 기준 관측 -> robot_pose로 odom 변환):
  1. ArUco PnP (x, y): 신원 닻(p=1.0), 거리 제곱 비례 잡음.
  2. 카메라 사람 검출: 방위각 + (d>1.23m 발 투영 또는 근거리 폭 거리), 신원 확률 p.
  3. 2D 라이다 다리 쌍: (x, y), 근거리 강점, 신원 없음 -> 단독 초기화·재획득 금지.

상태기계:
  TRACKING_MARKER  : 0.4 s 안에 아루코 확인
  TRACKING_FUSED   : 아루코 없음, p >= tau_track 후보가 0.4 s 안에 연결됨
  HOLDING          : 받아들인 측정 없음, 1.0 s 이하 (감속·정지, 낡은 값 주행 금지)
  SEARCHING        : 1.0 s 초과 ~ 10.0 s 이하 (제자리 회전으로 칼만 예측 방위 탐색, v=0)
  LOST             : 탐색 시간 초과 또는 미초기화 (완전 정지)

재획득 조건 (4.2):
  SEARCHING/LOST에서는 아루코 1회 또는 p >= tau_reacquire 가 5프레임 연속일 때만 복귀.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Optional, Sequence

import numpy as np

from mr_aruco.tracking import PlanarPose, wrap_angle
from mr_person.identity_classifier import CandidateFeatures, IdentityClassifier
from mr_person.person_geometry import RANGE_FOOT, RANGE_NONE, RANGE_WIDTH
from mr_person.reid_gallery import TargetAppearanceGallery

STATE_TRACKING_MARKER = 'TRACKING_MARKER'
STATE_TRACKING_FUSED = 'TRACKING_FUSED'
STATE_HOLDING = 'HOLDING'
STATE_SEARCHING = 'SEARCHING'
STATE_LOST = 'LOST'

CHI2_1DOF_99 = 6.6349
CHI2_2DOF_99 = 9.2103


@dataclass(frozen=True)
class RobotPose2D:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class ArucoObs:
    """base_footprint 기준 보정된 아루코 관측."""
    x: float
    y: float
    yaw: float
    marker_id: int = 0
    z: float = float('nan')


@dataclass(frozen=True)
class PersonObs:
    """base_footprint 기준 카메라 사람 후보."""
    bearing_rad: float
    range_m: float = float('nan')
    range_source: int = RANGE_NONE
    truncation_ratio: float = 0.0
    det_confidence: float = 1.0
    reid_embedding: Optional[np.ndarray] = None
    lower_color_hist: Optional[np.ndarray] = None
    # 단계 A 시뮬에서 직접 유사도를 주입할 때 사용 (None이면 갤러리 조회)
    reid_sim_override: Optional[float] = None
    lower_color_sim_override: Optional[float] = None
    has_aruco: bool = False
    bbox_xyxy: Optional[tuple[float, float, float, float]] = None


@dataclass(frozen=True)
class LegObs:
    """base_footprint 기준 2D 라이다 다리 후보."""
    x: float
    y: float
    is_pair: bool = True
    confidence: float = 0.8
    cluster_width_m: float = 0.12


@dataclass
class FusionConfig:
    target_marker_id: int = 0
    # 상태 타임아웃 [s]
    fresh_timeout_s: float = 0.4
    max_hold_s: float = 1.0
    max_search_s: float = 10.0
    # EKF 등속 모델 가속도 잡음 표준편차 [m/s^2]
    process_accel_std: float = 0.85
    max_speed_mps: float = 2.5
    # 측정 잡음 표준편차
    aruco_sigma_base_m: float = 0.015
    aruco_sigma_r2_coeff: float = 0.008
    person_bearing_sigma_rad: float = math.radians(1.5)
    person_range_foot_sigma_m: float = 0.18
    person_range_width_sigma_m: float = 0.30
    lidar_pair_sigma_m: float = 0.07
    lidar_single_sigma_m: float = 0.12
    # 게이팅
    gate_chi2_2dof: float = CHI2_2DOF_99
    gate_chi2_1dof: float = CHI2_1DOF_99
    # 재획득 연속 프레임 수 (RPF-Search / 설계서 4.2)
    reacquire_consecutive_frames: int = 5
    # 아루코-사람 박스 공간 정합 최대 방위차 [rad]
    aruco_person_match_bearing_rad: float = math.radians(12.0)
    # 카메라-라이다 방위 일치 최대 허용 [rad]
    cam_lidar_match_bearing_rad: float = math.radians(15.0)
    # SEARCHING 제자리 회전용 가상 목표 거리 (follow.yaml target_range_m와 동일 -> v=0 보장)
    search_virtual_range_m: float = 1.1
    # 라이다만 단독으로 TRACKING_FUSED 유지할 수 있는 최대 시간(아루코/카메라 둘 다 없을 때 근거리 가림 버팀)
    lidar_only_bridge_max_s: float = 1.2
    # 센서 활성화 스위치 (ablation 테스트용)
    use_person: bool = True
    use_lidar: bool = True


@dataclass(frozen=True)
class FusionOutput:
    state: str
    # follow 노드에 내보낼 base_footprint 평면 목표 (LOST면 None)
    track_pose_bf: Optional[PlanarPose]
    # MarkerTrack 호환 status ('LOST' | 'TRACKING' | 'HOLDING')
    compat_status: str
    # MarkerTrack header.stamp로 쓸 시각 [s] (HOLDING 중엔 정지, SEARCHING 중엔 now)
    compat_stamp_s: float
    locked: bool
    hold_duration_s: float
    # odom 프레임 EKF 상태
    est_x_odom: float
    est_y_odom: float
    est_vx_odom: float
    est_vy_odom: float
    cov_xx: float
    cov_yy: float
    best_identity_prob: float
    best_mahalanobis2: float
    time_since_aruco_s: float
    reacquire_streak: int
    used_aruco: bool
    used_person: bool
    used_lidar: bool
    search_target_yaw_bf: float


def base_to_odom(x_bf: float, y_bf: float, robot: RobotPose2D) -> tuple[float, float]:
    c = math.cos(robot.yaw)
    s = math.sin(robot.yaw)
    return robot.x + c * x_bf - s * y_bf, robot.y + s * x_bf + c * y_bf


def odom_to_base(x_o: float, y_o: float, robot: RobotPose2D) -> tuple[float, float]:
    dx = x_o - robot.x
    dy = y_o - robot.y
    c = math.cos(robot.yaw)
    s = math.sin(robot.yaw)
    return c * dx + s * dy, -s * dx + c * dy


def odom_vel_to_base(vx_o: float, vy_o: float, robot: RobotPose2D) -> tuple[float, float]:
    c = math.cos(robot.yaw)
    s = math.sin(robot.yaw)
    return c * vx_o + s * vy_o, -s * vx_o + c * vy_o


class EKFFusionTracker:
    """odom 좌표계 EKF + 신원 판정 + 5상태 추종기."""

    def __init__(
        self,
        config: FusionConfig | None = None,
        classifier: IdentityClassifier | None = None,
        gallery: TargetAppearanceGallery | None = None,
    ) -> None:
        self.config = config or FusionConfig()
        self.classifier = classifier or IdentityClassifier()
        self.gallery = gallery or TargetAppearanceGallery()
        self.reset()

    def reset(self) -> None:
        self._initialized = False
        self._x = np.zeros(4, dtype=np.float64)  # [px, py, vx, vy] in odom
        self._P = np.eye(4, dtype=np.float64) * 1.0
        self._last_predict_t: Optional[float] = None
        self._last_accept_t: Optional[float] = None
        self._last_aruco_t: Optional[float] = None
        self._last_cam_identity_t: Optional[float] = None
        self._state = STATE_LOST
        self._reacquire_streak = 0
        self.gallery.reset()

    @property
    def state(self) -> str:
        return self._state

    @property
    def initialized(self) -> bool:
        return self._initialized

    # ------------------------------------------------------------------ EKF 핵심

    def _predict(self, now_s: float) -> None:
        if not self._initialized:
            self._last_predict_t = now_s
            return
        if self._last_predict_t is None:
            self._last_predict_t = now_s
            return
        dt = max(0.0, now_s - self._last_predict_t)
        self._last_predict_t = now_s
        if dt <= 0.0:
            return
        # 긴 공백 동안 예측이 무한히 날아가지 않도록 속도 감쇠 적용
        dt_eff = min(dt, 0.5)
        F = np.array([
            [1.0, 0.0, dt_eff, 0.0],
            [0.0, 1.0, 0.0, dt_eff],
            [0.0, 0.0, 0.98 if self._state in (STATE_HOLDING, STATE_SEARCHING) else 1.0, 0.0],
            [0.0, 0.0, 0.0, 0.98 if self._state in (STATE_HOLDING, STATE_SEARCHING) else 1.0],
        ], dtype=np.float64)
        sa2 = self.config.process_accel_std ** 2
        dt2 = dt_eff * dt_eff
        dt3 = dt2 * dt_eff
        dt4 = dt2 * dt2
        Q = sa2 * np.array([
            [0.25 * dt4, 0.0, 0.5 * dt3, 0.0],
            [0.0, 0.25 * dt4, 0.0, 0.5 * dt3],
            [0.5 * dt3, 0.0, dt2, 0.0],
            [0.0, 0.5 * dt3, 0.0, dt2],
        ], dtype=np.float64)
        self._x = F @ self._x
        # 물리 속도 상한 클램프
        spd = math.hypot(float(self._x[2]), float(self._x[3]))
        if spd > self.config.max_speed_mps:
            scale = self.config.max_speed_mps / spd
            self._x[2] *= scale
            self._x[3] *= scale
        self._P = F @ self._P @ F.T + Q
        self._P = 0.5 * (self._P + self._P.T)

    def _init_from_xy(self, x_o: float, y_o: float, sigma_pos: float, now_s: float) -> None:
        self._x = np.array([x_o, y_o, 0.0, 0.0], dtype=np.float64)
        self._P = np.diag([sigma_pos ** 2, sigma_pos ** 2, 0.5 ** 2, 0.5 ** 2])
        self._initialized = True
        self._last_predict_t = now_s

    def _mahalanobis2_xy(self, zx: float, zy: float, sigma: float) -> float:
        y = np.array([zx - self._x[0], zy - self._x[1]], dtype=np.float64)
        S = self._P[:2, :2] + np.eye(2) * (sigma ** 2)
        return float(y.T @ np.linalg.inv(S) @ y)

    def _update_xy(self, zx: float, zy: float, sigma: float) -> None:
        H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)
        R = np.eye(2, dtype=np.float64) * (sigma ** 2)
        y = np.array([zx, zy], dtype=np.float64) - self._x[:2]
        S = H @ self._P @ H.T + R
        K = self._P @ H.T @ np.linalg.inv(S)
        self._x = self._x + K @ y
        I_KH = np.eye(4) - K @ H
        # Joseph form for numerical stability
        self._P = I_KH @ self._P @ I_KH.T + K @ R @ K.T
        self._P = 0.5 * (self._P + self._P.T)

    def _bearing_jacobian_and_pred(self, robot: RobotPose2D) -> tuple[float, float, np.ndarray]:
        dx = float(self._x[0]) - robot.x
        dy = float(self._x[1]) - robot.y
        r2 = max(1e-4, dx * dx + dy * dy)
        r = math.sqrt(r2)
        pred_bearing = wrap_angle(math.atan2(dy, dx) - robot.yaw)
        H_b = np.array([-dy / r2, dx / r2, 0.0, 0.0], dtype=np.float64)
        return r, pred_bearing, H_b

    def _mahalanobis2_bearing(self, z_bearing: float, robot: RobotPose2D, sigma_b: float) -> float:
        _, pred_b, H_b = self._bearing_jacobian_and_pred(robot)
        innov = wrap_angle(z_bearing - pred_b)
        S = float(H_b @ self._P @ H_b.T) + sigma_b ** 2
        return (innov * innov) / max(S, 1e-9)

    def _mahalanobis2_polar(
        self, z_range: float, z_bearing: float, robot: RobotPose2D, sigma_r: float, sigma_b: float
    ) -> float:
        r, pred_b, H_b = self._bearing_jacobian_and_pred(robot)
        dx = float(self._x[0]) - robot.x
        dy = float(self._x[1]) - robot.y
        H_r = np.array([dx / r, dy / r, 0.0, 0.0], dtype=np.float64)
        H = np.vstack((H_r, H_b))
        R = np.diag([sigma_r ** 2, sigma_b ** 2])
        y = np.array([z_range - r, wrap_angle(z_bearing - pred_b)], dtype=np.float64)
        S = H @ self._P @ H.T + R
        return float(y.T @ np.linalg.inv(S) @ y)

    def _update_bearing_only(self, z_bearing: float, robot: RobotPose2D, sigma_b: float) -> None:
        _, pred_b, H_b = self._bearing_jacobian_and_pred(robot)
        H = H_b.reshape(1, 4)
        R = np.array([[sigma_b ** 2]], dtype=np.float64)
        innov = np.array([wrap_angle(z_bearing - pred_b)], dtype=np.float64)
        S = H @ self._P @ H.T + R
        K = self._P @ H.T @ np.linalg.inv(S)
        self._x = self._x + (K @ innov).reshape(4)
        I_KH = np.eye(4) - K @ H
        self._P = I_KH @ self._P @ I_KH.T + K @ R @ K.T
        self._P = 0.5 * (self._P + self._P.T)

    def _update_polar(
        self, z_range: float, z_bearing: float, robot: RobotPose2D, sigma_r: float, sigma_b: float
    ) -> None:
        r, pred_b, H_b = self._bearing_jacobian_and_pred(robot)
        dx = float(self._x[0]) - robot.x
        dy = float(self._x[1]) - robot.y
        H_r = np.array([dx / r, dy / r, 0.0, 0.0], dtype=np.float64)
        H = np.vstack((H_r, H_b))
        R = np.diag([sigma_r ** 2, sigma_b ** 2])
        y = np.array([z_range - r, wrap_angle(z_bearing - pred_b)], dtype=np.float64)
        S = H @ self._P @ H.T + R
        K = self._P @ H.T @ np.linalg.inv(S)
        self._x = self._x + K @ y
        I_KH = np.eye(4) - K @ H
        self._P = I_KH @ self._P @ I_KH.T + K @ R @ K.T
        self._P = 0.5 * (self._P + self._P.T)

    # ------------------------------------------------------------------ 메인 스텝

    def step(
        self,
        now_s: float,
        robot_pose: RobotPose2D,
        aruco: Optional[ArucoObs] = None,
        persons: Sequence[PersonObs] = (),
        legs: Sequence[LegObs] = (),
    ) -> FusionOutput:
        """한 타임스텝의 센서 관측을 융합하고 추종 출력과 상태기계를 갱신한다."""
        cfg = self.config
        self._predict(now_s)

        used_aruco = False
        used_person = False
        used_lidar = False
        best_prob = 0.0
        best_maha2 = float('nan')

        # 1) ArUco 관측 (신원 닻: p = 1.0)
        aruco_bearing_bf: Optional[float] = None
        if aruco is not None and aruco.marker_id == cfg.target_marker_id:
            ax_o, ay_o = base_to_odom(aruco.x, aruco.y, robot_pose)
            r_aruco = math.hypot(aruco.x, aruco.y)
            sigma_a = cfg.aruco_sigma_base_m + cfg.aruco_sigma_r2_coeff * (r_aruco * r_aruco)
            if not self._initialized or self._state == STATE_LOST:
                self._init_from_xy(ax_o, ay_o, sigma_a, now_s)
            else:
                # 아루코는 신원 닻이므로 LOST/SEARCHING 복귀 시 게이트 밖이어도 재초기화 허용
                maha2 = self._mahalanobis2_xy(ax_o, ay_o, sigma_a)
                if self._state in (STATE_SEARCHING, STATE_HOLDING) and maha2 > cfg.gate_chi2_2dof * 4.0:
                    self._init_from_xy(ax_o, ay_o, sigma_a, now_s)
                else:
                    self._update_xy(ax_o, ay_o, sigma_a)
            used_aruco = True
            best_prob = 1.0
            best_maha2 = 0.0
            self._last_aruco_t = now_s
            self._last_accept_t = now_s
            self._last_cam_identity_t = now_s
            self._reacquire_streak = 0
            aruco_bearing_bf = math.atan2(aruco.y, aruco.x)

            # 아루코로 확인된 사람 후보를 갤러리에 추가 (experiment_design 4.4)
            if cfg.use_person and persons:
                matched_p = self._find_person_matching_aruco(persons, aruco_bearing_bf)
                if matched_p is not None:
                    self.gallery.add_confirmed(matched_p.reid_embedding, matched_p.lower_color_hist, now_s)

        # 2) 카메라 사람 후보 신원 판정 및 EKF 갱신
        time_since_aruco = (now_s - self._last_aruco_t) if self._last_aruco_t is not None else 30.0
        selected_person: Optional[PersonObs] = None
        rejected_person_bearings: list[float] = []
        if cfg.use_person and persons and self._initialized:
            in_reacquire_mode = self._state in (STATE_SEARCHING, STATE_LOST)
            tau_needed = self.classifier.params.tau_reacquire if in_reacquire_mode else self.classifier.params.tau_track

            scored: list[tuple[float, float, PersonObs, bool]] = []
            for p_obs in persons:
                has_range = math.isfinite(p_obs.range_m) and p_obs.range_source != RANGE_NONE
                sigma_r = cfg.person_range_foot_sigma_m if p_obs.range_source == RANGE_FOOT else cfg.person_range_width_sigma_m
                if has_range:
                    maha2 = self._mahalanobis2_polar(
                        p_obs.range_m, p_obs.bearing_rad, robot_pose, sigma_r, cfg.person_bearing_sigma_rad
                    )
                    gate_ok = maha2 <= cfg.gate_chi2_2dof
                else:
                    maha2 = self._mahalanobis2_bearing(p_obs.bearing_rad, robot_pose, cfg.person_bearing_sigma_rad)
                    gate_ok = maha2 <= cfg.gate_chi2_1dof

                # f3: 카메라-라이다 방위 일치
                f3 = 1.0
                if cfg.use_lidar and legs:
                    f3 = min(
                        1.0,
                        min(abs(wrap_angle(p_obs.bearing_rad - math.atan2(lg.y, lg.x))) for lg in legs),
                    )

                # f1, f6: 갤러리 또는 시뮬 주입 유사도
                if p_obs.reid_sim_override is not None or p_obs.lower_color_sim_override is not None:
                    f1 = float(p_obs.reid_sim_override) if p_obs.reid_sim_override is not None else 0.0
                    f6 = float(p_obs.lower_color_sim_override) if p_obs.lower_color_sim_override is not None else 0.0
                else:
                    f1, f6 = self.gallery.query(p_obs.reid_embedding, p_obs.lower_color_hist, now_s)

                aruco_conf = p_obs.has_aruco or (
                    aruco_bearing_bf is not None
                    and abs(wrap_angle(p_obs.bearing_rad - aruco_bearing_bf)) <= cfg.aruco_person_match_bearing_rad
                )
                feats = CandidateFeatures(
                    f1_reid_sim=f1,
                    f2_mahalanobis2=maha2,
                    f3_cam_lidar_diff_rad=f3,
                    f4_time_since_aruco_s=time_since_aruco,
                    f5_truncation_ratio=p_obs.truncation_ratio,
                    f6_lower_color_sim=f6,
                    aruco_confirmed=aruco_conf,
                )
                prob = self.classifier.predict_proba(feats)
                if prob < self.classifier.params.tau_track and not aruco_conf:
                    rejected_person_bearings.append(p_obs.bearing_rad)
                scored.append((prob, maha2, p_obs, gate_ok))

            # 최고 확률 후보 선택
            scored.sort(key=lambda item: (-item[0], item[1]))
            top_prob, top_maha2, top_obs, top_gate = scored[0]
            if not used_aruco:
                best_prob = top_prob
                best_maha2 = top_maha2

            if in_reacquire_mode:
                # SEARCHING/LOST에서는 칼만 공분산이 커졌거나 사람이 다른 각도에서 나타날 수 있으므로
                # 외형 신원 확률 p >= tau_reacquire가 연속 N프레임 충족되면 재획득 확정 (4.2)
                if top_prob >= tau_needed:
                    self._reacquire_streak += 1
                    if self._reacquire_streak >= cfg.reacquire_consecutive_frames:
                        selected_person = top_obs
                        if math.isfinite(top_obs.range_m) and top_obs.range_source != RANGE_NONE:
                            px_bf = top_obs.range_m * math.cos(top_obs.bearing_rad)
                            py_bf = top_obs.range_m * math.sin(top_obs.bearing_rad)
                            px_o, py_o = base_to_odom(px_bf, py_bf, robot_pose)
                            self._init_from_xy(px_o, py_o, 0.25, now_s)
                        else:
                            self._update_bearing_only(top_obs.bearing_rad, robot_pose, cfg.person_bearing_sigma_rad)
                        used_person = True
                        self._last_accept_t = now_s
                        self._last_cam_identity_t = now_s
                        self._reacquire_streak = 0
                else:
                    self._reacquire_streak = 0
            else:
                # 정상 추적 중 (TRACKING_MARKER / TRACKING_FUSED / HOLDING)
                if top_prob >= tau_needed and top_gate:
                    selected_person = top_obs
                    if not used_aruco:
                        has_range = math.isfinite(top_obs.range_m) and top_obs.range_source != RANGE_NONE
                        if has_range:
                            sigma_r = (
                                cfg.person_range_foot_sigma_m
                                if top_obs.range_source == RANGE_FOOT
                                else cfg.person_range_width_sigma_m
                            )
                            self._update_polar(
                                top_obs.range_m, top_obs.bearing_rad, robot_pose,
                                sigma_r, cfg.person_bearing_sigma_rad,
                            )
                        else:
                            self._update_bearing_only(
                                top_obs.bearing_rad, robot_pose, cfg.person_bearing_sigma_rad
                            )
                        used_person = True
                        self._last_accept_t = now_s
                        self._last_cam_identity_t = now_s
        elif self._state in (STATE_SEARCHING, STATE_LOST) and not used_aruco:
            self._reacquire_streak = 0

        # 3) 2D 라이다 다리 후보 갱신 (신원 없음 -> 추적 유지/보조 전용, 단독 재획득 금지)
        if cfg.use_lidar and legs and self._initialized and self._state in (
            STATE_TRACKING_MARKER, STATE_TRACKING_FUSED, STATE_HOLDING
        ):
            best_leg: Optional[tuple[float, float, float, float]] = None  # (maha2, lx_o, ly_o, sigma)
            for lg in legs:
                lg_bearing = math.atan2(lg.y, lg.x)
                # 음성 신원 배제: 카메라가 방해자로 기각한 사람과 같은 방위의 라이다 다리는 차단 (S5/S6 오추종 방지)
                if any(abs(wrap_angle(lg_bearing - rb)) <= cfg.cam_lidar_match_bearing_rad for rb in rejected_person_bearings):
                    continue
                lx_o, ly_o = base_to_odom(lg.x, lg.y, robot_pose)
                sigma_l = cfg.lidar_pair_sigma_m if lg.is_pair else cfg.lidar_single_sigma_m
                maha2 = self._mahalanobis2_xy(lx_o, ly_o, sigma_l)
                if maha2 > cfg.gate_chi2_2dof:
                    continue
                # 카메라에서 확인된 후보가 있으면 방위가 일치하는 다리만 연결
                if selected_person is not None:
                    if abs(wrap_angle(lg_bearing - selected_person.bearing_rad)) > cfg.cam_lidar_match_bearing_rad:
                        continue
                if best_leg is None or maha2 < best_leg[0]:
                    best_leg = (maha2, lx_o, ly_o, sigma_l)

            if best_leg is not None:
                maha2, lx_o, ly_o, sigma_l = best_leg
                # 카메라 신원이 최근 lidar_only_bridge_max_s 안에 확인됐거나 이번 스텝 아루코/사람 확인 시에만 수용
                cam_recent = (
                    self._last_cam_identity_t is not None
                    and (now_s - self._last_cam_identity_t) <= cfg.lidar_only_bridge_max_s
                )
                if used_aruco or used_person or cam_recent:
                    self._update_xy(lx_o, ly_o, sigma_l)
                    used_lidar = True
                    if not used_aruco and not used_person:
                        self._last_accept_t = now_s
                        if not math.isfinite(best_maha2):
                            best_maha2 = maha2

        # 4) 상태기계 전이 (experiment_design 4.5)
        self._update_state_machine(now_s, used_aruco, used_person, used_lidar)

        # 5) base_footprint 출력 조립 (MarkerTrack 호환)
        est_bf_x, est_bf_y = odom_to_base(float(self._x[0]), float(self._x[1]), robot_pose) if self._initialized else (0.0, 0.0)
        pred_bearing_bf = math.atan2(est_bf_y, est_bf_x) if self._initialized else 0.0
        hold_dur = 0.0
        if self._state == STATE_HOLDING and self._last_accept_t is not None:
            hold_dur = max(0.0, now_s - self._last_accept_t)

        if self._state in (STATE_TRACKING_MARKER, STATE_TRACKING_FUSED):
            compat_status = 'TRACKING'
            compat_stamp = self._last_accept_t if self._last_accept_t is not None else now_s
            pose_bf = PlanarPose(x=est_bf_x, y=est_bf_y, yaw=wrap_angle(pred_bearing_bf + math.pi))
            locked = True
        elif self._state == STATE_HOLDING:
            compat_status = 'HOLDING'
            # stamp를 마지막 관측 시각에 멈춰 두어 follow 제어기가 낡은 값으로 주행하지 못하게 한다
            compat_stamp = self._last_accept_t if self._last_accept_t is not None else now_s
            pose_bf = PlanarPose(x=est_bf_x, y=est_bf_y, yaw=wrap_angle(pred_bearing_bf + math.pi))
            locked = True
        elif self._state == STATE_SEARCHING:
            # 제자리 회전 전용 가상 목표: rho = target_range_m -> e_rho = 0 -> follow 제어기에서 v = 0 보장!
            compat_status = 'TRACKING'
            compat_stamp = now_s
            r_virt = cfg.search_virtual_range_m
            pose_bf = PlanarPose(
                x=r_virt * math.cos(pred_bearing_bf),
                y=r_virt * math.sin(pred_bearing_bf),
                yaw=wrap_angle(pred_bearing_bf + math.pi),
            )
            locked = False
        else:  # STATE_LOST
            compat_status = 'LOST'
            compat_stamp = now_s
            pose_bf = None
            locked = False

        return FusionOutput(
            state=self._state,
            track_pose_bf=pose_bf,
            compat_status=compat_status,
            compat_stamp_s=compat_stamp,
            locked=locked,
            hold_duration_s=hold_dur,
            est_x_odom=float(self._x[0]),
            est_y_odom=float(self._x[1]),
            est_vx_odom=float(self._x[2]),
            est_vy_odom=float(self._x[3]),
            cov_xx=float(self._P[0, 0]),
            cov_yy=float(self._P[1, 1]),
            best_identity_prob=float(best_prob),
            best_mahalanobis2=float(best_maha2) if math.isfinite(best_maha2) else -1.0,
            time_since_aruco_s=float(time_since_aruco),
            reacquire_streak=int(self._reacquire_streak),
            used_aruco=used_aruco,
            used_person=used_person,
            used_lidar=used_lidar,
            search_target_yaw_bf=float(pred_bearing_bf),
        )

    def _update_state_machine(
        self, now_s: float, used_aruco: bool, used_person: bool, used_lidar: bool
    ) -> None:
        cfg = self.config
        if not self._initialized or self._last_accept_t is None:
            self._state = STATE_LOST
            return

        dt_aruco = (now_s - self._last_aruco_t) if self._last_aruco_t is not None else float('inf')
        dt_accept = now_s - self._last_accept_t

        if dt_aruco <= cfg.fresh_timeout_s:
            self._state = STATE_TRACKING_MARKER
        elif dt_accept <= cfg.fresh_timeout_s:
            self._state = STATE_TRACKING_FUSED
        elif dt_accept <= cfg.max_hold_s:
            self._state = STATE_HOLDING
        elif dt_accept <= cfg.max_hold_s + cfg.max_search_s:
            self._state = STATE_SEARCHING
        else:
            self._state = STATE_LOST
            self._reacquire_streak = 0

    def _find_person_matching_aruco(
        self, persons: Sequence[PersonObs], aruco_bearing_bf: float
    ) -> Optional[PersonObs]:
        best: Optional[tuple[float, PersonObs]] = None
        for p in persons:
            diff = abs(wrap_angle(p.bearing_rad - aruco_bearing_bf))
            if diff <= self.config.aruco_person_match_bearing_rad:
                if best is None or diff < best[0]:
                    best = (diff, p)
        return best[1] if best is not None else None
