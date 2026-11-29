"""C920 핀홀 카메라 기하: 시야 창, 방위각, 단안 거리 추정(발 투영 / 근거리 폭), 잘림 비율."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

RANGE_NONE = 0
RANGE_FOOT = 1
RANGE_WIDTH = 2


@dataclass(frozen=True)
class CameraGeometry:
    """실측 C920 내부·외부 파라미터 (기본값은 2026-11-29 P0 실측 높이 0.435 m 반영)."""

    width: int = 1280
    height: int = 720
    fx: float = 955.4046808917496
    fy: float = 953.9151858754207
    cx: float = 680.6881205097441
    cy: float = 402.5289587417247
    cam_x_m: float = 0.250
    cam_y_m: float = 0.000
    cam_z_m: float = 0.435          # 바닥 기준 렌즈 높이 (설계 0.410 m, 실측 0.435 m)
    cam_pitch_rad: float = 0.0      # + = 위로 들림, - = 아래로 숙임
    # 근거리 박스 폭 기반 거리 추정용 공칭 인체 폭 [m] (골반/어깨 평균)
    nominal_person_width_m: float = 0.44
    foot_margin_px: float = 12.0
    min_range_m: float = 0.45
    max_range_m: float = 6.50

    def vertical_band_at_distance(self, d_from_cam_m: float) -> tuple[float, float]:
        """카메라 전방 거리 d에서 화면 아래·위 끝의 바닥 기준 높이 (z_min, z_max) [m]."""
        # 이미지 y=0이 위쪽(+angle), y=height가 아래쪽(-angle)
        ang_top = math.atan2(self.cy, self.fy) + self.cam_pitch_rad
        ang_bot = -math.atan2(self.height - self.cy, self.fy) + self.cam_pitch_rad
        z_top = self.cam_z_m + d_from_cam_m * math.tan(ang_top)
        z_bot = self.cam_z_m + d_from_cam_m * math.tan(ang_bot)
        return z_bot, z_top

    def floor_visible_min_distance_m(self) -> float:
        """바닥(z=0)이 화면 아래 끝에 처음 들어오는 카메라 전방 거리 [m]."""
        ang_bot_down = math.atan2(self.height - self.cy, self.fy) - self.cam_pitch_rad
        if ang_bot_down <= 1e-4:
            return float('inf')
        return self.cam_z_m / math.tan(ang_bot_down)

    def marker_min_distance_m(self, marker_center_z_m: float, marker_size_m: float = 0.15) -> float:
        """마커 전체(위쪽 변 포함)가 화면에 들어오는 최소 카메라 전방 거리 [m]."""
        top_z = marker_center_z_m + 0.5 * marker_size_m
        ang_top = math.atan2(self.cy, self.fy) + self.cam_pitch_rad
        if top_z <= self.cam_z_m:
            return 0.0
        if ang_top <= 1e-4:
            return float('inf')
        return (top_z - self.cam_z_m) / math.tan(ang_top)

    def bearing_from_u(self, u_px: float) -> float:
        """카메라 광축 기준 수평 방위각 [rad] (+ = 좌측)."""
        return math.atan2(self.cx - u_px, self.fx)

    def bbox_to_range_bearing(
        self,
        x1: float,
        y1: float,
        x2: float,
        y2: float,
        calibrated_width_m: Optional[float] = None,
    ) -> tuple[float, float, int]:
        """사람 바운딩 박스에서 base_footprint 기준 (range_m, bearing_rad, range_source)를 추정한다."""
        u_center = 0.5 * (x1 + x2)
        box_w = max(1.0, x2 - x1)

        # 1) 발 위치(하단 경계가 화면 안에 들어온 경우, d > ~1.23 m) 지면 투영
        z_cam: Optional[float] = None
        source = RANGE_NONE
        if y2 < (self.height - self.foot_margin_px):
            down_angle = math.atan2(y2 - self.cy, self.fy) - self.cam_pitch_rad
            if down_angle > 0.04:  # ~2.3 deg 이상 아래를 봐야 지면 교차 안정
                cand = self.cam_z_m / math.tan(down_angle)
                if self.min_range_m <= cand <= self.max_range_m:
                    z_cam = cand
                    source = RANGE_FOOT

        # 2) 근거리 잘림 구간: 보이는 박스 폭으로 추정 (Following Closely 2022)
        if z_cam is None:
            nom_w = calibrated_width_m if (calibrated_width_m and calibrated_width_m > 0.15) else self.nominal_person_width_m
            # 좌우로 잘린 박스는 폭 추정이 과대거리로 치우치므로 제외
            if x1 > 8.0 and x2 < (self.width - 8.0) and box_w >= 40.0:
                cand = (self.fx * nom_w) / box_w
                if self.min_range_m <= cand <= self.max_range_m:
                    z_cam = cand
                    source = RANGE_WIDTH

        if z_cam is None:
            return float('nan'), self.bearing_from_u(u_center), RANGE_NONE

        # 카메라 프레임 -> base_footprint 변환 (REP-103: x 전방, y 좌측)
        x_bf = self.cam_x_m + z_cam
        y_bf = self.cam_y_m - ((u_center - self.cx) / self.fx) * z_cam
        return math.hypot(x_bf, y_bf), math.atan2(y_bf, x_bf), source

    def truncation_ratio(self, x1: float, y1: float, x2: float, y2: float, border_px: float = 8.0) -> float:
        """f5: 바운딩 박스가 화면 경계에 잘린 정도 [0.0..1.0]."""
        hits = 0.0
        if y1 <= border_px:
            hits += 0.35   # 상반신 잘림 (근거리 1.1 m에서 가장 흔함)
        if y2 >= self.height - border_px:
            hits += 0.35   # 발/하단 잘림
        if x1 <= border_px:
            hits += 0.15
        if x2 >= self.width - border_px:
            hits += 0.15
        # 가로세로비가 정상 전신(~0.4)보다 비정상적으로 넓으면 추가 반영
        w = max(1.0, x2 - x1)
        h = max(1.0, y2 - y1)
        aspect = w / h
        if aspect > 0.65 and (y1 <= border_px or y2 >= self.height - border_px):
            hits += min(0.20, 0.25 * (aspect - 0.65))
        return float(min(1.0, max(0.0, hits)))
