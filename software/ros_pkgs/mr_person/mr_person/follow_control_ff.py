"""E4b 제어기 실험용 속도 앞먹임(feedforward) 추종 제어기.

기존 mr_aruco/follow_control.py(기준선)는 건드리지 않고,
칼만 필터가 추정한 사람 속도의 로봇 진행 방향 성분 v_ff를 더해
정상상태 거리 지연(v / 0.6)이 0 근처로 줄어드는지 확인한다(experiment_design E4b).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Optional

from mr_aruco.follow_control import FollowCommand, FollowConfig, FollowController
from mr_aruco.tracking import PlanarPose


@dataclass
class FeedforwardFollowConfig(FollowConfig):
    # 앞먹임 이득 (1.0이면 등속 보행 정상상태 거리 오차 이론상 0)
    k_ff: float = 1.0
    # 전진 방향 앞먹임만 허용 (후진 금지 원칙 유지)
    allow_negative_ff: bool = False


class FeedforwardFollowController(FollowController):
    """v = (k_ff * v_ff + k_range * e_rho) * max(0, cos(alpha))"""

    def __init__(self, config: FeedforwardFollowConfig | None = None) -> None:
        self.ff_config = config or FeedforwardFollowConfig()
        super().__init__(config=self.ff_config)

    def step_with_velocity(
        self,
        pose: Optional[PlanarPose],
        stamp_s: Optional[float],
        now: float,
        target_vx_bf: float = 0.0,
    ) -> FollowCommand:
        cfg = self.ff_config
        dt = 0.0 if self._prev_time is None else max(0.0, now - self._prev_time)
        self._prev_time = now

        fresh = (
            pose is not None
            and stamp_s is not None
            and (now - stamp_s) <= cfg.marker_timeout_s
        )
        if not fresh:
            self._prev_bearing = None
            self._bearing_rate = 0.0
            v, w = self.shaper.shape(0.0, 0.0, dt)
            return FollowCommand(v=v, w=w, stale=True)

        assert pose is not None
        rho = pose.range_m
        alpha = pose.bearing_rad
        e_rho = rho - cfg.target_range_m

        rate = self._update_bearing_rate(alpha, dt)
        w_raw = cfg.k_bearing * alpha + cfg.k_bearing_d * rate
        if abs(alpha) < cfg.bearing_deadband_rad:
            w_raw = 0.0

        turning = abs(alpha) > cfg.align_first_rad
        v_ff = cfg.k_ff * (target_vx_bf if cfg.allow_negative_ff else max(0.0, target_vx_bf))
        if turning:
            v_raw = 0.0
        elif e_rho < -cfg.range_deadband_m:
            # 너무 가까우면 앞먹임도 꺼서 안전거리 확보 (후진 금지)
            v_raw = 0.0
        else:
            p_term = 0.0 if abs(e_rho) < cfg.range_deadband_m else cfg.k_range * e_rho
            v_raw = max(0.0, (v_ff + p_term) * max(0.0, math.cos(alpha)))

        v, w = self.shaper.shape(v_raw, w_raw, dt)
        return FollowCommand(
            v=v, w=w, stale=False, range_m=rho, bearing_rad=alpha,
            range_err_m=e_rho, turning_in_place=turning,
        )
