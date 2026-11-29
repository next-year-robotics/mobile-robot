#!/usr/bin/env python3
"""E10 한계 조건(최대 보행 속도 vs 안전 정지 거리 트레이드오프) 분석기.

설계서 §2, §7 E10, literature.md §15:
  - 운용 속도 상한 0.25 / 0.50 / 0.75 m/s 각각에 대해 보행 속도 램프(0.10 -> 0.85 m/s)에서
    어디까지 추종 가능한지(목표선: 지팡이 사용 노인 하위 15% = 0.73 m/s, 보행신호 기준 0.70 m/s),
    그리고 워치독 정지 지연(200 ms) + 감속(0.4 m/s^2) 정지 거리를 함께 계산한다.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from mr_aruco.follow_control import FollowConfig, FollowController
from mr_aruco.tracking import PlanarPose, wrap_angle
from mr_person.ekf_fusion import ArucoObs, EKFFusionTracker, FusionConfig, LegObs, odom_to_base, odom_vel_to_base, PersonObs, RobotPose2D
from mr_person.follow_control_ff import FeedforwardFollowConfig, FeedforwardFollowController
from mr_person.person_geometry import RANGE_FOOT
from tracking_eval.plots import _setup_korean_font

_setup_korean_font()


def eval_speed_cap(v_cap: float, walk_speeds: list[float], feedforward: bool = True, dt: float = 0.05) -> list[dict]:
    rows = []
    for v_walk in walk_speeds:
        rx, ry, ryaw = 0.0, 0.0, 0.0
        px, py = 1.15, 0.0
        tracker = EKFFusionTracker(FusionConfig())
        ctrl = (
            FeedforwardFollowController(FeedforwardFollowConfig(max_linear_mps=v_cap, max_linear_accel=max(0.4, v_cap * 1.2)))
            if feedforward
            else FollowController(FollowConfig(max_linear_mps=v_cap, max_linear_accel=max(0.4, v_cap * 1.2)))
        )
        rng = np.random.default_rng(100)
        max_gap = 0.0
        lost = False
        steady_errs = []
        for k in range(int(18.0 / dt)):
            t = k * dt
            if t >= 2.0:
                px += v_walk * dt
            robot = RobotPose2D(rx, ry, ryaw)
            tx, ty = odom_to_base(px, py, robot)
            gt_r = math.hypot(tx, ty)
            aruco = ArucoObs(tx + float(rng.normal(0, 0.02)), ty + float(rng.normal(0, 0.02)), math.pi) if gt_r <= 4.0 else None
            legs = [LegObs(tx + float(rng.normal(0, 0.05)), ty + float(rng.normal(0, 0.05)), True)] if gt_r <= 4.0 else []
            persons = [PersonObs(math.atan2(ty, tx), gt_r, RANGE_FOOT, 0.2, 0.9, reid_sim_override=0.9, lower_color_sim_override=0.9, has_aruco=(aruco is not None))] if gt_r <= 4.5 else []
            out = tracker.step(t, robot, aruco=aruco, persons=persons, legs=legs)
            if feedforward:
                vx_bf, _ = odom_vel_to_base(out.est_vx_odom, out.est_vy_odom, robot)
                cmd = ctrl.step_with_velocity(out.track_pose_bf, out.compat_stamp_s, t, target_vx_bf=vx_bf)
            else:
                cmd = ctrl.step(out.track_pose_bf, out.compat_stamp_s, t)
            rx += cmd.v * dt
            if t >= 6.0:
                steady_errs.append(gt_r - 1.1)
                max_gap = max(max_gap, gt_r)
                if gt_r > 3.5 or out.state == 'LOST':
                    lost = True
                    break
        watchdog_dist_cm = v_cap * 0.20 * 100.0
        brake_dist_cm = (v_cap * v_cap) / (2.0 * max(0.4, v_cap * 1.2)) * 100.0
        rows.append({
            'v_cap_mps': v_cap,
            'walk_speed_mps': v_walk,
            'feedforward': feedforward,
            'mean_err_m': float(np.mean(steady_errs)) if steady_errs else float('nan'),
            'max_gap_m': float(max_gap),
            'kept_up': (not lost) and (max_gap < 2.2),
            'watchdog_stop_cm': round(watchdog_dist_cm, 1),
            'total_stop_cm': round(watchdog_dist_cm + brake_dist_cm, 1),
        })
    return rows


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--out-dir', type=Path, required=True)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    speeds = [0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.73, 0.80]
    all_rows = []
    for cap in (0.25, 0.50, 0.75):
        all_rows.extend(eval_speed_cap(cap, speeds, feedforward=True))

    out_json = args.out_dir / 'e10_speed_safety_tradeoff.json'
    out_json.write_text(json.dumps({'rows': all_rows}, indent=2, ensure_ascii=False))

    fig, ax = plt.subplots(figsize=(9.0, 5.2))
    colors = {0.25: '#EF4444', 0.50: '#F59E0B', 0.75: '#059669'}
    for cap in (0.25, 0.50, 0.75):
        sub = [r for r in all_rows if r['v_cap_mps'] == cap]
        xs = [r['walk_speed_mps'] for r in sub]
        ys = [min(3.5, r['max_gap_m']) for r in sub]
        wd = sub[0]['watchdog_stop_cm']
        ax.plot(xs, ys, '-o', color=colors[cap], lw=2.2, label=f'속도 상한 {cap:.2f} m/s (워치독 정지 {wd:.0f} cm)')

    ax.axvline(0.73, color='#1D4ED8', ls='--', lw=1.6, label='지팡이 사용 노인 하위 15% (0.73 m/s, 한음 외 2020)')
    ax.axvline(0.58, color='#6366F1', ls=':', lw=1.5, label='임상 고령자 평소 속도 (0.58 m/s, Peel 외 2013)')
    ax.axhline(2.2, color='#9CA3AF', ls='-.', lw=1.2, label='허용 이탈 상한 (2.2 m)')
    ax.set_xlabel('사용자 보행 속도 [m/s]', fontsize=11)
    ax.set_ylabel('최대 추종 거리 [m] (목표 1.1 m)', fontsize=11)
    ax.set_title('E10. 운용 속도 상한별 고령자 보행 추종 한계 vs 안전 정지 거리', fontsize=11.5, fontweight='bold')
    ax.grid(True, alpha=0.25)
    ax.legend(loc='upper left', fontsize=8.5)
    fig.tight_layout()
    fig.savefig(args.out_dir / 'e10_speed_safety_tradeoff.png', dpi=180)
    plt.close(fig)
    print(f'Saved E10 results -> {out_json}')


if __name__ == '__main__':
    main()
