#!/usr/bin/env python3
"""단계 A 폐루프(closed-loop) 기준선 vs 퓨전 vs 앞먹임(E4b) 고속 비교 러너.

- 기존 mr_aruco.tracking.MarkerTracker + mr_aruco.follow_control.FollowController (기준선)
- 제안 mr_person.ekf_fusion.EKFFusionTracker + 동일 FollowController (E4)
- 제안 EKFFusionTracker + mr_person.follow_control_ff.FeedforwardFollowController (E4b)
를 동일한 시드·센서 잡음 모델(설계서 §4.2, §5.1)에서 조건당 30회 비교해 JSON과 발표 그림을 만든다.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np

from mr_aruco.follow_control import FollowConfig, FollowController
from mr_aruco.tracking import MarkerTracker, PlanarPose, TrackConfig, wrap_angle
from mr_person.ekf_fusion import (
    ArucoObs,
    EKFFusionTracker,
    FusionConfig,
    LegObs,
    odom_to_base,
    odom_vel_to_base,
    PersonObs,
    RobotPose2D,
)
from mr_person.follow_control_ff import FeedforwardFollowConfig, FeedforwardFollowController
from mr_person.person_geometry import RANGE_FOOT, RANGE_WIDTH
from tracking_eval.metrics import aggregate_runs, compute_run_metrics, RunMetrics
from tracking_eval.plots import plot_e1_e4b_speed_lag, plot_e4_before_after

CAM_HALF_FOV_RAD = math.radians(33.8)


@dataclass
class SimSensorParams:
    aruco_dropout: float = 0.05
    aruco_max_angle_rad: float = math.radians(60.0)
    aruco_sigma_base: float = 0.015
    aruco_sigma_r2: float = 0.008
    person_bearing_sigma: float = math.radians(1.0)
    person_range_foot_sigma: float = 0.15
    person_range_width_sigma: float = 0.28
    lidar_sigma: float = 0.06
    lidar_recall: float = 0.93
    clutter_fp_per_min: float = 0.5


def run_closed_loop_episode(
    scenario: str,
    method: str,
    seed: int,
    walk_speed: float = 0.20,
    occ_duration_s: float = 3.0,
    same_clothes: bool = False,
    dt: float = 0.05,
    total_s: float = 24.0,
    sensor: SimSensorParams | None = None,
) -> RunMetrics:
    rng = np.random.default_rng(seed)
    sp = sensor or SimSensorParams()

    # 초기 배치: 로봇 (0, 0, 0), 사람 (1.15, 0, 0)
    rx, ry, ryaw = 0.0, 0.0, 0.0
    px, py, pyaw = 1.15, 0.0, 0.0
    pvx, pvy = 0.0, 0.0

    # 추적기/제어기 초기화
    baseline_tracker = MarkerTracker(TrackConfig())
    fusion_tracker = EKFFusionTracker(FusionConfig())
    ctrl = (
        FeedforwardFollowController(FeedforwardFollowConfig())
        if method == 'fusion_ff'
        else FollowController(FollowConfig())
    )

    samples: list[dict] = []
    steps = int(round(total_s / dt))
    marker_last_seen_t: float | None = None

    for k in range(steps):
        t = k * dt

        # ---- 시나리오별 사람 궤적 및 가시성 정의
        phase = 'walking'
        marker_facing = True
        cam_occluded = False
        lidar_occluded = False
        distractors: list[tuple[float, float, bool]] = []  # (x_o, y_o, same_clothes)

        if t < 2.0:
            phase = 'warmup'
            pvx, pvy = 0.0, 0.0
        elif scenario == 'S1':
            pvx, pvy = walk_speed, 0.0
            pyaw = 0.0
        elif scenario == 'S2':
            # 걷다 서다 (3초 정지 반복)
            if (6.0 <= t < 9.0) or (15.0 <= t < 18.0):
                phase = 'stopped'
                pvx, pvy = 0.0, 0.0
            else:
                pvx, pvy = walk_speed, 0.0
        elif scenario == 'S4':
            # 사용자가 옆/뒤로 돌아섬 (마커 불가시, 몸·라이다 가시)
            if 6.0 <= t < 12.0:
                phase = 'occluded' if t < 6.2 else 'turning'
                marker_facing = False
                pvx, pvy = walk_speed * 0.8, 0.0
                pyaw = math.pi * 0.75
            else:
                pvx, pvy = walk_speed, 0.0
                pyaw = 0.0
        elif scenario == 'S5':
            # 보행자 가로지름 (교차 중 1.2초 가림)
            pvx, pvy = walk_speed, 0.0
            if 7.0 <= t <= 11.0:
                phase = 'crossing'
                # 방해자가 로봇과 사용자 사이를 수직 횡단
                frac = (t - 7.0) / 4.0
                dx_o = rx + 0.75 * math.cos(ryaw)
                dy_o = ry + (-1.2 + 2.4 * frac)
                distractors.append((dx_o, dy_o, False))
                if abs(dy_o - py) < 0.35:
                    phase = 'occluded'
                    cam_occluded = True
                    lidar_occluded = True
        elif scenario == 'S6':
            # 비슷한 옷의 방해자가 나란히 걷다 엇갈림
            pvx, pvy = walk_speed, 0.0
            if 6.0 <= t <= 14.0:
                phase = 'crossing'
                if 8.5 <= t <= 9.5:
                    phase = 'occluded'
                    cam_occluded = True
                    marker_facing = False
                # 방해자가 옆(+0.65m)에서 따라오다 반대쪽(-0.65m)으로 갈라짐
                dy_off = 0.65 if t < 9.0 else -0.75 - 0.15 * (t - 9.0)
                distractors.append((px + 0.10, py + dy_off, same_clothes))
        elif scenario == 'S7':
            # 문 뒤로 완전 가림(occ_duration_s) 후 약간 옆쪽 각도에서 재출현
            if 7.0 <= t < 7.0 + occ_duration_s:
                phase = 'occluded'
                cam_occluded = True
                lidar_occluded = True
                marker_facing = False
                pvx, pvy = walk_speed * 0.5, 0.12
            elif t >= 7.0 + occ_duration_s:
                phase = 'reappeared' if t < 7.5 + occ_duration_s else 'walking'
                # 재출현 초반엔 옆모습(마커 안 보임) -> 1.5초 뒤 마커 다시 보임
                marker_facing = t >= (7.0 + occ_duration_s + 1.5)
                pvx, pvy = walk_speed, 0.0
            else:
                pvx, pvy = walk_speed, 0.0

        px += pvx * dt
        py += pvy * dt

        robot = RobotPose2D(rx, ry, ryaw)
        tx_bf, ty_bf = odom_to_base(px, py, robot)
        gt_r = math.hypot(tx_bf, ty_bf)
        gt_b = math.atan2(ty_bf, tx_bf)
        in_fov = (abs(gt_b) <= CAM_HALF_FOV_RAD) and (0.55 <= gt_r <= 4.5)

        # ---- 센서 관측 생성
        aruco_obs: ArucoObs | None = None
        if in_fov and not cam_occluded and marker_facing and rng.random() > sp.aruco_dropout:
            sig = sp.aruco_sigma_base + sp.aruco_sigma_r2 * (gt_r * gt_r)
            aruco_obs = ArucoObs(
                x=tx_bf + float(rng.normal(0.0, sig)),
                y=ty_bf + float(rng.normal(0.0, sig)),
                yaw=wrap_angle(gt_b + math.pi),
                marker_id=0,
            )

        person_obs: list[PersonObs] = []
        if in_fov and not cam_occluded:
            is_far = gt_r > 1.23
            sig_r = sp.person_range_foot_sigma if is_far else sp.person_range_width_sigma
            person_obs.append(PersonObs(
                bearing_rad=gt_b + float(rng.normal(0.0, sp.person_bearing_sigma)),
                range_m=max(0.4, gt_r + float(rng.normal(0.0, sig_r))),
                range_source=RANGE_FOOT if is_far else RANGE_WIDTH,
                truncation_ratio=0.65 if not is_far else 0.15,
                reid_sim_override=float(np.clip(rng.normal(0.84, 0.06), 0.0, 1.0)),
                lower_color_sim_override=float(np.clip(rng.normal(0.86, 0.05), 0.0, 1.0)),
                has_aruco=(aruco_obs is not None),
            ))

        leg_obs: list[LegObs] = []
        if not lidar_occluded and 0.4 <= gt_r <= 4.0 and rng.random() < sp.lidar_recall:
            leg_obs.append(LegObs(
                x=tx_bf + float(rng.normal(0.0, sp.lidar_sigma)),
                y=ty_bf + float(rng.normal(0.0, sp.lidar_sigma)),
                is_pair=True,
            ))

        # 방해자 관측 추가
        for dx_o, dy_o, d_same in distractors:
            dx_bf, dy_bf = odom_to_base(dx_o, dy_o, robot)
            dr = math.hypot(dx_bf, dy_bf)
            db = math.atan2(dy_bf, dx_bf)
            if abs(db) <= CAM_HALF_FOV_RAD and 0.45 <= dr <= 4.5:
                reid_mean = 0.56 if d_same else 0.30
                col_mean = 0.78 if d_same else 0.32
                person_obs.append(PersonObs(
                    bearing_rad=db + float(rng.normal(0.0, sp.person_bearing_sigma)),
                    range_m=max(0.4, dr + float(rng.normal(0.0, 0.20))),
                    range_source=RANGE_FOOT if dr > 1.23 else RANGE_WIDTH,
                    truncation_ratio=0.3,
                    reid_sim_override=float(np.clip(rng.normal(reid_mean, 0.08), 0.0, 1.0)),
                    lower_color_sim_override=float(np.clip(rng.normal(col_mean, 0.08), 0.0, 1.0)),
                    has_aruco=False,
                ))
            if 0.4 <= dr <= 4.0 and rng.random() < sp.lidar_recall:
                leg_obs.append(LegObs(
                    x=dx_bf + float(rng.normal(0.0, sp.lidar_sigma)),
                    y=dy_bf + float(rng.normal(0.0, sp.lidar_sigma)),
                    is_pair=True,
                ))

        # 정적 장애물 라이다 오검출 포아송 샘플
        if rng.random() < (sp.clutter_fp_per_min / 60.0) * dt:
            leg_obs.append(LegObs(
                x=float(rng.uniform(0.8, 3.0)),
                y=float(rng.uniform(-1.5, 1.5)),
                is_pair=False,
                confidence=0.45,
            ))

        # ---- 추적기 + 제어기 스텝
        if method == 'baseline':
            pose_in = PlanarPose(aruco_obs.x, aruco_obs.y, aruco_obs.yaw) if aruco_obs is not None else None
            tout = baseline_tracker.update(pose_in, t)
            if pose_in is not None and not tout.rejected_jump:
                marker_last_seen_t = t
            elif tout.status == 'LOST':
                marker_last_seen_t = None
            cmd = ctrl.step(tout.pose, marker_last_seen_t, t)
            st_name = tout.status
            est_r = tout.pose.range_m if tout.pose is not None else None
            est_b = tout.pose.bearing_rad if tout.pose is not None else None
            est_bf_xy = (tout.pose.x, tout.pose.y) if tout.pose is not None else None
        else:
            fout = fusion_tracker.step(t, robot, aruco=aruco_obs, persons=person_obs, legs=leg_obs)
            if method == 'fusion_ff':
                vx_bf, _ = odom_vel_to_base(fout.est_vx_odom, fout.est_vy_odom, robot)
                cmd = ctrl.step_with_velocity(fout.track_pose_bf, fout.compat_stamp_s, t, target_vx_bf=vx_bf)
            else:
                cmd = ctrl.step(fout.track_pose_bf, fout.compat_stamp_s, t)
            st_name = fout.state
            est_r = fout.track_pose_bf.range_m if fout.track_pose_bf is not None else None
            est_b = fout.track_pose_bf.bearing_rad if fout.track_pose_bf is not None else None
            est_bf_xy = (fout.track_pose_bf.x, fout.track_pose_bf.y) if fout.track_pose_bf is not None else None

        # 오추종 판정: 추정 위치가 사용자보다 방해자에 훨씬 가깝고 <0.45 m이면 오추종
        tracked_distractor = False
        if est_bf_xy is not None and distractors and st_name in ('TRACKING', 'TRACKING_MARKER', 'TRACKING_FUSED'):
            ex_o, ey_o = rx + math.cos(ryaw) * est_bf_xy[0] - math.sin(ryaw) * est_bf_xy[1], \
                         ry + math.sin(ryaw) * est_bf_xy[0] + math.cos(ryaw) * est_bf_xy[1]
            d_user = math.hypot(ex_o - px, ey_o - py)
            for dx_o, dy_o, _ in distractors:
                d_dist = math.hypot(ex_o - dx_o, ey_o - dy_o)
                if d_dist < 0.45 and d_dist + 0.25 < d_user:
                    tracked_distractor = True
                    break

        samples.append({
            't': t,
            'gt_range_m': gt_r,
            'gt_bearing_rad': gt_b,
            'est_range_m': est_r,
            'est_bearing_rad': est_b,
            'state': st_name,
            'phase': phase,
            'target_visible': in_fov and not cam_occluded,
            'tracked_is_distractor': tracked_distractor,
        })

        # 차동구동 로봇 기구학 적분
        rx += cmd.v * math.cos(ryaw) * dt
        ry += cmd.v * math.sin(ryaw) * dt
        ryaw = wrap_angle(ryaw + cmd.w * dt)

    return compute_run_metrics(samples, run_id=f'{scenario}_{method}_s{seed:02d}', scenario=scenario, method=method)


def run_stage_a_suite(out_dir: Path, n_runs: int = 30) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    summary_rows = []
    for scenario in ('S1', 'S2', 'S4', 'S5', 'S6', 'S7'):
        for method in ('baseline', 'fusion', 'fusion_ff'):
            runs = [
                run_closed_loop_episode(
                    scenario=scenario, method=method, seed=s,
                    walk_speed=0.20, occ_duration_s=3.0, same_clothes=(scenario == 'S6'),
                )
                for s in range(n_runs)
            ]
            summary_rows.append(aggregate_runs(runs))

    e4_path = out_dir / 'stage_a_e1_e4_summary.json'
    e4_path.write_text(json.dumps({'n_runs': n_runs, 'summary': summary_rows}, indent=2, ensure_ascii=False))
    plot_e4_before_after(e4_path, out_dir / 'stage_a_e4_before_after.png')

    # S1 속도별 정상상태 지연 (E1 + E4b)
    speeds = [0.10, 0.15, 0.20, 0.25, 0.30]
    speed_doc: dict[str, list[dict]] = {'baseline': [], 'fusion': [], 'fusion_ff': []}
    for method in ('baseline', 'fusion', 'fusion_ff'):
        for spd in speeds:
            runs = [run_closed_loop_episode('S1', method, seed=s, walk_speed=spd, total_s=20.0) for s in range(10)]
            agg = aggregate_runs(runs)
            speed_doc[method].append({
                'speed_mps': spd,
                'mean_lag_m': agg['follow_err_bias_m'],
                'rms_m': agg['follow_err_rms_m'],
            })
    spd_path = out_dir / 'stage_a_e1_e4b_speed_lag.json'
    spd_path.write_text(json.dumps(speed_doc, indent=2, ensure_ascii=False))
    plot_e1_e4b_speed_lag(spd_path, out_dir / 'stage_a_e1_e4b_speed_lag.png')
    return {'e4_summary': summary_rows, 'speed_lag': speed_doc}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--out-dir', type=Path, required=True)
    ap.add_argument('--runs', type=int, default=30)
    args = ap.parse_args()
    res = run_stage_a_suite(args.out_dir, n_runs=args.runs)
    print(f"{'Scen':4s} {'Method':10s} {'Reacq%':>7s} {'95%CI':>13s} {'Wrong':>6s} {'FollowRMS':>10s} {'EstRMS':>8s}")
    for r in res['e4_summary']:
        ci = f"[{r['reacquire_ci95_low']*100:4.0f},{r['reacquire_ci95_high']*100:4.0f}]"
        print(
            f"{r['scenario']:4s} {r['method']:10s} {r['reacquire_rate']*100:6.1f}% {ci:>13s} "
            f"{r['wrong_follow_events_total']:6d} {r['follow_err_rms_m']:9.3f}m {r['est_range_rms_m']:7.3f}m"
        )


if __name__ == '__main__':
    main()
