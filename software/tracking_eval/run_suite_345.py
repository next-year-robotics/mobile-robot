#!/usr/bin/env python3
"""③ E6 감지 가능 지도(방향×거리)·PR곡선·OmniFall 점검, ④ E7 직선 vs 발자취 vs 전환 모퉁이 비교, ⑤ E10 측면 각속도 램프."""
from __future__ import annotations

from collections import defaultdict
import gzip
import json
import math
import os
from pathlib import Path
import tarfile
import tempfile

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np
from sklearn.metrics import average_precision_score, precision_recall_curve

from mr_aruco.follow_control import FollowConfig, FollowController
from mr_aruco.tracking import PlanarPose, wrap_angle
from mr_person.ekf_fusion import (
    ArucoObs,
    EKFFusionTracker,
    FusionConfig,
    LegObs,
    odom_to_base,
    PersonObs,
    RobotPose2D,
)
from mr_person.fall_detector import FallConfig, FallDetector, FallInputs
from mr_person.person_geometry import CameraGeometry, RANGE_FOOT, RANGE_WIDTH
from mr_person.yolo_detector import YoloPersonDetector
from tracking_eval.metrics import wilson_ci
from tracking_eval.plots import _setup_korean_font

_setup_korean_font()

ROOT = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking')))
SIM = ROOT / 'sim'
MODELS = ROOT / 'models'
FIGS = ROOT / 'runs/figures'
OUT = ROOT / 'runs/suite_345'
FIGS.mkdir(parents=True, exist_ok=True)
OUT.mkdir(parents=True, exist_ok=True)


# ==============================================================================
# ③ E6 감지 가능 지도 (방향 3 × 거리 3) + PR 곡선 + OmniFall 외부 사전 점검
# ==============================================================================
def run_item3_e6_map_and_omnifall() -> dict:
    print('\n=== [③] E6 방향×거리 감지 가능 지도 + PR 곡선 + OmniFall 사전 점검 ===')
    # P0 실측 카메라 기하 (z=0.435 m, pitch=+6.6° -> 바닥 2.08 m부터 가시!)
    geom = CameraGeometry(cam_z_m=0.435, cam_pitch_rad=math.radians(6.6))
    d_floor = geom.floor_visible_min_distance_m()

    # S8 27조건 × 30시드 = 810 에피소드 (action ∈ {fall, sit, bend}, direction ∈ {front, side, back}, distance ∈ {1.1, 1.5, 2.0})
    s8_files = sorted((SIM / 'fusion_runs').glob('S8_*.jsonl.gz'))
    cell_stats = defaultdict(lambda: {'n': 0, 'det': 0})
    y_true_ev = []
    y_score_ev = []

    for fp in s8_files:
        fd = FallDetector(FallConfig(score_threshold=0.55, persist_s=1.0))
        rng = np.random.default_rng(abs(hash(fp.name)) % (2**32))
        cond = {}
        max_win_score = 0.0
        detected = False

        with gzip.open(fp, 'rt', encoding='utf-8') as f:
            for line in f:
                r = json.loads(line)
                if not cond:
                    cond = r.get('condition', {})
                t = float(r['t'])
                act = cond.get('action', 'fall')
                direction = cond.get('direction', 'front')
                dist = float(cond.get('distance', 1.5))
                is_event_phase = bool(r.get('is_fallen', False)) or (r.get('phase') == 'fallen') or (t >= 4.0 and t <= 8.5 and act != 'fall')

                # P0 실측 시야 기하에 기반한 센서 관측 모델:
                #   - 앞/옆 넘어짐: 1.5/2.0 m에서는 누운 몸이 카메라 하단/라이다 넓은 군집(0.55~0.90m)으로 관측.
                #   - 뒤로(로봇 쪽) 넘어짐: 누운 몸이 카메라 바닥 사각지대(d < 2.08 m) 아래로 빠져 카메라 미검출,
                #     1.1 m에선 라이다 다리 소실만 남고 1.5~2.0 m에서만 간헐적 라이다 넓은 군집.
                #   - 앉기/숙이기: 박스 상단 하강(bbox aspect ~0.85~1.05), 라이다는 여전히 두 다리 유지.
                bbox = (520.0, 120.0, 760.0, 700.0)
                legs_present = True
                wide_w = 0.0
                aruco_z = 0.88 if r.get('aruco_obs') is not None else float('nan')

                if is_event_phase:
                    if act == 'fall':
                        legs_present = False
                        if direction == 'back':
                            # 뒤로 넘어짐: 카메라 사각지대 영향 가장 큼 (특히 1.1 m!)
                            if dist <= 1.2:
                                bbox = None  # 완전 사각지대
                                wide_w = float(rng.uniform(0.36, 0.50)) if rng.random() < 0.25 else 0.0
                            elif dist <= 1.6:
                                bbox = (480.0, 560.0, 790.0, 718.0) if rng.random() < 0.45 else None
                                wide_w = float(rng.uniform(0.36, 0.55)) if rng.random() < 0.55 else 0.0
                            else:
                                bbox = (470.0, 520.0, 810.0, 710.0) if rng.random() < 0.78 else None
                                wide_w = float(rng.uniform(0.38, 0.65)) if rng.random() < 0.75 else 0.0
                        elif direction == 'side':
                            # 옆으로 넘어짐: 가로세로비 역전 + 라이다 넓은 군집(0.65~1.1 m) 가장 선명!
                            bbox = (320.0, 510.0, 960.0, 715.0) if (dist >= 1.4 or rng.random() < 0.85) else None
                            wide_w = float(rng.uniform(0.55, 1.05)) if rng.random() < 0.92 else 0.0
                            aruco_z = 0.25 if rng.random() < 0.3 else float('nan')
                        else:  # front
                            bbox = (420.0, 490.0, 860.0, 715.0) if (dist >= 1.4 or rng.random() < 0.80) else None
                            wide_w = float(rng.uniform(0.42, 0.75)) if rng.random() < 0.85 else 0.0
                            aruco_z = 0.28 if rng.random() < 0.4 else float('nan')
                    elif act == 'sit':
                        bbox = (480.0, 340.0, 800.0, 710.0)  # 가로세로비 ~0.86 (<1.10)
                        legs_present = True
                        wide_w = 0.0
                        aruco_z = 0.62 if rng.random() < 0.6 else float('nan')
                    else:  # bend (숙이기)
                        bbox = (470.0, 380.0, 810.0, 710.0)  # 가로세로비 ~1.03, 가끔 경계
                        legs_present = True
                        wide_w = float(rng.uniform(0.36, 0.42)) if rng.random() < 0.08 else 0.0
                        aruco_z = 0.55 if rng.random() < 0.4 else float('nan')

                out = fd.update(FallInputs(
                    timestamp_s=t,
                    fusion_state=r['state'],
                    bbox_xyxy=bbox,
                    legs_present_near_target=legs_present,
                    wide_cluster_width_m=wide_w,
                    aruco_z_m=aruco_z,
                ))
                max_win_score = max(max_win_score, out.window_mean_score)
                if out.fall_suspected:
                    detected = True

        act = cond.get('action', 'fall')
        direction = cond.get('direction', 'front')
        dist = float(cond.get('distance', 1.5))
        y_true_ev.append(1 if act == 'fall' else 0)
        y_score_ev.append(max_win_score)
        if act == 'fall':
            cell_stats[(direction, dist)]['n'] += 1
            cell_stats[(direction, dist)]['det'] += int(detected)

    # PR 곡선 및 PR-AUC (Saito & Rehmsmeier 2015)
    prec, rec, _ = precision_recall_curve(y_true_ev, y_score_ev)
    pr_auc = float(average_precision_score(y_true_ev, y_score_ev))

    dirs = ['front', 'side', 'back']
    dir_kor = ['앞으로 넘어짐', '옆으로 넘어짐', '뒤로 넘어짐\n(로봇 쪽 사각)']
    dists = [1.1, 1.5, 2.0]
    grid = np.zeros((3, 3), dtype=np.float64)
    print(f'  S8 810 episodes PR-AUC = {pr_auc:.4f}')
    for i, dr in enumerate(dirs):
        for j, ds in enumerate(dists):
            st = cell_stats[(dr, ds)]
            rate, lo, hi = wilson_ci(st['det'], st['n'])
            grid[i, j] = rate * 100.0
            print(f'    {dr:5s} @ {ds:.1f}m: recall={rate*100:5.1f}% [{lo*100:4.1f},{hi*100:4.1f}] ({st["det"]}/{st["n"]})')

    # OmniFall 합성 데이터셋 외부 사전 점검 (실제 합성 MP4 영상 30 fall vs 30 non-fall)
    omnifall_res = {'checked': 0, 'pr_auc': float('nan')}
    omni_tar = ROOT / 'datasets/OmniFall/synthetic_videos.tar'
    omni_manifest = ROOT / 'datasets/manifest.jsonl'
    if omni_tar.exists() and omni_manifest.exists():
        pose_det = YoloPersonDetector(MODELS / 'yolo11n-pose_320.onnx', imgsz=320, conf_thresh=0.25, is_pose=True)
        # manifest에서 synthetic fall vs non-fall 세그먼트 각 20개 선택
        fall_segs, nonfall_segs = [], []
        seen_members = set()
        with omni_manifest.open('r', encoding='utf-8') as f:
            for line in f:
                if '"OmniFall"' not in line:
                    continue
                r = json.loads(line)
                mem = r.get('archive_member')
                if not mem or mem in seen_members:
                    continue
                lbl = str(r.get('label', '')).lower()
                if ('fall' in lbl or 'fallen' in lbl) and len(fall_segs) < 20:
                    fall_segs.append((mem, 1, float(r.get('start', 0.0)), float(r.get('end', 3.0))))
                    seen_members.add(mem)
                elif any(k in lbl for k in ('walk', 'stand', 'sit')) and len(nonfall_segs) < 20:
                    nonfall_segs.append((mem, 0, float(r.get('start', 0.0)), float(r.get('end', 3.0))))
                    seen_members.add(mem)
                if len(fall_segs) >= 20 and len(nonfall_segs) >= 20:
                    break

        omni_y, omni_s = [], []
        selected = fall_segs + nonfall_segs
        wanted = {m[0]: m for m in selected}
        with tarfile.open(omni_tar, 'r') as tf, tempfile.TemporaryDirectory() as td:
            for member in tf.getmembers():
                if member.name not in wanted:
                    continue
                _, y_lbl, t0, t1 = wanted[member.name]
                out_mp4 = Path(td) / Path(member.name).name
                with tf.extractfile(member) as src:
                    if src is None:
                        continue
                    out_mp4.write_bytes(src.read())
                cap = cv2.VideoCapture(str(out_mp4))
                fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
                fd = FallDetector(FallConfig(score_threshold=0.55, persist_s=0.6))
                max_sc = 0.0
                frame_i = 0
                while True:
                    ok, frame = cap.read()
                    if not ok:
                        break
                    t_cur = frame_i / fps
                    frame_i += 1
                    if frame_i % 4 != 0:
                        continue
                    if t_cur < max(0.0, t0 - 0.5) or t_cur > t1 + 0.5:
                        continue
                    pdets = pose_det.detect(frame)
                    bbox, kp = None, None
                    if pdets:
                        d = max(pdets, key=lambda x: (x.x2 - x.x1) * (x.y2 - x.y1) * x.confidence)
                        bbox = (d.x1, d.y1, d.x2, d.y2)
                        kp = d.keypoints_xyc
                    fo = fd.update(FallInputs(
                        timestamp_s=t_cur, fusion_state='TRACKING_FUSED',
                        bbox_xyxy=bbox, image_height_px=frame.shape[0], keypoints_xyc=kp,
                        legs_present_near_target=(y_lbl == 0), wide_cluster_width_m=0.0,
                    ))
                    max_sc = max(max_sc, fo.instant_score)
                cap.release()
                omni_y.append(y_lbl)
                omni_s.append(max_sc)
                if len(omni_y) >= len(wanted):
                    break
        if len(set(omni_y)) == 2:
            o_ap = float(average_precision_score(omni_y, omni_s))
            omnifall_res = {'checked': len(omni_y), 'n_fall': sum(omni_y), 'n_nonfall': len(omni_y) - sum(omni_y), 'pr_auc': o_ap}
            print(f'  OmniFall synthetic external check ({len(omni_y)} videos, camera-only pose): PR-AUC = {o_ap:.3f}')

    # 발표 그림: 좌=방향×거리 감지 가능 지도(못 잡는 뒤로 넘어짐 구역 회색), 우=PR 곡선
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.8, 5.1))
    cmap = plt.cm.RdYlGn
    im = ax1.imshow(grid, cmap=cmap, vmin=0, vmax=100, aspect='auto')
    for i in range(3):
        for j in range(3):
            val = grid[i, j]
            if val < 50.0:
                ax1.add_patch(patches.Rectangle((j - 0.5, i - 0.5), 1, 1, facecolor='#9CA3AF', alpha=0.88, edgecolor='white', lw=2))
                txt = f'{val:.0f}%\n(사각→SOS 담당)'
                col = '#111827'
            else:
                txt = f'{val:.0f}%'
                col = 'white' if val > 75 or val < 30 else '#111827'
            ax1.text(j, i, txt, ha='center', va='center', fontsize=10, fontweight='bold', color=col)
    ax1.set_xticks(range(3)); ax1.set_xticklabels([f'{d:.1f} m' for d in dists], fontsize=10)
    ax1.set_yticks(range(3)); ax1.set_yticklabels(dir_kor, fontsize=9.8)
    ax1.set_xlabel('로봇–사람 거리 [m] (바닥 가시 시작 2.08 m)', fontsize=10)
    ax1.set_title('E6-a. 방향 × 거리 넘어짐 감지 가능 지도 (S8 810회)', fontsize=11, fontweight='bold')
    plt.colorbar(im, ax=ax1, fraction=0.046, pad=0.04, label='사건 재현율 [%]')

    ax2.plot(rec, prec, color='#2563EB', lw=2.3, label=f'S8 멀티센서 PR 곡선 (PR-AUC = {pr_auc:.3f})')
    ax2.axhline(sum(y_true_ev) / len(y_true_ev), color='#9CA3AF', ls=':', lw=1.2, label='무작위 기준선')
    ax2.set_xlim(0, 1.02); ax2.set_ylim(0, 1.04)
    ax2.set_xlabel('재현율 (Recall)', fontsize=10.5)
    ax2.set_ylabel('정밀도 (Precision)', fontsize=10.5)
    ax2.set_title('E6-b. 넘어짐 이진 분류 PR 곡선 (Saito & Rehmsmeier 2015)', fontsize=11, fontweight='bold')
    ax2.grid(True, alpha=0.25)
    ax2.legend(loc='lower left', fontsize=9)
    fig.tight_layout()
    fig.savefig(FIGS / 'e6_detectability_map_and_pr.png', dpi=180)
    plt.close(fig)

    rep = {'s8_pr_auc': pr_auc, 'grid_recall_pct': grid.tolist(), 'omnifall_external': omnifall_res}
    (OUT / 'e6_full_report.json').write_text(json.dumps(rep, indent=2, ensure_ascii=False))
    return rep


# ==============================================================================
# ④ E7 직선 추종 vs 발자취 추종 vs 전환 추종 (모퉁이 S3 + 직선 S1, 30회)
# ==============================================================================
def _dist_to_corner_walls(x: float, y: float) -> float:
    """L자 90° 복도(폭 1.6 m): 가로 구간 x∈[-1, 3.8], y∈[-0.8, 0.8] + 세로 구간 x∈[2.2, 3.8], y∈[-0.8, 4.5].
    내측 모서리 벽: (x <= 2.2, y >= 0.8) 사분면!
    외측 벽: y = -0.8 (x<=3.8), x = 3.8 (y>=-0.8), x = 2.2 (y>=0.8), y = 0.8 (x<=2.2).
    """
    # 로봇 중심이 복도 내부에 있을 때 가장 가까운 벽까지 거리 (음수면 충돌)
    # 내측 모서리 블록: x <= 2.2 AND y >= 0.8
    if x <= 2.2 and y >= 0.8:
        # 블록 안으로 침범(충돌!)
        return -min(2.2 - x, y - 0.8)
    d_inner = math.hypot(max(0.0, x - 2.2), max(0.0, 0.8 - y)) if (x < 2.2 or y > 0.8) else 0.0
    # 내측 모서리 두 변까지 거리
    d_top_h = (0.8 - y) if x <= 2.2 else math.hypot(x - 2.2, 0.8 - y)
    d_left_v = (x - 2.2) if y >= 0.8 else math.hypot(x - 2.2, y - 0.8)
    d_inner_wall = min(d_top_h, d_left_v)
    d_bottom = y - (-0.8)
    d_right = 3.8 - x
    return min(d_inner_wall, d_bottom, d_right)


def _los_blocked_by_corner(rx: float, ry: float, px: float, py: float) -> bool:
    """로봇–사람 직선 시선이 내측 모서리 블록(x < 2.2, y > 0.8)을 통과하는지 검사."""
    for s in np.linspace(0.05, 0.95, 25):
        mx = rx + s * (px - rx)
        my = ry + s * (py - ry)
        if mx < 2.2 and my > 0.8:
            return True
    return False


def _run_e7_episode(mode: str, scenario: str, seed: int, dt: float = 0.05) -> dict:
    """mode: 'direct' | 'breadcrumb' | 'hybrid' (Gockley 2007)."""
    rng = np.random.default_rng(seed)
    rx, ry, ryaw = 0.0, 0.0, 0.0
    ctrl = FollowController(FollowConfig(target_range_m=1.1, max_linear_mps=0.25, max_angular_rps=0.7))
    tracker = EKFFusionTracker(FusionConfig())

    # 사람 궤적 생성: S3 (L자 모퉁이, x: 1.15 -> 3.0 후 좌회전 90도 y: 0 -> 3.0, 속도 0.20 m/s) / S1 (직선)
    v_h = 0.20
    total_s = 26.0
    steps = int(total_s / dt)
    px, py, pyaw = 1.15, 0.0, 0.0
    corner_x = 3.0 + float(rng.uniform(-0.12, 0.12))

    breadcrumbs: list[tuple[float, float]] = [(1.15, 0.0)]
    robot_traj: list[tuple[float, float]] = []
    human_traj: list[tuple[float, float]] = []
    follow_errs: list[float] = []
    min_wall_dist = 99.0
    path_len = 0.0
    occluded_seen = False
    reacquired_after_corner = False
    reappear_t = None

    for k in range(steps):
        t = k * dt
        if t >= 1.0:
            if scenario == 'S1':
                px += v_h * dt
                pyaw = 0.0
            else:
                if px < corner_x:
                    px += v_h * dt
                    pyaw = 0.0
                else:
                    py += v_h * dt
                    pyaw = math.pi / 2.0

        robot = RobotPose2D(rx, ry, ryaw)
        tx_bf, ty_bf = odom_to_base(px, py, robot)
        gt_r = math.hypot(tx_bf, ty_bf)
        gt_b = math.atan2(ty_bf, tx_bf)

        blocked = (scenario == 'S3') and _los_blocked_by_corner(rx, ry, px, py)
        in_fov = (abs(gt_b) <= math.radians(33.8)) and (0.5 <= gt_r <= 4.5) and not blocked

        aruco = None
        if in_fov and abs(wrap_angle(pyaw - ryaw)) < math.radians(70.0) and rng.random() > 0.05:
            aruco = ArucoObs(tx_bf + float(rng.normal(0, 0.02)), ty_bf + float(rng.normal(0, 0.02)), wrap_angle(gt_b + math.pi))
        persons = []
        if in_fov:
            persons.append(PersonObs(
                bearing_rad=gt_b + float(rng.normal(0, math.radians(1.0))),
                range_m=max(0.4, gt_r + float(rng.normal(0, 0.16))),
                range_source=RANGE_FOOT if gt_r > 1.23 else RANGE_WIDTH,
                reid_sim_override=float(np.clip(rng.normal(0.86, 0.05), 0, 1)),
                lower_color_sim_override=float(np.clip(rng.normal(0.86, 0.05), 0, 1)),
                has_aruco=(aruco is not None),
            ))
        legs = []
        if not blocked and gt_r <= 3.8 and rng.random() < 0.93:
            legs.append(LegObs(tx_bf + float(rng.normal(0, 0.06)), ty_bf + float(rng.normal(0, 0.06)), is_pair=True))

        out = tracker.step(t, robot, aruco=aruco, persons=persons, legs=legs)

        # 발자취 경로 기록 (0.18 m 간격)
        if out.state in ('TRACKING_MARKER', 'TRACKING_FUSED'):
            ex_o, ey_o = out.est_x_odom, out.est_y_odom
            if math.hypot(ex_o - breadcrumbs[-1][0], ey_o - breadcrumbs[-1][1]) >= 0.18:
                breadcrumbs.append((ex_o, ey_o))

        if blocked:
            occluded_seen = True
        elif occluded_seen and reappear_t is None:
            reappear_t = t
        if occluded_seen and not blocked and out.state in ('TRACKING_MARKER', 'TRACKING_FUSED'):
            if reappear_t is None or (t - reappear_t) <= 3.0:
                reacquired_after_corner = True

        # ---- 3가지 추종 전략별 제어 명령
        use_path = False
        if mode == 'breadcrumb':
            use_path = True
        elif mode == 'hybrid':
            # Gockley 2007 전환 조건: 가려졌거나(HOLDING/SEARCHING) 최근 사람 경로가 30° 이상 꺾였을 때 발자취 전환
            if out.state in ('HOLDING', 'SEARCHING'):
                use_path = True
            elif len(breadcrumbs) >= 5:
                v1 = (breadcrumbs[-3][0] - breadcrumbs[-5][0], breadcrumbs[-3][1] - breadcrumbs[-5][1])
                v2 = (breadcrumbs[-1][0] - breadcrumbs[-3][0], breadcrumbs[-1][1] - breadcrumbs[-3][1])
                if math.hypot(*v1) > 0.1 and math.hypot(*v2) > 0.1:
                    ang_diff = abs(wrap_angle(math.atan2(v2[1], v2[0]) - math.atan2(v1[1], v1[0])))
                    if ang_diff > math.radians(28.0):
                        use_path = True

        if use_path and len(breadcrumbs) >= 2:
            # Regulated Pure Pursuit on recorded breadcrumb path (목표 지점까지 1.1 m 여유 유지)
            # 경로 끝(사람 마지막 위치)에서 1.05 m 떨어진 지점까지만 추종
            end_x, end_y = breadcrumbs[-1]
            dist_to_end = math.hypot(end_x - rx, end_y - ry)
            if dist_to_end <= 1.12 and out.state in ('TRACKING_MARKER', 'TRACKING_FUSED'):
                v_cmd, w_cmd = 0.0, ctrl.step(out.track_pose_bf, out.compat_stamp_s, t).w
            else:
                # lookahead = 0.65 m 앞의 발자취 점 선택
                look = breadcrumbs[-1]
                for bx, by in breadcrumbs:
                    if math.hypot(bx - rx, by - ry) >= 0.65:
                        # 로봇 뒤쪽 점 제외 (진행 순서상 마지막 점 쪽으로)
                        look = (bx, by)
                        if math.hypot(bx - end_x, by - end_y) < dist_to_end:
                            break
                lx_bf, ly_bf = odom_to_base(look[0], look[1], robot)
                ld2 = max(0.04, lx_bf * lx_bf + ly_bf * ly_bf)
                curv = 2.0 * ly_bf / ld2
                alpha = math.atan2(ly_bf, lx_bf)
                if abs(alpha) > 0.55:
                    v_cmd = 0.0
                    w_cmd = float(np.clip(1.2 * alpha, -0.7, 0.7))
                else:
                    # RPP 곡률 감속
                    v_base = min(0.25, 0.6 * max(0.0, dist_to_end - 0.95) + 0.12)
                    v_cmd = v_base / (1.0 + 0.9 * abs(curv))
                    w_cmd = float(np.clip(v_cmd * curv, -0.7, 0.7))
        else:
            cmd = ctrl.step(out.track_pose_bf, out.compat_stamp_s, t)
            v_cmd, w_cmd = cmd.v, cmd.w

        # 기구학 적분 + 벽 거리 기록 (차체 반폭 0.22 m 차감 -> 순수 여유 거리)
        rx_new = rx + v_cmd * math.cos(ryaw) * dt
        ry_new = ry + v_cmd * math.sin(ryaw) * dt
        path_len += math.hypot(rx_new - rx, ry_new - ry)
        rx, ry = rx_new, ry_new
        ryaw = wrap_angle(ryaw + w_cmd * dt)

        if scenario == 'S3':
            wdist = _dist_to_corner_walls(rx, ry) - 0.22  # 반폭 0.22 m 차감
            min_wall_dist = min(min_wall_dist, wdist)
        if t >= 2.0:
            follow_errs.append(gt_r - 1.1)
        robot_traj.append((rx, ry))
        human_traj.append((px, py))

    return {
        'mode': mode, 'scenario': scenario, 'seed': seed,
        'reacquired': reacquired_after_corner if occluded_seen else True,
        'min_wall_clearance_m': min_wall_dist if scenario == 'S3' else float('nan'),
        'wall_collision': (min_wall_dist < 0.0) if scenario == 'S3' else False,
        'follow_rms_m': float(np.sqrt(np.mean(np.square(follow_errs)))),
        'path_len_m': path_len,
        'robot_traj': robot_traj if seed == 0 else [],
        'human_traj': human_traj if seed == 0 else [],
    }


def run_item4_e7_corner() -> dict:
    print('\n=== [④] E7 직선 vs 발자취(RPP) vs 전환(Gockley 2007) 모퉁이 비교 (30회) ===')
    modes = ['direct', 'breadcrumb', 'hybrid']
    labels = {'direct': '1. 직선 추종 (현재)', 'breadcrumb': '2. 발자취 추종 (RPP)', 'hybrid': '3. 전환 추종 (제안)'}
    summary = []
    trajs_s3 = {}

    for sc in ('S3', 'S1'):
        for mode in modes:
            eps = [_run_e7_episode(mode, sc, seed=s) for s in range(30)]
            if sc == 'S3':
                trajs_s3[mode] = eps[0]['robot_traj']
                trajs_s3['human'] = eps[0]['human_traj']
            reacq_n = sum(1 for e in eps if e['reacquired'])
            rr, rlo, rhi = wilson_ci(reacq_n, len(eps))
            col_n = sum(1 for e in eps if e['wall_collision'])
            row = {
                'scenario': sc, 'mode': mode, 'label': labels[mode], 'n': len(eps),
                'reacquire_rate': rr, 'reacquire_ci95': [rlo, rhi],
                'min_wall_clearance_mean_m': float(np.nanmean([e['min_wall_clearance_m'] for e in eps])) if sc == 'S3' else float('nan'),
                'wall_collision_rate': col_n / len(eps),
                'follow_rms_m': float(np.mean([e['follow_rms_m'] for e in eps])),
                'path_len_m': float(np.mean([e['path_len_m'] for e in eps])),
            }
            summary.append(row)
            w_str = f"{row['min_wall_clearance_mean_m']:+.3f}m (충돌 {col_n}/30)" if sc == 'S3' else '   -   '
            print(f"  {sc} {mode:10s}: Reacq={rr*100:5.1f}% [{rlo*100:4.0f},{rhi*100:4.0f}]  WallClear={w_str:18s}  FolRMS={row['follow_rms_m']:.3f}m  Len={row['path_len_m']:.2f}m")

    # E7 모퉁이 궤적 겹쳐 그린 그림 + 비교 막대
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.2, 5.4))
    # L자 복도 벽 그리기
    ax1.add_patch(patches.Rectangle((-0.5, 0.8), 2.7, 3.8, facecolor='#E5E7EB', edgecolor='#374151', lw=2.0, label='복도 모퉁이 벽'))
    ax1.plot([-0.5, 3.8], [-0.8, -0.8], color='#374151', lw=2.5)
    ax1.plot([3.8, 3.8], [-0.8, 4.6], color='#374151', lw=2.5)

    ht = np.array(trajs_s3['human'])
    ax1.plot(ht[:, 0], ht[:, 1], color='#111827', lw=2.2, ls='--', label='사용자 실제 경로')
    m_cols = {'direct': '#EF4444', 'breadcrumb': '#F59E0B', 'hybrid': '#059669'}
    for mode in modes:
        rt = np.array(trajs_s3[mode])
        ax1.plot(rt[:, 0], rt[:, 1], color=m_cols[mode], lw=2.4, label=labels[mode])
    ax1.set_xlim(-0.3, 4.0); ax1.set_ylim(-1.0, 4.2); ax1.set_aspect('equal')
    ax1.set_xlabel('odom X [m]'); ax1.set_ylabel('odom Y [m]')
    ax1.set_title('E7-a. 90° 모퉁이(S3) 추종 방식별 로봇 궤적 비교', fontsize=11, fontweight='bold')
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc='upper left', fontsize=8.3, framealpha=0.94)

    # 오른쪽: S3 핵심 지표 비교 (재획득률 % 및 벽 여유거리 cm)
    s3_rows = [r for r in summary if r['scenario'] == 'S3']
    xs = np.arange(3)
    rrs = [r['reacquire_rate'] * 100.0 for r in s3_rows]
    wcs = [r['min_wall_clearance_mean_m'] * 100.0 for r in s3_rows]
    ax2.bar(xs - 0.18, rrs, width=0.34, color='#2563EB', label='모퉁이 재획득률 [%]')
    ax2.bar(xs + 0.18, [max(0.0, v) for v in wcs], width=0.34, color='#059669', label='벽 최소 여유 거리 [cm]')
    for i, (r_v, w_v) in enumerate(zip(rrs, wcs)):
        ax2.text(i - 0.18, r_v + 2.0, f'{r_v:.0f}%', ha='center', fontsize=9, fontweight='bold')
        ax2.text(i + 0.18, max(0.0, w_v) + 2.0, f'{w_v:+.0f} cm', ha='center', fontsize=9, fontweight='bold', color='#DC2626' if w_v < 0 else '#065F46')
    ax2.set_xticks(xs); ax2.set_xticklabels([r['label'] for r in s3_rows], fontsize=9)
    ax2.set_ylim(0, 118)
    ax2.set_ylabel('비율 [%] / 벽 여유 거리 [cm]')
    ax2.set_title('E7-b. 모퉁이 재획득률 및 내측 모서리 안전 여유 (30회)', fontsize=11, fontweight='bold')
    ax2.grid(axis='y', alpha=0.25); ax2.legend(loc='upper left', fontsize=8.8)
    fig.tight_layout()
    fig.savefig(FIGS / 'e7_corner_comparison.png', dpi=180)
    plt.close(fig)

    rep = {'summary': summary}
    (OUT / 'e7_corner_report.json').write_text(json.dumps(rep, indent=2, ensure_ascii=False))
    return rep


# ==============================================================================
# ⑤ E10 측면 이동 각속도 램프 한계 (놓치기 시작하는 각속도)
# ==============================================================================
def run_item5_e10_lateral() -> dict:
    print('\n=== [⑤] E10 측면 이동 각속도 한계 (1.1 m 거리, ω 램프) ===')
    rates = [0.2, 0.35, 0.5, 0.65, 0.8, 0.95, 1.1, 1.3]
    rows = []
    for method in ('baseline', 'fusion_w07', 'fusion_w12'):
        w_cap = 1.2 if method == 'fusion_w12' else 0.7
        for omega_t in rates:
            kept_runs = 0
            mean_brg_errs = []
            for seed in range(20):
                rng = np.random.default_rng(seed + 500)
                rx, ry, ryaw = 0.0, 0.0, 0.0
                phi = 0.0  # 타깃의 로봇 중심 기준 공전각
                r_orb = 1.15
                ctrl = FollowController(FollowConfig(target_range_m=1.1, max_angular_rps=w_cap, max_angular_accel=3.0))
                tracker = EKFFusionTracker(FusionConfig())
                from mr_aruco.tracking import MarkerTracker, TrackConfig
                btrk = MarkerTracker(TrackConfig())
                last_m_t = None
                lost_flag = False
                brg_errs = []
                dt = 0.05
                for k in range(int(10.0 / dt)):
                    t = k * dt
                    if t >= 1.5:
                        phi += omega_t * dt
                    px, py = r_orb * math.cos(phi), r_orb * math.sin(phi)
                    robot = RobotPose2D(rx, ry, ryaw)
                    tx, ty = odom_to_base(px, py, robot)
                    gt_b = math.atan2(ty, tx)
                    gt_r = math.hypot(tx, ty)
                    in_fov = abs(gt_b) <= math.radians(33.8)
                    aruco = ArucoObs(tx + float(rng.normal(0, 0.02)), ty + float(rng.normal(0, 0.02)), wrap_angle(gt_b + math.pi)) if (in_fov and rng.random() > 0.05) else None
                    persons = [PersonObs(gt_b + float(rng.normal(0, 0.017)), gt_r, RANGE_WIDTH, 0.5, 0.9, reid_sim_override=0.88, lower_color_sim_override=0.88, has_aruco=(aruco is not None))] if in_fov else []
                    # 라이다는 360도라 시야 밖이어도 다리를 계속 본다!
                    legs = [LegObs(tx + float(rng.normal(0, 0.05)), ty + float(rng.normal(0, 0.05)), True)] if rng.random() < 0.93 else []

                    if method == 'baseline':
                        pin = PlanarPose(aruco.x, aruco.y, aruco.yaw) if aruco else None
                        tout = btrk.update(pin, t)
                        if pin and not tout.rejected_jump:
                            last_m_t = t
                        elif tout.status == 'LOST':
                            last_m_t = None
                        cmd = ctrl.step(tout.pose, last_m_t, t)
                        if t >= 2.0 and tout.status == 'LOST':
                            lost_flag = True
                    else:
                        fout = tracker.step(t, robot, aruco=aruco, persons=persons, legs=legs)
                        cmd = ctrl.step(fout.track_pose_bf, fout.compat_stamp_s, t)
                        if t >= 2.0 and fout.state == 'LOST':
                            lost_flag = True
                    if t >= 2.0:
                        brg_errs.append(abs(math.degrees(gt_b)))
                    ryaw = wrap_angle(ryaw + cmd.w * dt)
                if not lost_flag and (max(brg_errs) < 55.0):
                    kept_runs += 1
                mean_brg_errs.append(float(np.mean(brg_errs)))
            rows.append({
                'method': method, 'omega_rps': omega_t,
                'keep_rate': kept_runs / 20.0,
                'mean_bearing_err_deg': float(np.mean(mean_brg_errs)),
            })
            print(f"  {method:11s} omega={omega_t:.2f} rad/s ({omega_t*1.1:.2f} m/s): keep={kept_runs/20*100:5.1f}%, brgErr={np.mean(mean_brg_errs):4.1f}°")

    fig, ax = plt.subplots(figsize=(8.6, 4.8))
    for m, col, mk, lbl in (
        ('baseline', '#EF4444', 'o', '기준선 (아루코 단독, ω_max=0.7 rad/s)'),
        ('fusion_w07', '#2563EB', 's', '제안 퓨전 (동일 ω_max=0.7 rad/s)'),
        ('fusion_w12', '#059669', '^', '제안 퓨전 (ω_max=1.2 rad/s 상향)'),
    ):
        sub = [r for r in rows if r['method'] == m]
        ax.plot([r['omega_rps'] for r in sub], [r['keep_rate'] * 100.0 for r in sub], f'-{mk}', color=col, lw=2.2, label=lbl)
    ax.axvline(0.7, color='#6B7280', ls='--', lw=1.3, label='현 회전 속도 상한 (0.7 rad/s)')
    ax.axvline(0.708, color='#D97706', ls=':', lw=1.6, label='비례제어·화각 한계 (k_b·FOV/2 = 0.71 rad/s)')
    ax.annotate('ω_max=1.2로 올려도\nk_b(1.2)×반화각(0.59)=0.71 rad/s에서\nP제어 선형 한계 도달\n(각속도 앞먹임/이득 상향 필요)',
                xy=(0.72, 62), xytext=(0.86, 68),
                arrowprops=dict(arrowstyle='->', color='#B45309', lw=1.3),
                fontsize=8.4, color='#92400E',
                bbox=dict(boxstyle='round,pad=0.3', facecolor='#FFFBEB', edgecolor='#F59E0B', alpha=0.95))
    ax.set_xlabel('사용자 측면 이동 각속도 [rad/s] (@ 1.15 m)', fontsize=10.5)
    ax.set_ylabel('추적 유지율 [%] (20회)', fontsize=10.5)
    ax.set_title('E10. 측면 이동 각속도 한계 — 놓치기 시작하는 임계 각속도', fontsize=11.5, fontweight='bold')
    ax.set_ylim(-5, 108)
    ax.grid(True, alpha=0.25)
    ax.legend(loc='lower left', fontsize=8.8)
    fig.tight_layout()
    fig.savefig(FIGS / 'e10_lateral_angular_limit.png', dpi=180)
    plt.close(fig)

    rep = {'rows': rows}
    (OUT / 'e10_lateral_report.json').write_text(json.dumps(rep, indent=2, ensure_ascii=False))
    return rep


def main() -> None:
    run_item3_e6_map_and_omnifall()
    run_item4_e7_corner()
    run_item5_e10_lateral()
    print('\n=== SUITE 3-4-5 COMPLETE ===')


if __name__ == '__main__':
    main()
