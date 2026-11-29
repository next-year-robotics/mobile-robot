#!/usr/bin/env python3
"""실물 동적 주행 A/B 11개 MCAP 전수 분석기.

- 모든 11개 백(baseline 5개, fusion 5개, fusion_ff 1개)의 활성 추종 구간을 자동 식별
  (/cmd_vel_follow 활성 구간에서 /cmd_vel_teleop 수동 복귀 구간 분리)
- 1) 시나리오별 A/B 비교 (S4, S5, S6, S7, S1S2)
- 2) fusion 백 내부 동일 시각 동기 비교 (/marker_track vs /target_track)
- 3) S7 정상->이상->회복 실물 타임라인 데이터 추출
- 4) S1/S2 E1 vs E4b (칼만 속도 앞먹임) 추종 거리 지연·RMS·후진 0 검증
- 5) fusion_S6_01 1차 실패 원인 정밀 진단 (구동/오도메트리/센서/상태기계)
"""
from __future__ import annotations

from collections import Counter
import datetime
import json
import math
import os
from pathlib import Path
from typing import Any

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
import yaml

ROOT = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking')))
DRIVE_DIR = ROOT / 'runs/real_drive'
OUT_DIR = ROOT / 'runs/real_analysis'
OUT_DIR.mkdir(parents=True, exist_ok=True)

KST = datetime.timezone(datetime.timedelta(hours=9))

DEBUG_STATE = {
    0: 'TRACKING_MARKER',
    1: 'TRACKING_FUSED',
    2: 'HOLDING',
    3: 'SEARCHING',
    4: 'LOST',
}
TRACK_STATUS = {
    0: 'LOST',
    1: 'TRACKING',
    2: 'HOLDING',
}

BAG_SPECS = [
    ('baseline_S5_01', 'S5', 'baseline', 'B-1'),
    ('fusion_S5_01', 'S5', 'fusion', 'B-2'),
    ('baseline_S6_01', 'S6', 'baseline', 'B-3'),
    ('fusion_S6_01', 'S6', 'fusion_fail_attempt1', 'B-4a'),
    ('fusion_S6_02', 'S6', 'fusion', 'B-4b'),
    ('baseline_S4_01', 'S4', 'baseline', 'C-1'),
    ('fusion_S4_01', 'S4', 'fusion', 'C-2'),
    ('baseline_S7_01', 'S7', 'baseline', 'C-3'),
    ('fusion_S7_01', 'S7', 'fusion', 'C-4'),
    ('baseline_S1S2_01', 'S1S2', 'baseline', 'C-5'),
    ('fusion_ff_S1S2_01', 'S1S2', 'fusion_ff', 'C-6'),
]


def _quat_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _load_bag(bag_dir: Path) -> dict[str, Any]:
    meta_raw = yaml.safe_load((bag_dir / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    start_ns = int(meta_raw['starting_time']['nanoseconds_since_epoch'])
    dur_s = float(meta_raw['duration']['nanoseconds']) * 1e-9

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='mcap'),
        rosbag2_py.ConverterOptions('cdr', 'cdr'),
    )
    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = {
        '/aruco_detections',
        '/marker_track',
        '/target_track',
        '/target_fusion/debug',
        '/person_candidates',
        '/leg_candidates',
        '/cmd_vel_follow',
        '/cmd_vel_teleop',
        '/cmd_vel',
        '/odom',
        '/odometry/filtered',
        '/imu/data',
    }
    msg_cls = {tp: get_message(topic_types[tp]) for tp in wanted if tp in topic_types}

    data: dict[str, list[dict[str, Any]]] = {tp: [] for tp in wanted}
    t0_s: float | None = None

    while reader.has_next():
        topic, raw, ts_ns = reader.read_next()
        if t0_s is None:
            t0_s = ts_ns * 1e-9
        if topic not in msg_cls:
            continue
        t = ts_ns * 1e-9 - t0_s
        msg = deserialize_message(raw, msg_cls[topic])

        if topic == '/aruco_detections':
            mids = [int(m.marker_id) for m in msg.markers]
            m0 = next((m for m in msg.markers if int(m.marker_id) == 0), None)
            rec = {'t': t, 'ids': mids, 'has0': m0 is not None}
            if m0 is not None:
                p = m0.pose.position
                rec['x'] = float(p.x)
                rec['y'] = float(p.y)
                rec['z'] = float(p.z)
            data[topic].append(rec)

        elif topic in ('/marker_track', '/target_track'):
            data[topic].append({
                't': t,
                'status': int(msg.status),
                'status_name': TRACK_STATUS.get(int(msg.status), 'LOST'),
                'locked': bool(msg.locked),
                'x': float(msg.x),
                'y': float(msg.y),
                'r': math.hypot(float(msg.x), float(msg.y)),
                'b': math.atan2(float(msg.y), float(msg.x)),
                'hold_duration': float(msg.hold_duration),
                'rejected_jump': bool(msg.rejected_jump),
            })

        elif topic == '/target_fusion/debug':
            data[topic].append({
                't': t,
                'state': int(msg.state),
                'state_name': DEBUG_STATE.get(int(msg.state), 'LOST'),
                'est_x': float(msg.est_x),
                'est_y': float(msg.est_y),
                'est_vx': float(msg.est_vx),
                'est_vy': float(msg.est_vy),
                'est_speed': math.hypot(float(msg.est_vx), float(msg.est_vy)),
                'cov_xx': float(msg.cov_xx),
                'cov_yy': float(msg.cov_yy),
                'prob': float(msg.best_identity_prob),
                'maha2': float(msg.best_mahalanobis2),
                't_aruco': float(msg.time_since_aruco_s),
                'streak': int(msg.reacquire_streak),
                'used_aruco': bool(msg.used_aruco),
                'used_person': bool(msg.used_person),
                'used_lidar': bool(msg.used_lidar),
                'fall_score': float(msg.fall_score),
                'fall_suspected': bool(msg.fall_suspected),
                'search_yaw': float(msg.search_target_yaw),
            })

        elif topic == '/person_candidates':
            cands = []
            for c in msg.candidates:
                cands.append({
                    'conf': float(c.det_confidence),
                    'brg': float(c.bearing_rad),
                    'rng': float(c.range_m) if math.isfinite(c.range_m) else None,
                    'rsrc': int(c.range_source),
                    'trunc': float(c.truncation_ratio),
                    'masked': bool(c.marker_masked),
                    'has_reid': len(c.reid_embedding) > 0,
                    'x1': float(c.x1), 'x2': float(c.x2), 'y1': float(c.y1), 'y2': float(c.y2),
                })
            data[topic].append({
                't': t,
                'n': len(cands),
                'ms': float(msg.inference_ms),
                'reid_ran': bool(msg.reid_ran),
                'pose_ran': bool(msg.pose_ran),
                'cands': cands,
            })

        elif topic == '/leg_candidates':
            data[topic].append({
                't': t,
                'n': len(msg.candidates),
                'n_pairs': sum(1 for c in msg.candidates if c.is_pair),
                'cands': [
                    {
                        'x': float(c.x), 'y': float(c.y),
                        'r': float(c.range_m), 'b': float(c.bearing_rad),
                        'pair': bool(c.is_pair),
                    }
                    for c in msg.candidates
                ],
            })

        elif topic in ('/cmd_vel_follow', '/cmd_vel_teleop', '/cmd_vel'):
            tw = msg.twist
            data[topic].append({
                't': t,
                'vx': float(tw.linear.x),
                'wz': float(tw.angular.z),
            })

        elif topic in ('/odom', '/odometry/filtered'):
            p = msg.pose.pose.position
            yaw = _quat_to_yaw(msg.pose.pose.orientation)
            tw = msg.twist.twist
            data[topic].append({
                't': t,
                'x': float(p.x),
                'y': float(p.y),
                'yaw': yaw,
                'vx': float(tw.linear.x),
                'wz': float(tw.angular.z),
            })

        elif topic == '/imu/data':
            data[topic].append({
                't': t,
                'wz': float(msg.angular_velocity.z),
                'ax': float(msg.linear_acceleration.x),
                'ay': float(msg.linear_acceleration.y),
            })

    # Ensure chronological order per topic (some MCAPs without message index can be slightly unsorted)
    for tp in data:
        data[tp].sort(key=lambda r: r['t'])

    return {
        'start_epoch_s': start_ns * 1e-9,
        'start_kst': datetime.datetime.fromtimestamp(start_ns * 1e-9, KST).strftime('%Y-%m-%d %H:%M:%S'),
        'duration_s': dur_s,
        'data': data,
    }


def _find_intervals(times: list[float], gap_s: float = 1.5) -> list[tuple[float, float, int]]:
    if not times:
        return []
    out = []
    s = times[0]
    p = times[0]
    cnt = 1
    for t in times[1:]:
        if t - p > gap_s:
            out.append((s, p, cnt))
            s = t
            cnt = 1
        else:
            cnt += 1
        p = t
    out.append((s, p, cnt))
    return out


def _active_follow_window(bag: dict[str, Any]) -> tuple[float, float, list[tuple[float, float, int]]]:
    """/cmd_vel_follow가 비영 또는 연속 발행되는 핵심 활성 구간 식별."""
    fol = bag['data']['/cmd_vel_follow']
    tel = bag['data']['/cmd_vel_teleop']
    # Non-zero follow commands or continuous follow stream
    nz_fol = [r['t'] for r in fol if abs(r['vx']) > 1e-3 or abs(r['wz']) > 1e-3]
    all_fol = [r['t'] for r in fol]
    fol_ivs = _find_intervals(all_fol, gap_s=2.0)
    nz_ivs = _find_intervals(nz_fol, gap_s=4.0)
    tel_ivs = _find_intervals([r['t'] for r in tel if abs(r['vx']) > 1e-3 or abs(r['wz']) > 1e-3], gap_s=2.0)
    if not all_fol:
        return 0.0, bag['duration_s'], []
    # Find largest follow interval (duration) that is the actual test run
    # Wait: follow_node only publishes /cmd_vel_follow when enabled AND (tracking or stopping)!
    # So the span from first non-zero /cmd_vel_follow to last /cmd_vel_follow (excluding trailing teleop)
    # Wait: check if teleop happened BEFORE or AFTER follow!
    if nz_fol:
        t_start = max(0.0, nz_fol[0] - 1.0)
        t_end = min(bag['duration_s'], nz_fol[-1] + 2.0)
    else:
        t_start = all_fol[0]
        t_end = all_fol[-1]
    return t_start, t_end, tel_ivs


def _window_slice(rows: list[dict], t0: float, t1: float) -> list[dict]:
    return [r for r in rows if t0 <= r['t'] <= t1]


def _count_transitions(states: list[str], target_state: str) -> int:
    cnt = 0
    prev = None
    for s in states:
        if s == target_state and prev != target_state:
            cnt += 1
        prev = s
    return cnt


def _dropout_episodes(
    rows: list[dict],
    key: str,
    lost_values: set[str],
    min_dur_s: float = 0.25,
) -> list[dict[str, float]]:
    """연속 이탈/상실 구간 추출."""
    eps = []
    in_ep = False
    t_s = 0.0
    for r in rows:
        is_lost = r[key] in lost_values
        if is_lost and not in_ep:
            in_ep = True
            t_s = r['t']
        elif not is_lost and in_ep:
            dur = r['t'] - t_s
            if dur >= min_dur_s:
                eps.append({'start_t': round(t_s, 3), 'end_t': round(r['t'], 3), 'dur_s': round(dur, 3), 'recovered': True})
            in_ep = False
    if in_ep and rows:
        dur = rows[-1]['t'] - t_s
        if dur >= min_dur_s:
            eps.append({'start_t': round(t_s, 3), 'end_t': round(rows[-1]['t'], 3), 'dur_s': round(dur, 3), 'recovered': False})
    return eps


def _travel_stats(odom_rows: list[dict]) -> dict[str, float]:
    if len(odom_rows) < 2:
        return {'dist_m': 0.0, 'net_disp_m': 0.0, 'cum_yaw_deg': 0.0, 'max_vx': 0.0, 'max_abs_wz': 0.0}
    dist = 0.0
    cyaw = 0.0
    for a, b in zip(odom_rows[:-1], odom_rows[1:]):
        dist += math.hypot(b['x'] - a['x'], b['y'] - a['y'])
        cyaw += abs(_wrap(b['yaw'] - a['yaw']))
    net = math.hypot(odom_rows[-1]['x'] - odom_rows[0]['x'], odom_rows[-1]['y'] - odom_rows[0]['y'])
    return {
        'dist_m': round(dist, 3),
        'net_disp_m': round(net, 3),
        'cum_yaw_deg': round(math.degrees(cyaw), 1),
        'max_vx': round(max(r['vx'] for r in odom_rows), 3),
        'min_vx': round(min(r['vx'] for r in odom_rows), 3),
        'max_abs_wz': round(max(abs(r['wz']) for r in odom_rows), 3),
    }


def _analyze_s1s2_distance(bag: dict[str, Any], method: str, t0: float, t1: float) -> dict[str, Any]:
    """S1/S2 직선 정속 보행 + 정지: ArUco PnP를 정밀 거리 GT로 사용하여 추종 지연(d - 1.1m) 및 후진 0 검증."""
    mt = _window_slice(bag['data']['/marker_track'], t0, t1)
    fol = _window_slice(bag['data']['/cmd_vel_follow'], t0, t1)
    odom = _window_slice(bag['data']['/odometry/filtered'] or bag['data']['/odom'], t0, t1)
    dbg = _window_slice(bag['data']['/target_fusion/debug'], t0, t1)

    # Align marker_track (TRACKING only -> true ArUco PnP range) with odom speed and cmd_vel_follow
    pts = []
    fi, oi, di = 0, 0, 0
    for m in mt:
        if m['status_name'] != 'TRACKING':
            continue
        t = m['t']
        while fi + 1 < len(fol) and fol[fi + 1]['t'] <= t:
            fi += 1
        while oi + 1 < len(odom) and odom[oi + 1]['t'] <= t:
            oi += 1
        while di + 1 < len(dbg) and dbg[di + 1]['t'] <= t:
            di += 1
        f_vx = fol[fi]['vx'] if fol and abs(fol[fi]['t'] - t) < 0.25 else 0.0
        f_wz = fol[fi]['wz'] if fol and abs(fol[fi]['t'] - t) < 0.25 else 0.0
        o_vx = odom[oi]['vx'] if odom and abs(odom[oi]['t'] - t) < 0.25 else 0.0
        d_vx = dbg[di]['est_vx'] if dbg and abs(dbg[di]['t'] - t) < 0.25 else None
        d_spd = dbg[di]['est_speed'] if dbg and abs(dbg[di]['t'] - t) < 0.25 else None
        pts.append({
            't': round(t, 3),
            'range_m': round(m['r'], 4),
            'err_110_m': round(m['r'] - 1.10, 4),
            'bearing_deg': round(math.degrees(m['b']), 2),
            'cmd_vx': round(f_vx, 4),
            'cmd_wz': round(f_wz, 4),
            'odom_vx': round(o_vx, 4),
            'est_speed': round(d_spd, 4) if d_spd is not None else None,
        })

    if not pts:
        return {}
    errs = np.array([p['err_110_m'] for p in pts])
    # Moving subset: robot actually driving forward (cmd_vx >= 0.05 m/s)
    mov = [p for p in pts if p['cmd_vx'] >= 0.05]
    mov_errs = np.array([p['err_110_m'] for p in mov]) if mov else np.array([])
    # High-speed subset: cmd_vx >= 0.10 m/s
    fast = [p for p in pts if p['cmd_vx'] >= 0.10]
    fast_errs = np.array([p['err_110_m'] for p in fast]) if fast else np.array([])

    # Zero-reverse check across all /cmd_vel_follow
    min_cmd_vx = min((r['vx'] for r in fol), default=0.0)
    n_neg_vx = sum(1 for r in fol if r['vx'] < -1e-4)

    return {
        'n_aruco_tracking_samples': len(pts),
        'all_err_rms_m': round(float(np.sqrt(np.mean(errs ** 2))), 4),
        'all_err_mean_m': round(float(np.mean(errs)), 4),
        'all_err_p95_m': round(float(np.percentile(np.abs(errs), 95)), 4),
        'moving_n': len(mov),
        'moving_err_rms_m': round(float(np.sqrt(np.mean(mov_errs ** 2))), 4) if len(mov_errs) else None,
        'moving_err_mean_m': round(float(np.mean(mov_errs)), 4) if len(mov_errs) else None,
        'moving_err_p95_m': round(float(np.percentile(np.abs(mov_errs), 95)), 4) if len(mov_errs) else None,
        'moving_mean_cmd_vx': round(float(np.mean([p['cmd_vx'] for p in mov])), 4) if mov else None,
        'moving_mean_odom_vx': round(float(np.mean([p['odom_vx'] for p in mov])), 4) if mov else None,
        'fast_n': len(fast),
        'fast_err_rms_m': round(float(np.sqrt(np.mean(fast_errs ** 2))), 4) if len(fast_errs) else None,
        'fast_err_mean_m': round(float(np.mean(fast_errs)), 4) if len(fast_errs) else None,
        'min_cmd_vx': round(float(min_cmd_vx), 5),
        'n_reverse_cmds': int(n_neg_vx),
        'series': pts,
    }


def _diagnose_s6_01(bag: dict[str, Any]) -> dict[str, Any]:
    """fusion_S6_01 1차 실패 정밀 진단: 1초 bin 타임라인 + odom vs imu yaw 비교 + 센서/상태 전이."""
    dbg = bag['data']['/target_fusion/debug']
    mt = bag['data']['/marker_track']
    tt = bag['data']['/target_track']
    fol = bag['data']['/cmd_vel_follow']
    tel = bag['data']['/cmd_vel_teleop']
    cmd = bag['data']['/cmd_vel']
    odom = bag['data']['/odom']
    filt = bag['data']['/odometry/filtered']
    imu = bag['data']['/imu/data']
    pers = bag['data']['/person_candidates']
    legs = bag['data']['/leg_candidates']

    # Integrate IMU yaw vs wheel odom yaw vs EKF filtered yaw
    imu_yaw = 0.0
    imu_series = []
    for i, r in enumerate(imu):
        if i > 0:
            dt = r['t'] - imu[i - 1]['t']
            if 0.0 < dt < 0.2:
                imu_yaw += r['wz'] * dt
        imu_series.append((r['t'], imu_yaw))

    # Build 2-second bucket summary across entire bag
    dur = bag['duration_s']
    bins = []
    for ts in np.arange(0.0, dur, 2.0):
        te = ts + 2.0
        d_s = _window_slice(dbg, ts, te)
        m_s = _window_slice(mt, ts, te)
        f_s = _window_slice(fol, ts, te)
        tl_s = _window_slice(tel, ts, te)
        c_s = _window_slice(cmd, ts, te)
        o_s = _window_slice(odom, ts, te)
        fl_s = _window_slice(filt, ts, te)
        p_s = _window_slice(pers, ts, te)
        l_s = _window_slice(legs, ts, te)

        st_cnt = Counter(r['state_name'] for r in d_s)
        dom_st = st_cnt.most_common(1)[0][0] if st_cnt else '-'
        mt_cnt = Counter(r['status_name'] for r in m_s)
        dom_mt = mt_cnt.most_common(1)[0][0] if mt_cnt else '-'
        fol_vx = float(np.mean([r['vx'] for r in f_s])) if f_s else 0.0
        fol_wz = float(np.mean([r['wz'] for r in f_s])) if f_s else 0.0
        tel_active = any(abs(r['vx']) > 1e-3 or abs(r['wz']) > 1e-3 for r in tl_s)
        cmd_vx = float(np.mean([r['vx'] for r in c_s])) if c_s else 0.0
        cmd_wz = float(np.mean([r['wz'] for r in c_s])) if c_s else 0.0
        odom_vx = float(np.mean([r['vx'] for r in o_s])) if o_s else 0.0
        odom_wz = float(np.mean([r['wz'] for r in o_s])) if o_s else 0.0
        odom_yaw_d = round(math.degrees(o_s[-1]['yaw']), 1) if o_s else None
        filt_yaw_d = round(math.degrees(fl_s[-1]['yaw']), 1) if fl_s else None
        imu_in = [y for t, y in imu_series if ts <= t <= te]
        imu_yaw_d = round(math.degrees(imu_in[-1]), 1) if imu_in else None
        probs = [r['prob'] for r in d_s if r['prob'] > 0]
        maha = [r['maha2'] for r in d_s if r['maha2'] < 90]
        bins.append({
            't': f'{ts:5.1f}-{te:5.1f}',
            'fusion_state': dom_st,
            'marker_state': dom_mt,
            'used_A_P_L': f"{sum(r['used_aruco'] for r in d_s)}/{sum(r['used_person'] for r in d_s)}/{sum(r['used_lidar'] for r in d_s)}",
            'prob_max': round(max(probs), 2) if probs else 0.0,
            'maha_min': round(min(maha), 2) if maha else None,
            'p_cands_max': max((r['n'] for r in p_s), default=0),
            'l_cands_max': max((r['n'] for r in l_s), default=0),
            'fol_v_w': f'{fol_vx:+.2f}/{fol_wz:+.2f}',
            'tel': 'Y' if tel_active else '.',
            'cmd_v_w': f'{cmd_vx:+.2f}/{cmd_wz:+.2f}',
            'odom_v_w': f'{odom_vx:+.2f}/{odom_wz:+.2f}',
            'yaw_odom_filt_imu': f'{odom_yaw_d}/{filt_yaw_d}/{imu_yaw_d}',
        })

    # Overall drivetrain slip/tracking check: compare commanded vx/wz vs odom vx/wz when cmd != 0
    cmd_o_pairs = []
    oi = 0
    for c in cmd:
        while oi + 1 < len(odom) and odom[oi + 1]['t'] <= c['t']:
            oi += 1
        if odom and abs(odom[oi]['t'] - c['t']) < 0.15:
            cmd_o_pairs.append((c['vx'], odom[oi]['vx'], c['wz'], odom[oi]['wz']))
    wz_active = [(cw, ow) for _, _, cw, ow in cmd_o_pairs if abs(cw) > 0.15]
    vx_active = [(cv, ov) for cv, ov, _, _ in cmd_o_pairs if abs(cv) > 0.05]
    return {
        'bins_2s': bins,
        'drivetrain_check': {
            'n_vx_active': len(vx_active),
            'mean_cmd_vx': round(float(np.mean([a for a, _ in vx_active])), 3) if vx_active else 0.0,
            'mean_odom_vx': round(float(np.mean([b for _, b in vx_active])), 3) if vx_active else 0.0,
            'n_wz_active': len(wz_active),
            'mean_abs_cmd_wz': round(float(np.mean([abs(a) for a, _ in wz_active])), 3) if wz_active else 0.0,
            'mean_abs_odom_wz': round(float(np.mean([abs(b) for _, b in wz_active])), 3) if wz_active else 0.0,
            'wz_sign_match_pct': round(100.0 * sum(1 for a, b in wz_active if a * b > 0) / max(1, len(wz_active)), 1),
        },
        'final_yaw_deg': {
            'wheel_odom': round(math.degrees(odom[-1]['yaw']), 1) if odom else None,
            'ekf_filtered': round(math.degrees(filt[-1]['yaw']), 1) if filt else None,
            'imu_integrated': round(math.degrees(imu_series[-1][1]), 1) if imu_series else None,
        },
    }


def main() -> None:
    report: dict[str, Any] = {'bags': {}, 's6_01_diagnosis': None, 's1s2_comparison': {}}

    print('=' * 115)
    print(f"{'ID':4s} {'Bag':20s} {'KST Start':19s} {'Dur':6s} {'ActiveWin':13s} {'Track%':7s} {'Hold%':6s} {'Srch%':6s} {'Lost%':6s} {'LOST#':5s} {'Dist':6s}")
    print('-' * 115)

    for name, scenario, method, exp_id in BAG_SPECS:
        bdir = DRIVE_DIR / name / 'bag'
        bag = _load_bag(bdir)
        t0, t1, tel_ivs = _active_follow_window(bag)
        act_dur = max(0.1, t1 - t0)

        mt_all = bag['data']['/marker_track']
        mt_w = _window_slice(mt_all, t0, t1)
        tt_w = _window_slice(bag['data']['/target_track'], t0, t1)
        dbg_w = _window_slice(bag['data']['/target_fusion/debug'], t0, t1)
        fol_w = _window_slice(bag['data']['/cmd_vel_follow'], t0, t1)
        tel_w = _window_slice(bag['data']['/cmd_vel_teleop'], t0, t1)
        pers_w = _window_slice(bag['data']['/person_candidates'], t0, t1)
        legs_w = _window_slice(bag['data']['/leg_candidates'], t0, t1)
        odom_w = _window_slice(bag['data']['/odometry/filtered'] or bag['data']['/odom'], t0, t1)
        aruco_w = _window_slice(bag['data']['/aruco_detections'], t0, t1)

        # Teleop intervals inside active window
        tel_in_act = [r for r in tel_w if abs(r['vx']) > 1e-3 or abs(r['wz']) > 1e-3]

        # Primary state breakdown
        is_fusion = method != 'baseline'
        if is_fusion and dbg_w:
            st_counts = Counter(r['state_name'] for r in dbg_w)
            n_st = len(dbg_w)
            p_tm = st_counts['TRACKING_MARKER'] / n_st
            p_tf = st_counts['TRACKING_FUSED'] / n_st
            p_trk = p_tm + p_tf
            p_hld = st_counts['HOLDING'] / n_st
            p_src = st_counts['SEARCHING'] / n_st
            p_lst = st_counts['LOST'] / n_st
            n_lost_entries = _count_transitions([r['state_name'] for r in dbg_w], 'LOST')
            n_search_entries = _count_transitions([r['state_name'] for r in dbg_w], 'SEARCHING')
            n_hold_entries = _count_transitions([r['state_name'] for r in dbg_w], 'HOLDING')
            # Sensor handoff counts inside active window
            n_u_aruco = sum(1 for r in dbg_w if r['used_aruco'])
            n_u_person = sum(1 for r in dbg_w if r['used_person'])
            n_u_lidar = sum(1 for r in dbg_w if r['used_lidar'])
            n_fused_only = sum(1 for r in dbg_w if r['state_name'] == 'TRACKING_FUSED')
            # Max continuous TRACKING_FUSED streak (seconds)
            max_fused_streak = 0.0
            cur_s = None
            for r in dbg_w:
                if r['state_name'] == 'TRACKING_FUSED':
                    if cur_s is None:
                        cur_s = r['t']
                    max_fused_streak = max(max_fused_streak, r['t'] - cur_s)
                else:
                    cur_s = None
            probs_fused = [r['prob'] for r in dbg_w if r['state_name'] == 'TRACKING_FUSED' and r['prob'] > 0]
            # Dropout episodes (HOLDING/SEARCHING/LOST)
            drop_eps = _dropout_episodes(dbg_w, 'state_name', {'HOLDING', 'SEARCHING', 'LOST'}, min_dur_s=0.3)
            lost_eps = _dropout_episodes(dbg_w, 'state_name', {'LOST'}, min_dur_s=0.1)
        else:
            st_counts = Counter(r['status_name'] for r in mt_w)
            n_st = max(1, len(mt_w))
            p_tm = st_counts['TRACKING'] / n_st
            p_tf = 0.0
            p_trk = p_tm
            p_hld = st_counts['HOLDING'] / n_st
            p_src = 0.0
            p_lst = st_counts['LOST'] / n_st
            n_lost_entries = _count_transitions([r['status_name'] for r in mt_w], 'LOST')
            n_search_entries = 0
            n_hold_entries = _count_transitions([r['status_name'] for r in mt_w], 'HOLDING')
            n_u_aruco = st_counts['TRACKING']
            n_u_person = 0
            n_u_lidar = 0
            n_fused_only = 0
            max_fused_streak = 0.0
            probs_fused = []
            drop_eps = _dropout_episodes(mt_w, 'status_name', {'HOLDING', 'LOST'}, min_dur_s=0.3)
            lost_eps = _dropout_episodes(mt_w, 'status_name', {'LOST'}, min_dur_s=0.1)

        # Synchronized /marker_track baseline comparison INSIDE the same bag!
        mt_cnt = Counter(r['status_name'] for r in mt_w)
        n_mt = max(1, len(mt_w))
        mt_track_pct = mt_cnt['TRACKING'] / n_mt
        mt_hold_pct = mt_cnt['HOLDING'] / n_mt
        mt_lost_pct = mt_cnt['LOST'] / n_mt
        mt_lost_entries = _count_transitions([r['status_name'] for r in mt_w], 'LOST')
        mt_lost_eps = _dropout_episodes(mt_w, 'status_name', {'LOST'}, min_dur_s=0.1)

        # When /marker_track was LOST inside a fusion bag, what was fusion doing?
        sync_when_mt_lost = {}
        if is_fusion and dbg_w and mt_w:
            mi = 0
            c_when_mt_lost = Counter()
            c_when_mt_non_trk = Counter()
            for d in dbg_w:
                while mi + 1 < len(mt_w) and mt_w[mi + 1]['t'] <= d['t']:
                    mi += 1
                if abs(mt_w[mi]['t'] - d['t']) < 0.25:
                    if mt_w[mi]['status_name'] == 'LOST':
                        c_when_mt_lost[d['state_name']] += 1
                    if mt_w[mi]['status_name'] != 'TRACKING':
                        c_when_mt_non_trk[d['state_name']] += 1
            n_ml = sum(c_when_mt_lost.values())
            n_mn = sum(c_when_mt_non_trk.values())
            sync_when_mt_lost = {
                'n_samples_mt_lost': n_ml,
                'fusion_states_when_mt_lost': {k: round(100.0 * v / max(1, n_ml), 1) for k, v in c_when_mt_lost.items()},
                'fusion_tracking_when_mt_lost_pct': round(100.0 * (c_when_mt_lost['TRACKING_MARKER'] + c_when_mt_lost['TRACKING_FUSED']) / max(1, n_ml), 1),
                'n_samples_mt_not_tracking': n_mn,
                'fusion_tracking_when_mt_not_tracking_pct': round(100.0 * (c_when_mt_non_trk['TRACKING_MARKER'] + c_when_mt_non_trk['TRACKING_FUSED']) / max(1, n_mn), 1),
            }

        # Person / leg detector runtime stats inside active window
        pers_ms = [r['ms'] for r in pers_w if r['ms'] > 0]
        pers_n_ge1 = sum(1 for r in pers_w if r['n'] >= 1)
        pers_n_ge2 = sum(1 for r in pers_w if r['n'] >= 2)
        pers_reid = sum(1 for r in pers_w if r['reid_ran'])
        leg_n_ge1 = sum(1 for r in legs_w if r['n'] >= 1)
        aruco_hit_pct = 100.0 * sum(1 for r in aruco_w if r['has0']) / max(1, len(aruco_w))

        # /cmd_vel_follow continuity & motion stats
        fol_moving_pct = 100.0 * sum(1 for r in fol_w if abs(r['vx']) > 0.01 or abs(r['wz']) > 0.02) / max(1, len(fol_w))
        fol_turn_only_pct = 100.0 * sum(1 for r in fol_w if abs(r['vx']) <= 0.01 and abs(r['wz']) > 0.02) / max(1, len(fol_w))
        fol_min_vx = min((r['vx'] for r in fol_w), default=0.0)
        fol_max_vx = max((r['vx'] for r in fol_w), default=0.0)
        travel = _travel_stats(odom_w)

        entry = {
            'exp_id': exp_id,
            'name': name,
            'scenario': scenario,
            'method': method,
            'start_kst': bag['start_kst'],
            'start_epoch_s': bag['start_epoch_s'],
            'duration_s': round(bag['duration_s'], 2),
            'active_window': {'start_t': round(t0, 2), 'end_t': round(t1, 2), 'dur_s': round(act_dur, 2)},
            'teleop_intervals_s': [(round(a, 1), round(b, 1), c) for a, b, c in tel_ivs],
            'teleop_msgs_in_active': len(tel_in_act),
            'state_pct': {
                'tracking_total': round(100.0 * p_trk, 1),
                'tracking_marker': round(100.0 * p_tm, 1),
                'tracking_fused': round(100.0 * p_tf, 1),
                'holding': round(100.0 * p_hld, 1),
                'searching': round(100.0 * p_src, 1),
                'lost': round(100.0 * p_lst, 1),
            },
            'counts': {
                'lost_entries': n_lost_entries,
                'lost_per_min': round(n_lost_entries / (act_dur / 60.0), 2),
                'search_entries': n_search_entries,
                'hold_entries': n_hold_entries,
                'used_aruco': n_u_aruco,
                'used_person': n_u_person,
                'used_lidar': n_u_lidar,
                'tracking_fused_samples': n_fused_only,
            },
            'max_continuous_fused_s': round(max_fused_streak, 2),
            'fused_identity_prob_median': round(float(np.median(probs_fused)), 3) if probs_fused else None,
            'fused_identity_prob_p10': round(float(np.percentile(probs_fused, 10)), 3) if probs_fused else None,
            'sync_marker_track': {
                'tracking_pct': round(100.0 * mt_track_pct, 1),
                'holding_pct': round(100.0 * mt_hold_pct, 1),
                'lost_pct': round(100.0 * mt_lost_pct, 1),
                'lost_entries': mt_lost_entries,
                'lost_per_min': round(mt_lost_entries / (act_dur / 60.0), 2),
                'n_lost_episodes': len(mt_lost_eps),
                'max_lost_ep_s': round(max((e['dur_s'] for e in mt_lost_eps), default=0.0), 2),
            },
            'sync_when_mt_lost': sync_when_mt_lost,
            'dropout_episodes': drop_eps,
            'lost_episodes': lost_eps,
            'sensors': {
                'aruco_id0_hit_pct': round(aruco_hit_pct, 1),
                'person_msgs': len(pers_w),
                'person_ge1_pct': round(100.0 * pers_n_ge1 / max(1, len(pers_w)), 1),
                'person_ge2_pct': round(100.0 * pers_n_ge2 / max(1, len(pers_w)), 1),
                'person_reid_ran': pers_reid,
                'person_infer_ms_median': round(float(np.median(pers_ms)), 1) if pers_ms else None,
                'leg_msgs': len(legs_w),
                'leg_ge1_pct': round(100.0 * leg_n_ge1 / max(1, len(legs_w)), 1),
            },
            'control': {
                'follow_msgs': len(fol_w),
                'moving_pct': round(fol_moving_pct, 1),
                'turn_only_pct': round(fol_turn_only_pct, 1),
                'min_vx': round(fol_min_vx, 4),
                'max_vx': round(fol_max_vx, 4),
                'travel': travel,
            },
        }
        report['bags'][name] = entry

        print(
            f"{exp_id:4s} {name:20s} {bag['start_kst']:19s} {bag['duration_s']:5.1f}s "
            f"{t0:5.1f}-{t1:5.1f}s  "
            f"{100*p_trk:5.1f}% {100*p_hld:5.1f}% {100*p_src:5.1f}% {100*p_lst:5.1f}% "
            f"{n_lost_entries:4d}  {travel['dist_m']:5.2f}m"
        )

        # Save detailed S7 / S5 / S4 / S6_02 / S1S2 timeseries for plotting
        if name in ('fusion_S7_01', 'baseline_S7_01', 'fusion_S5_01', 'fusion_S4_01', 'fusion_S6_02'):
            ts_path = OUT_DIR / f'ts_{name}.json'
            ts_payload = {
                'name': name, 'active_window': entry['active_window'],
                'marker_track': mt_w,
                'target_track': tt_w,
                'debug': dbg_w,
                'cmd_vel_follow': fol_w,
                'person_candidates': [{'t': r['t'], 'n': r['n'], 'ms': r['ms'], 'reid_ran': r['reid_ran']} for r in pers_w],
                'leg_candidates': [{'t': r['t'], 'n': r['n'], 'n_pairs': r['n_pairs']} for r in legs_w],
                'odom': odom_w[::2],
            }
            ts_path.write_text(json.dumps(ts_payload))

        if scenario == 'S1S2':
            report['s1s2_comparison'][name] = _analyze_s1s2_distance(bag, method, t0, t1)

        if name == 'fusion_S6_01':
            report['s6_01_diagnosis'] = _diagnose_s6_01(bag)

    print('=' * 115)

    # Print synchronized comparison inside every fusion bag
    print('\n=== [동기 비교] Fusion 백 내부 동일 주행 시점: /marker_track(기준선) vs /target_track(퓨전) ===')
    for name, sc, method, exp_id in BAG_SPECS:
        if method == 'baseline':
            continue
        e = report['bags'][name]
        mt = e['sync_marker_track']
        st = e['state_pct']
        sw = e['sync_when_mt_lost']
        print(
            f"  {exp_id:4s} {name:18s} | MT Track={mt['tracking_pct']:5.1f}% LOST={mt['lost_pct']:5.1f}% (진입 {mt['lost_entries']:2d}회, 최장 {mt['max_lost_ep_s']:4.1f}s) "
            f"-> Fusion Track={st['tracking_total']:5.1f}% (M={st['tracking_marker']:4.1f}% F={st['tracking_fused']:4.1f}%) "
            f"SRCH={st['searching']:4.1f}% LOST={st['lost']:4.1f}% (진입 {e['counts']['lost_entries']:2d}회) | "
            f"MT=LOST일때 퓨전 유지율={sw.get('fusion_tracking_when_mt_lost_pct', 0):5.1f}% (n={sw.get('n_samples_mt_lost',0)}) "
            f"최장연속FUSED={e['max_continuous_fused_s']:.2f}s"
        )

    # Print S1S2 E1 vs E4b comparison
    print('\n=== [E1 vs E4b] S1/S2 실물 추종 거리 오차(목표 1.10 m) ===')
    for k, v in report['s1s2_comparison'].items():
        if not v:
            continue
        print(
            f"  {k:20s}: all_n={v['n_aruco_tracking_samples']:4d} allRMS={v['all_err_rms_m']:.3f}m mean={v['all_err_mean_m']:+.3f}m | "
            f"moving(v>=0.05) n={v['moving_n']:3d} RMS={v['moving_err_rms_m']}m mean={v['moving_err_mean_m']}m cmd_v={v['moving_mean_cmd_vx']}m/s | "
            f"fast(v>=0.10) n={v['fast_n']:3d} RMS={v['fast_err_rms_m']}m mean={v['fast_err_mean_m']}m | "
            f"reverse_cmds={v['n_reverse_cmds']} (min_vx={v['min_cmd_vx']})"
        )

    # Print fusion_S6_01 diagnosis
    diag = report['s6_01_diagnosis']
    if diag:
        print('\n=== [진단] fusion_S6_01 1차 실패 분석 ===')
        print('  Drivetrain:', diag['drivetrain_check'])
        print('  Final yaw (deg):', diag['final_yaw_deg'])
        print(f"  {'t(s)':11s} {'Fusion':15s} {'MT':8s} {'A/P/L':9s} {'pMax':4s} {'mMin':5s} {'P':2s} {'L':2s} {'Fol v/w':11s} {'T':1s} {'Cmd v/w':11s} {'Odm v/w':11s} {'Yaw(O/F/I)'}")
        for b in diag['bins_2s']:
            mm = f"{b['maha_min']:5.1f}" if b['maha_min'] is not None else '  -  '
            print(
                f"  {b['t']:11s} {b['fusion_state']:15s} {b['marker_state']:8s} {b['used_A_P_L']:9s} "
                f"{b['prob_max']:4.2f} {mm:5s} {b['p_cands_max']:2d} {b['l_cands_max']:2d} "
                f"{b['fol_v_w']:11s} {b['tel']:1s} {b['cmd_v_w']:11s} {b['odom_v_w']:11s} {b['yaw_odom_filt_imu']}"
            )

    # Strip heavy series from main summary json
    summary_only = json.loads(json.dumps(report))
    for k in summary_only['s1s2_comparison']:
        summary_only['s1s2_comparison'][k].pop('series', None)
    (OUT_DIR / 'real_drive_11bags_summary.json').write_text(json.dumps(summary_only, indent=2, ensure_ascii=False))
    (OUT_DIR / 'real_drive_s1s2_series.json').write_text(json.dumps(report['s1s2_comparison']))
    print(f"\nSaved: {OUT_DIR / 'real_drive_11bags_summary.json'}")


if __name__ == '__main__':
    main()
