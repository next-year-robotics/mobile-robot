#!/usr/bin/env python3
"""P0(시야 기하) + E1(정적 PnP 오차) + E2(정적 라이다 다리 검출) 동시 1-shot 실측기."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import threading
import time

import cv2
import numpy as np

from p0_live_measure import detect_markers_pnp, open_c920
from mr_person.leg_detector import LegDetector, LegDetectorConfig, scan_to_base_points


def capture_lidar_scans(n_scans: int = 12, timeout_s: float = 3.0) -> list[dict]:
    """ROS 2 /scan에서 n_scans개 스캔을 수집해 LegDetector 결과를 반환한다."""
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
    except Exception:
        return []

    det = LegDetector(LegDetectorConfig())
    collected: list[dict] = []

    rclpy.init()
    node = Node('p0_lidar_probe')

    def _cb(msg: LaserScan):
        if len(collected) >= n_scans:
            return
        xy, r_raw, valid = scan_to_base_points(msg.ranges, msg.angle_min, msg.angle_increment)
        cands = det.detect_from_points(xy, r_raw, valid)
        # 전방(|bearing| <= 60 deg) 후보 우선 기록
        front = [c for c in cands if abs(c.bearing_rad) <= math.radians(60.0)]
        collected.append({
            'all_count': len(cands),
            'front_count': len(front),
            'front': [
                {
                    'x': round(c.x, 4), 'y': round(c.y, 4),
                    'range_m': round(c.range_m, 4), 'bearing_deg': round(math.degrees(c.bearing_rad), 2),
                    'width_m': round(c.cluster_width_m, 4), 'spacing_m': round(c.leg_spacing_m, 4),
                    'pts': c.point_count, 'is_pair': c.is_pair, 'conf': round(c.confidence, 3),
                }
                for c in front[:4]
            ],
        })

    node.create_subscription(LaserScan, '/scan', _cb, qos_profile_sensor_data)
    t0 = time.monotonic()
    while len(collected) < n_scans and (time.monotonic() - t0) < timeout_s:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return collected


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--snap-dir', type=Path, required=True)
    ap.add_argument('--label', type=str, required=True)
    ap.add_argument('--true-dist-m', type=float, required=True)
    ap.add_argument('--true-height-m', type=float, default=None, help='단일 마커 높이(m). 멀티 마커면 생략 가능')
    ap.add_argument('--height-map', type=str, default='', help='ID별 높이 예: 0:0.6,1:0.9,2:1.2')
    ap.add_argument('--marker-size', type=float, default=0.15)
    ap.add_argument('--cam-z', type=float, default=0.435)
    ap.add_argument('--frames', type=int, default=30)
    ap.add_argument('--device', type=str, default='/dev/video0')
    args = ap.parse_args()

    hmap: dict[int, float] = {}
    if args.height_map:
        for tok in args.height_map.split(','):
            k, v = tok.split(':')
            hmap[int(k.strip())] = float(v.strip())

    # 라이다 스캔은 백그라운드 스레드에서 카메라와 동시 수집
    lidar_res: list[dict] = []

    def _lidar_worker():
        lidar_res.extend(capture_lidar_scans(n_scans=12, timeout_s=2.5))

    lt = threading.Thread(target=_lidar_worker, daemon=True)
    lt.start()

    cap = open_c920(args.device)
    per_id_hits: dict[int, list[dict]] = {}
    last_frame = None
    try:
        for _ in range(args.frames):
            ok, frame = cap.read()
            if not ok:
                continue
            last_frame = frame
            dets = detect_markers_pnp(frame, args.marker_size, args.cam_z)
            for d in dets:
                per_id_hits.setdefault(d['id'], []).append(d)
    finally:
        cap.release()
    lt.join(timeout=3.0)

    args.snap_dir.mkdir(parents=True, exist_ok=True)
    snap_path = args.snap_dir / f'{args.label}.jpg'
    if last_frame is not None:
        cv2.imwrite(str(snap_path), last_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 90])

    # ID별 집계
    markers_summary = {}
    for mid, hits in sorted(per_id_hits.items()):
        true_h = hmap.get(mid, args.true_height_m)
        z_scaled = [h['scaled_z_m'] for h in hits]
        bf_x = [h['scaled_bf_x_m'] for h in hits]
        v_ctr = float(np.mean([h['center_v'] for h in hits]))
        entry = {
            'id': mid,
            'detections': len(hits),
            'det_rate': round(len(hits) / args.frames, 3),
            'side_px_mean': round(float(np.mean([h['side_px'] for h in hits])), 1),
            'center_v_mean': round(v_ctr, 1),
            'top_v_mean': round(float(np.mean([h['top_v'] for h in hits])), 1),
            'scaled_z_mean_m': round(float(np.mean(z_scaled)), 4),
            'scaled_z_std_m': round(float(np.std(z_scaled)), 4),
            'scaled_bf_x_mean_m': round(float(np.mean(bf_x)), 4),
            'err_cam_z_cm': round((float(np.mean(z_scaled)) - args.true_dist_m) * 100.0, 2),
            'true_height_m': true_h,
        }
        if true_h is not None:
            ang_img = math.atan2(402.5289587417247 - v_ctr, 953.9151858754207)
            ang_true = math.atan2(true_h - args.cam_z, args.true_dist_m)
            entry['est_pitch_deg'] = round(math.degrees(ang_true - ang_img), 2)
        markers_summary[str(mid)] = entry

    # 라이다 전방 매칭 집계 (base_footprint x = true_dist_m + 0.250 기준)
    expected_bf_x = args.true_dist_m + 0.250
    lidar_matched_x = []
    lidar_hits = 0
    for sc in lidar_res:
        best = None
        for c in sc['front']:
            err = math.hypot(c['x'] - expected_bf_x, c['y'])
            if err <= 0.45 and (best is None or err < best[0]):
                best = (err, c)
        if best is not None:
            lidar_hits += 1
            lidar_matched_x.append(best[1]['x'])

    lidar_summary = {
        'n_scans': len(lidar_res),
        'matched_scans': lidar_hits,
        'recall': round(lidar_hits / max(1, len(lidar_res)), 3) if lidar_res else None,
        'bf_x_mean_m': round(float(np.mean(lidar_matched_x)), 4) if lidar_matched_x else None,
        'bf_x_err_cm': round((float(np.mean(lidar_matched_x)) - expected_bf_x) * 100.0, 2) if lidar_matched_x else None,
        'sample_front': lidar_res[-1]['front'] if lidar_res else [],
    }

    rec = {
        'timestamp': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        'label': args.label,
        'true_dist_from_cam_m': args.true_dist_m,
        'expected_bf_x_m': expected_bf_x,
        'marker_size_m': args.marker_size,
        'cam_z_m': args.cam_z,
        'true_height_m': args.true_height_m,
        'height_map': hmap,
        'frames': args.frames,
        'markers': markers_summary,
        'lidar': lidar_summary,
        'snapshot': str(snap_path),
    }

    if args.out.exists():
        doc = json.loads(args.out.read_text())
    else:
        doc = {'cam_z_m': args.cam_z, 'records': []}
    doc['records'].append(rec)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(doc, indent=2, ensure_ascii=False))
    print(json.dumps(rec, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
