#!/usr/bin/env python3
"""실물 센서 동기 수집기 (RPi5에서 실행: C920 + ArUco ID 0~3 + 선택적 ROS2 /scan).

P0 이후 E2(라이다 다리 자동 라벨), E3(마커 가림 프로토콜 실물 ROC, 옷 바꿔 입기 세션),
E6(매트 위 연출 넘어짐·앉기·숙이기) 데이터를 버튼 한 번으로 깔끔하게 녹화한다.

저장 포맷 (<out_dir>/<session_id>/):
  meta.json           세션 메타데이터(날짜, 옷, 역할 user/distractor, 시나리오, 마커 크기)
  frames/000001.jpg   C920 1280x720 컬러 프레임 (초점 고정)
  records.jsonl       프레임별 타임스탬프, 검출된 ArUco ID 0~3 꼭짓점+PnP, 최신 라이다 스캔(있을 때)
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import threading
import time
from typing import Optional

import cv2
import numpy as np

from p0_live_measure import detect_markers_pnp, open_c920


class OptionalLidarListener:
    """ROS 2 `/scan`이 살아있으면 백그라운드 스레드에서 최신 스캔을 받아 동기화한다."""

    def __init__(self, enabled: bool = True) -> None:
        self.enabled = enabled
        self.latest_scan: Optional[dict] = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> bool:
        if not self.enabled:
            return False
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import LaserScan
        except Exception:
            return False

        def _spin():
            rclpy.init()
            node = Node('session_scan_tap')

            def _cb(msg: LaserScan):
                with self._lock:
                    self.latest_scan = {
                        'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                        'frame_id': msg.header.frame_id,
                        'angle_min': float(msg.angle_min),
                        'angle_increment': float(msg.angle_increment),
                        'ranges': [round(float(r), 4) if np.isfinite(r) else -1.0 for r in msg.ranges],
                    }

            node.create_subscription(LaserScan, '/scan', _cb, qos_profile_sensor_data)
            while not self._stop.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

        self._thread = threading.Thread(target=_spin, daemon=True)
        self._thread.start()
        time.sleep(0.5)
        return True

    def get(self) -> Optional[dict]:
        with self._lock:
            return self.latest_scan

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--out-root', type=Path, required=True)
    ap.add_argument('--session-id', type=str, required=True)
    ap.add_argument('--role', choices=['user', 'distractor', 'empty_room', 'fall_pos', 'fall_neg'], default='user')
    ap.add_argument('--outfit', type=str, default='outfit_A')
    ap.add_argument('--scenario', type=str, default='E3_walk')
    ap.add_argument('--duration', type=float, default=60.0)
    ap.add_argument('--fps', type=float, default=10.0)
    ap.add_argument('--marker-size', type=float, default=0.15)
    ap.add_argument('--cam-z', type=float, default=0.435)
    ap.add_argument('--device', type=str, default='/dev/video0')
    ap.add_argument('--countdown', type=int, default=3)
    ap.add_argument('--no-lidar', action='store_true')
    args = ap.parse_args()

    sdir = args.out_root / args.session_id
    fdir = sdir / 'frames'
    fdir.mkdir(parents=True, exist_ok=True)

    lidar = OptionalLidarListener(enabled=not args.no_lidar)
    lidar_ok = lidar.start()

    cap = open_c920(args.device)
    d_aruco = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    p_aruco = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()

    meta = {
        'session_id': args.session_id,
        'timestamp': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        'role': args.role,
        'outfit': args.outfit,
        'scenario': args.scenario,
        'duration_s': args.duration,
        'target_fps': args.fps,
        'marker_size_m': args.marker_size,
        'cam_z_m': args.cam_z,
        'lidar_enabled': lidar_ok,
    }
    (sdir / 'meta.json').write_text(json.dumps(meta, indent=2, ensure_ascii=False))

    for sec in range(args.countdown, 0, -1):
        print(f'[수집 준비] {args.session_id} ({args.role}/{args.outfit}) {sec}초 후 시작...', flush=True)
        time.sleep(1.0)
    print(f'[녹화 시작] {args.duration:.0f}초 동안 진행합니다!', flush=True)

    period = 1.0 / max(1.0, args.fps)
    t_start = time.monotonic()
    idx = 0
    n_aruco_hits = 0
    n_lidar_hits = 0

    try:
        with (sdir / 'records.jsonl').open('w', encoding='utf-8') as f:
            while True:
                now = time.monotonic()
                elapsed = now - t_start
                if elapsed >= args.duration:
                    break
                ok, frame = cap.read()
                if not ok:
                    continue

                # ArUco 꼭짓점(마스킹용) + PnP 동시 기록
                if hasattr(cv2.aruco, 'ArucoDetector'):
                    corners, ids, _ = cv2.aruco.ArucoDetector(d_aruco, p_aruco).detectMarkers(frame)
                else:
                    corners, ids, _ = cv2.aruco.detectMarkers(frame, d_aruco, parameters=p_aruco)
                quads = []
                if ids is not None:
                    for c, mid in zip(corners, ids.flatten()):
                        quads.append({'id': int(mid), 'corners': c[0].round(2).tolist()})
                pnp = detect_markers_pnp(frame, args.marker_size, args.cam_z)
                if pnp:
                    n_aruco_hits += 1

                scan = lidar.get()
                if scan is not None:
                    n_lidar_hits += 1

                fname = f'frames/{idx:06d}.jpg'
                cv2.imwrite(str(sdir / fname), frame, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
                rec = {
                    'idx': idx,
                    't': round(elapsed, 4),
                    'wall_t': round(time.time(), 4),
                    'image': fname,
                    'aruco_quads': quads,
                    'aruco_pnp': pnp,
                    'scan': scan,
                }
                f.write(json.dumps(rec) + '\n')
                idx += 1

                if idx % int(max(1, args.fps * 5)) == 0:
                    print(f'  t={elapsed:5.1f}s | frames={idx} | aruco_hits={n_aruco_hits} | lidar_ok={scan is not None}', flush=True)

                sleep_t = period - (time.monotonic() - now)
                if sleep_t > 0:
                    time.sleep(sleep_t)
    finally:
        cap.release()
        lidar.stop()

    meta['frames_recorded'] = idx
    meta['aruco_hit_frames'] = n_aruco_hits
    meta['lidar_hit_frames'] = n_lidar_hits
    (sdir / 'meta.json').write_text(json.dumps(meta, indent=2, ensure_ascii=False))
    print(f'[녹화 완료] {sdir} — 총 {idx}프레임 (아루코 {n_aruco_hits}, 라이다 {n_lidar_hits})', flush=True)


if __name__ == '__main__':
    main()
