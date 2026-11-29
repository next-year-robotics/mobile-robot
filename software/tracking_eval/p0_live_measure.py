#!/usr/bin/env python3
"""P0 시야 기하 실측 자동 기록기 (RPi5 C920 직접 캡처, 정확히 1280x720 + AF 해제 + focus=0).

사용법 (RPi5에서):
  ~/tracking-venv/bin/python p0_live_measure.py --out ~/p0_results.json --marker-size 0.15

또는 비대화형 단일 스냅샷 점검:
  ~/tracking-venv/bin/python p0_live_measure.py --probe-only --out ~/p0_probe.json
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np

# c920_calibration.yaml 정확 일치값
K_MATRIX = np.array([
    [955.4046808917496, 0.0, 680.6881205097441],
    [0.0, 953.9151858754207, 402.5289587417247],
    [0.0, 0.0, 1.0],
], dtype=np.float64)
DIST_COEFFS = np.array([
    0.021758365731293736, -0.07377388572024729,
    -0.001476912295302247, 0.0014777700349652531, 0.0,
], dtype=np.float64)
PNP_SCALE = 0.960729786


def configure_c920(device: str = '/dev/video0') -> None:
    """launch_common.py와 동일하게 AF를 끄고 focus_absolute=0을 적용한다."""
    for ctrl in ('focus_automatic_continuous=0', 'focus_absolute=0'):
        subprocess.run(['v4l2-ctl', '-d', device, '--set-ctrl', ctrl], check=False, capture_output=True)


def open_c920(device: str = '/dev/video0') -> cv2.VideoCapture:
    configure_c920(device)
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv2.CAP_PROP_FPS, 30)
    for _ in range(10):
        cap.read()
    return cap


def detect_markers_pnp(frame_bgr: np.ndarray, marker_size_m: float, cam_z_m: float = 0.435) -> list[dict]:
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    params = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()
    if hasattr(cv2.aruco, 'ArucoDetector'):
        corners, ids, _ = cv2.aruco.ArucoDetector(d, params).detectMarkers(frame_bgr)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(frame_bgr, d, parameters=params)

    out: list[dict] = []
    if ids is None:
        return out

    half = marker_size_m / 2.0
    obj_pts = np.array([
        [-half,  half, 0.0],
        [ half,  half, 0.0],
        [ half, -half, 0.0],
        [-half, -half, 0.0],
    ], dtype=np.float64)

    for c, mid in zip(corners, ids.flatten()):
        pts = c[0].astype(np.float64)
        side_px = float(np.mean([
            np.linalg.norm(pts[0] - pts[1]),
            np.linalg.norm(pts[1] - pts[2]),
            np.linalg.norm(pts[2] - pts[3]),
            np.linalg.norm(pts[3] - pts[0]),
        ]))
        ok, rvec, tvec = cv2.solvePnP(obj_pts, pts, K_MATRIX, DIST_COEFFS, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        tx, ty, tz = float(tvec[0, 0]), float(tvec[1, 0]), float(tvec[2, 0])
        tx_s, ty_s, tz_s = tx * PNP_SCALE, ty * PNP_SCALE, tz * PNP_SCALE
        # 광학 프레임: +z 전방, +x 우측, +y 아래 -> base 기준 높이 z = cam_z - ty_s
        out.append({
            'id': int(mid),
            'center_u': float(pts[:, 0].mean()),
            'center_v': float(pts[:, 1].mean()),
            'top_v': float(pts[:, 1].min()),
            'bottom_v': float(pts[:, 1].max()),
            'side_px': side_px,
            'raw_z_m': tz,
            'scaled_z_m': tz_s,
            'scaled_bf_x_m': 0.250 + tz_s,
            'scaled_bf_y_m': -tx_s,
            'est_height_m': cam_z_m - ty_s,
        })
    return out


def sample_point(
    cap: cv2.VideoCapture,
    marker_size_m: float,
    cam_z_m: float,
    n_frames: int = 30,
    target_id: int | None = None,
    save_img: Path | None = None,
) -> dict:
    hits = []
    last_frame = None
    for i in range(n_frames):
        ok, frame = cap.read()
        if not ok:
            continue
        last_frame = frame
        dets = detect_markers_pnp(frame, marker_size_m, cam_z_m)
        if target_id is not None:
            dets = [d for d in dets if d['id'] == target_id]
        if dets:
            hits.append(dets[0])

    if save_img is not None and last_frame is not None:
        save_img.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(save_img), last_frame)

    if not hits:
        return {'n_frames': n_frames, 'detections': 0, 'det_rate': 0.0}

    return {
        'n_frames': n_frames,
        'detections': len(hits),
        'det_rate': len(hits) / n_frames,
        'marker_id': hits[0]['id'],
        'side_px_mean': float(np.mean([h['side_px'] for h in hits])),
        'center_v_mean': float(np.mean([h['center_v'] for h in hits])),
        'top_v_mean': float(np.mean([h['top_v'] for h in hits])),
        'raw_z_mean_m': float(np.mean([h['raw_z_m'] for h in hits])),
        'scaled_z_mean_m': float(np.mean([h['scaled_z_m'] for h in hits])),
        'scaled_z_std_m': float(np.std([h['scaled_z_m'] for h in hits])),
        'est_height_mean_m': float(np.mean([h['est_height_m'] for h in hits])),
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--device', default='/dev/video0')
    ap.add_argument('--marker-size', type=float, default=0.15)
    ap.add_argument('--cam-z', type=float, default=0.435)
    ap.add_argument('--target-id', type=int, default=None)
    ap.add_argument('--frames', type=int, default=30)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--snap-dir', type=Path, default=None)
    ap.add_argument('--probe-only', action='store_true')
    ap.add_argument('--label', type=str, default='probe')
    ap.add_argument('--true-dist-m', type=float, default=None)
    ap.add_argument('--true-height-m', type=float, default=None)
    args = ap.parse_args()

    cap = open_c920(args.device)
    try:
        if args.probe_only:
            snap = (args.snap_dir / f'{args.label}.jpg') if args.snap_dir else None
            res = sample_point(cap, args.marker_size, args.cam_z, args.frames, args.target_id, snap)
            record = {
                'timestamp': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
                'label': args.label,
                'marker_size_m': args.marker_size,
                'cam_z_m': args.cam_z,
                'true_dist_m': args.true_dist_m,
                'true_height_m': args.true_height_m,
                **res,
            }
            # 기존 JSON이 있으면 records 배열에 누적
            if args.out.exists():
                doc = json.loads(args.out.read_text())
            else:
                doc = {'cam_z_m': args.cam_z, 'records': []}
            doc['records'].append(record)
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps(doc, indent=2, ensure_ascii=False))
            print(json.dumps(record, indent=2, ensure_ascii=False))
            return

        # 대화형 P0 그리드 수집 모드
        records = []
        print('=== P0 대화형 실측 모드 ===')
        print('입력 형식: <거리m> <마커높이m> [마커크기m]   예: 1.1 0.60  (종료: q)')
        while True:
            line = input('P0> ').strip()
            if not line or line.lower() in ('q', 'quit', 'exit'):
                break
            parts = line.split()
            dist = float(parts[0])
            h_m = float(parts[1])
            msz = float(parts[2]) if len(parts) >= 3 else args.marker_size
            snap = (args.snap_dir / f'd{dist:.2f}_h{h_m:.2f}_s{int(msz*100)}cm.jpg') if args.snap_dir else None
            res = sample_point(cap, msz, args.cam_z, args.frames, args.target_id, snap)
            rec = {'true_dist_m': dist, 'true_height_m': h_m, 'marker_size_m': msz, **res}
            records.append(rec)
            print(f"  -> det_rate={res['det_rate']*100:.0f}%", end='')
            if res['detections'] > 0:
                err_cm = (res['scaled_z_mean_m'] - dist) * 100.0
                # 역산 pitch 추정 (tan(pitch) ≈ (true_h - cam_z)/d - (cy - v)/fy)
                ang_img = math.atan2(402.529 - res['center_v_mean'], 953.915)
                ang_true = math.atan2(h_m - args.cam_z, dist)
                est_pitch_deg = math.degrees(ang_true - ang_img)
                rec['est_pitch_deg'] = est_pitch_deg
                print(f" | z_pnp={res['scaled_z_mean_m']:.3f}m (err {err_cm:+.1f}cm) | side={res['side_px_mean']:.1f}px | est_pitch={est_pitch_deg:+.2f}deg")
            else:
                print(' (미검출)')
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({'cam_z_m': args.cam_z, 'records': records}, indent=2, ensure_ascii=False))
        print(f'저장 완료: {args.out}')
    finally:
        cap.release()


if __name__ == '__main__':
    main()
