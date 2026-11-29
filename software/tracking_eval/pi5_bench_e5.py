#!/usr/bin/env python3
"""E5 Pi 5 온보드 추론·지연·CPU·온도·스로틀·실측 전력(PMIC W) 벤치마크.

실행 위치: Raspberry Pi 5 (`~/tracking-venv/bin/python pi5_bench_e5.py --models-dir ~/tracking_models`)
결과: JSON 리포트 + 마크다운 비교표 (설계서 E5 산출물).
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import re
import subprocess
import threading
import time
from typing import Optional

import cv2
import numpy as np
import psutil


def read_pi_pmic_watts() -> float:
    """`vcgencmd pmic_read_adc`의 모든 레일 V×A를 합산해 Pi 5 보드 소비 전력 [W]을 근사한다."""
    try:
        out = subprocess.check_output(['vcgencmd', 'pmic_read_adc'], text=True, timeout=2.0)
    except Exception:
        return float('nan')
    currents: dict[str, float] = {}
    volts: dict[str, float] = {}
    for line in out.splitlines():
        m = re.search(r'(\S+)_(A|V)\s+(?:current|volt)\(\d+\)=([0-9.]+)', line)
        if not m:
            continue
        rail, kind, val = m.group(1), m.group(2), float(m.group(3))
        if kind == 'A':
            currents[rail] = val
        else:
            volts[rail] = val
    total_w = 0.0
    for rail, amp in currents.items():
        if rail in volts:
            total_w += amp * volts[rail]
    # PMIC 효율(~88%) 및 미측정 5V 주변부 베이스라인 보정은 별도 기록; 여기서는 순수 PMIC 측정 레일 합계(W) 보고
    return float(total_w)


def read_pi_temp_c() -> float:
    try:
        out = subprocess.check_output(['vcgencmd', 'measure_temp'], text=True, timeout=2.0)
        m = re.search(r'temp=([0-9.]+)', out)
        return float(m.group(1)) if m else float('nan')
    except Exception:
        return float('nan')


def read_pi_throttled() -> str:
    try:
        out = subprocess.check_output(['vcgencmd', 'get_throttled'], text=True, timeout=2.0).strip()
        return out.split('=')[-1]
    except Exception:
        return 'unknown'


class TelemetrySampler:
    """벤치마크 실행 중 백그라운드에서 CPU%, 온도, PMIC 전력을 주기적으로 샘플링한다."""

    def __init__(self, interval_s: float = 0.25) -> None:
        self.interval_s = interval_s
        self._stop = threading.Event()
        self.cpu_samples: list[float] = []
        self.watt_samples: list[float] = []
        self.temp_samples: list[float] = []
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        psutil.cpu_percent(interval=None)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            self.cpu_samples.append(psutil.cpu_percent(interval=None))
            w = read_pi_pmic_watts()
            if np.isfinite(w):
                self.watt_samples.append(w)
            t = read_pi_temp_c()
            if np.isfinite(t):
                self.temp_samples.append(t)
            self._stop.wait(self.interval_s)

    def stop(self) -> dict:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        return {
            'cpu_mean_pct': float(np.mean(self.cpu_samples)) if self.cpu_samples else float('nan'),
            'cpu_max_pct': float(np.max(self.cpu_samples)) if self.cpu_samples else float('nan'),
            'pmic_w_mean': float(np.mean(self.watt_samples)) if self.watt_samples else float('nan'),
            'pmic_w_max': float(np.max(self.watt_samples)) if self.watt_samples else float('nan'),
            'temp_max_c': float(np.max(self.temp_samples)) if self.temp_samples else float('nan'),
            'throttled': read_pi_throttled(),
        }


def make_test_frame(camera_device: Optional[str] = None) -> tuple[np.ndarray, str]:
    """가능하면 실제 C920 1280×720 프레임 1장을 캡처하고, 실패 시 합성 테스트 영상을 쓴다."""
    if camera_device:
        cap = cv2.VideoCapture(camera_device, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        for _ in range(5):
            ok, frame = cap.read()
        cap.release()
        if ok and frame is not None and frame.shape[0] == 720:
            return frame, f'live_c920_{frame.shape[1]}x{frame.shape[0]}'
    rng = np.random.default_rng(0)
    return rng.integers(0, 255, size=(720, 1280, 3), dtype=np.uint8), 'synthetic_1280x720'


def bench_idle(duration_s: float = 4.0) -> dict:
    sampler = TelemetrySampler(0.25)
    sampler.start()
    time.sleep(duration_s)
    res = sampler.stop()
    res['name'] = 'idle_baseline'
    return res


def bench_aruco_only(frame: np.ndarray, runs: int = 80) -> dict:
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    params = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()
    # warmup
    for _ in range(5):
        cv2.aruco.detectMarkers(frame, d, parameters=params)
    sampler = TelemetrySampler(0.2)
    sampler.start()
    lat_ms: list[float] = []
    for _ in range(runs):
        t0 = time.perf_counter()
        cv2.aruco.detectMarkers(frame, d, parameters=params)
        lat_ms.append((time.perf_counter() - t0) * 1000.0)
    tel = sampler.stop()
    return {
        'name': 'aruco_4x4_1280x720',
        'kind': 'aruco',
        'runtime': 'opencv',
        'imgsz': 720,
        'runs': runs,
        'latency_mean_ms': float(np.mean(lat_ms)),
        'latency_p50_ms': float(np.percentile(lat_ms, 50)),
        'latency_p95_ms': float(np.percentile(lat_ms, 95)),
        'fps': 1000.0 / float(np.mean(lat_ms)),
        **tel,
    }


def bench_yolo_model(
    model_path: Path,
    frame: np.ndarray,
    imgsz: int,
    is_pose: bool,
    runs: int = 40,
    warmup: int = 5,
    threads: int = 4,
) -> dict:
    import sys
    # mr_person 모듈 직접 import (RPi5에서 독립 실행 가능하도록)
    from mr_person.yolo_detector import YoloPersonDetector

    det = YoloPersonDetector(model_path, imgsz=imgsz, is_pose=is_pose, num_threads=threads)
    for _ in range(warmup):
        det.detect(frame)

    sampler = TelemetrySampler(0.2)
    sampler.start()
    lat_ms: list[float] = []
    for _ in range(runs):
        t0 = time.perf_counter()
        det.detect(frame)
        lat_ms.append((time.perf_counter() - t0) * 1000.0)
    tel = sampler.stop()
    return {
        'name': model_path.name,
        'kind': 'pose' if is_pose else 'detect',
        'runtime': det.backend,
        'imgsz': imgsz,
        'threads': threads,
        'runs': runs,
        'latency_mean_ms': float(np.mean(lat_ms)),
        'latency_p50_ms': float(np.percentile(lat_ms, 50)),
        'latency_p95_ms': float(np.percentile(lat_ms, 95)),
        'fps': 1000.0 / float(np.mean(lat_ms)),
        **tel,
    }


def bench_reid_model(model_path: Path, crop: np.ndarray, runs: int = 60, warmup: int = 8, threads: int = 2) -> dict:
    from mr_person.reid_gallery import OnnxReIDEmbedder

    emb = OnnxReIDEmbedder(model_path, num_threads=threads)
    for _ in range(warmup):
        emb.embed(crop)

    sampler = TelemetrySampler(0.2)
    sampler.start()
    lat_ms: list[float] = []
    for _ in range(runs):
        t0 = time.perf_counter()
        emb.embed(crop)
        lat_ms.append((time.perf_counter() - t0) * 1000.0)
    tel = sampler.stop()
    return {
        'name': model_path.name,
        'kind': 'reid',
        'runtime': 'onnx',
        'imgsz': 256,
        'threads': threads,
        'runs': runs,
        'latency_mean_ms': float(np.mean(lat_ms)),
        'latency_p50_ms': float(np.percentile(lat_ms, 50)),
        'latency_p95_ms': float(np.percentile(lat_ms, 95)),
        'fps': 1000.0 / float(np.mean(lat_ms)),
        **tel,
    }


def estimate_schedule_tradeoffs(
    idle_w: float,
    aruco_res: dict,
    det_results: list[dict],
    reid_res: Optional[dict],
    battery_wh: float = 100.0,
    drive_avg_w: float = 15.0,
) -> list[dict]:
    """실측 지연·전력으로부터 E5 스케줄 구성별 평균 연산 전력과 추정 운용 시간을 계산한다."""
    rows: list[dict] = []
    reid_ms = reid_res['latency_p50_ms'] if reid_res else 0.0
    reid_extra_w = max(0.0, (reid_res['pmic_w_mean'] - idle_w)) if reid_res else 0.0

    for d in det_results:
        if d['kind'] != 'detect':
            continue
        det_ms = d['latency_p50_ms']
        det_extra_w = max(0.0, d['pmic_w_mean'] - idle_w)
        # 1) 상시 최대 속도 (검출 + ReID)
        full_ms = det_ms + reid_ms
        full_fps = min(30.0, 1000.0 / max(1.0, full_ms))
        w_full = idle_w + det_extra_w + 0.5 * reid_extra_w
        # 2) 5 Hz 고정 주기
        duty_5hz = min(1.0, (full_ms * 5.0) / 1000.0)
        w_5hz = idle_w + duty_5hz * (det_extra_w + 0.5 * reid_extra_w)
        # 3) 적응형(아루코 80% 보임 -> 2 Hz 갤러리, 20% 가림 -> 10 Hz 검출+ReID)
        duty_adapt = min(1.0, (0.8 * 2.0 * full_ms + 0.2 * min(10.0, full_fps) * full_ms) / 1000.0)
        w_adapt = idle_w + duty_adapt * (det_extra_w + 0.5 * reid_extra_w)

        for mode, w_comp, eff_fps in (
            ('always_max', w_full, full_fps),
            ('fixed_5hz', w_5hz, min(5.0, full_fps)),
            ('adaptive_aruco_gated', w_adapt, min(10.0, full_fps)),
        ):
            total_w = drive_avg_w + w_comp
            hours = battery_wh / max(1.0, total_w)
            rows.append({
                'model': d['name'],
                'runtime': d['runtime'],
                'imgsz': d['imgsz'],
                'schedule': mode,
                'det_p50_ms': round(det_ms, 2),
                'det_plus_reid_ms': round(full_ms, 2),
                'effective_fps': round(eff_fps, 1),
                'compute_pmic_w': round(w_comp, 2),
                'est_runtime_h_100wh': round(hours, 2),
            })
    return rows


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--models-dir', type=Path, required=True)
    ap.add_argument('--out-json', type=Path, required=True)
    ap.add_argument('--camera', type=str, default='/dev/video0')
    ap.add_argument('--runs', type=int, default=35)
    ap.add_argument('--threads', type=int, default=4)
    args = ap.parse_args()

    frame, frame_src = make_test_frame(args.camera)
    crop = frame[100:620, 480:740].copy()

    print(f'[E5] Frame source: {frame_src}, temp={read_pi_temp_c():.1f}C, throttled={read_pi_throttled()}')
    idle = bench_idle(3.0)
    print(f'[E5] Idle PMIC={idle["pmic_w_mean"]:.2f} W, CPU={idle["cpu_mean_pct"]:.1f}%')

    aruco_res = bench_aruco_only(frame, runs=60)
    print(f'[E5] ArUco 1280x720: p50={aruco_res["latency_p50_ms"]:.1f} ms ({aruco_res["fps"]:.1f} FPS), PMIC={aruco_res["pmic_w_mean"]:.2f} W')

    results: list[dict] = [aruco_res]
    reid_best: Optional[dict] = None

    for p in sorted(args.models_dir.iterdir()):
        name = p.name
        try:
            if name.startswith('reid_') and name.endswith('.onnx'):
                r = bench_reid_model(p, crop, runs=50, threads=min(2, args.threads))
                results.append(r)
                if 'osnet' in name and (reid_best is None or 'int8' in name):
                    reid_best = r
                elif reid_best is None:
                    reid_best = r
                print(f'[E5] {name:38s} p50={r["latency_p50_ms"]:6.1f} ms  p95={r["latency_p95_ms"]:6.1f} ms  FPS={r["fps"]:5.1f}  CPU={r["cpu_mean_pct"]:5.1f}%  PMIC={r["pmic_w_mean"]:.2f}W  T={r["temp_max_c"]:.1f}C')
            elif name.startswith('yolo') and (name.endswith('.onnx') or name.endswith('_ncnn_model')):
                m = re.search(r'_(\d+)', name)
                imgsz = int(m.group(1)) if m else 320
                is_pose = 'pose' in name
                n_runs = max(15, args.runs // 2) if (imgsz == 640 and 's_' in name) else args.runs
                r = bench_yolo_model(p, frame, imgsz=imgsz, is_pose=is_pose, runs=n_runs, threads=args.threads)
                results.append(r)
                print(f'[E5] {name:38s} p50={r["latency_p50_ms"]:6.1f} ms  p95={r["latency_p95_ms"]:6.1f} ms  FPS={r["fps"]:5.1f}  CPU={r["cpu_mean_pct"]:5.1f}%  PMIC={r["pmic_w_mean"]:.2f}W  T={r["temp_max_c"]:.1f}C')
        except Exception as exc:
            print(f'[E5] FAIL {name}: {exc}')
            results.append({'name': name, 'error': str(exc)})

    valid_results = [r for r in results if 'error' not in r]
    schedules = estimate_schedule_tradeoffs(idle['pmic_w_mean'], aruco_res, valid_results, reid_best)

    report = {
        'timestamp': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        'host': 'rpi5',
        'frame_source': frame_src,
        'threads': args.threads,
        'idle': idle,
        'models': results,
        'schedules': schedules,
    }
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(f'[E5] Saved report -> {args.out_json}')


if __name__ == '__main__':
    main()
