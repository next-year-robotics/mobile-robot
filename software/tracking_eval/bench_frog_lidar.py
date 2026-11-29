#!/usr/bin/env python3
"""E2 보조 공개 벤치마크: FROG 무릎 높이 2D 라이다 테스트셋에서 LegDetector 재현율·오차 검증."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

import h5py
import numpy as np

from mr_person.leg_detector import LegDetector, LegDetectorConfig
from tracking_eval.metrics import wilson_ci


def main() -> None:
    fp = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking'))) / 'datasets/FROG/frog_16-41_test.h5'
    out_p = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking'))) / 'runs/frog_e2_lidar.json'
    out_p.parent.mkdir(parents=True, exist_ok=True)

    det = LegDetector(LegDetectorConfig(min_range_m=0.4, max_range_m=4.5, robot_exclude_half_x_m=0.1, robot_exclude_half_y_m=0.1))

    # FROG Hokuyo URG/UTM: 720 rays over 180 deg (-pi/2 to +pi/2) or 270 deg? Infer exact angle span from circles vs scan dips!
    with h5py.File(fp, 'r') as f:
        scans = f['scans']
        circles = f['circles']
        c_idx = f['circle_idx'][:]
        c_num = f['circle_num'][:]
        n_total = scans.shape[0]

        # 각도 범위 자동 검증: 첫 유효 원(r < 4m)에 대해 -90..+90 vs -120..+120 vs -135..+135 매칭 비교
        best_span = None
        for span_deg in (180.0, 240.0, 270.0):
            amin = -math.radians(span_deg / 2.0)
            ainc = math.radians(span_deg) / 720.0
            hits = 0
            checked = 0
            for si in range(0, min(n_total, 4000), 20):
                cn = int(c_num[si])
                if cn == 0:
                    continue
                ci = int(c_idx[si])
                sc = scans[si]
                for row in circles[ci:ci + cn]:
                    cx, cy, _, cr, cphi, _ = row
                    if not (0.6 <= cr <= 3.5) or abs(cphi) > math.radians(span_deg / 2.0 - 5):
                        continue
                    ray = int(round((cphi - amin) / ainc))
                    if 2 <= ray < 718:
                        checked += 1
                        if np.nanmin(np.abs(sc[ray - 2:ray + 3] - cr)) < 0.35:
                            hits += 1
            rate = hits / max(1, checked)
            print(f'  span={span_deg:.0f} deg match rate={rate*100:.1f}% ({hits}/{checked})')
            if best_span is None or rate > best_span[0]:
                best_span = (rate, span_deg, amin, ainc)

        _, span_deg, amin, ainc = best_span
        print(f'[FROG] Selected scan span={span_deg:.0f} deg')

        bins = [(0.6, 1.2), (1.2, 2.0), (2.0, 3.0), (3.0, 4.0)]
        stats = {f'{a:.1f}-{b:.1f}m': {'gt': 0, 'tp': 0, 'errs': []} for a, b in bins}
        step = max(1, n_total // 2500)
        for si in range(0, n_total, step):
            cn = int(c_num[si])
            if cn == 0:
                continue
            ci = int(c_idx[si])
            gts = []
            for row in circles[ci:ci + cn]:
                cx, cy, _, cr, cphi, _ = row
                if 0.6 <= cr < 4.0 and abs(cphi) <= math.radians(span_deg / 2.0 - 3):
                    gts.append((float(cx), float(cy), float(cr)))
            if not gts:
                continue

            cands = det.detect_from_scan(scans[si], amin, ainc, laser_x=0.0, laser_y=0.0, laser_yaw=0.0)
            for gx, gy, gr in gts:
                bkey = next(f'{a:.1f}-{b:.1f}m' for a, b in bins if a <= gr < b)
                stats[bkey]['gt'] += 1
                best_d = min((math.hypot(c.x - gx, c.y - gy) for c in cands), default=99.0)
                if best_d <= 0.50:
                    stats[bkey]['tp'] += 1
                    stats[bkey]['errs'].append(best_d)

    out_bins = []
    for k, st in stats.items():
        rec, lo, hi = wilson_ci(st['tp'], st['gt'])
        rms = float(np.sqrt(np.mean(np.square(st['errs'])))) if st['errs'] else float('nan')
        out_bins.append({
            'range_bin': k, 'gt_people': st['gt'], 'tp': st['tp'],
            'recall': rec, 'ci95_low': lo, 'ci95_high': hi, 'pos_err_rms_m': rms,
        })
        print(f"  FROG {k:10s}: recall={rec*100:5.1f}% [{lo*100:4.1f},{hi*100:4.1f}] (n={st['gt']}) errRMS={rms:.3f}m")

    out_p.write_text(json.dumps({'dataset': 'FROG frog_16-41_test.h5', 'span_deg': span_deg, 'bins': out_bins}, indent=2))
    print('Saved:', out_p)


if __name__ == '__main__':
    main()
