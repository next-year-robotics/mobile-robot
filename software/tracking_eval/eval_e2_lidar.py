#!/usr/bin/env python3
"""E2 2D 라이다 다리 검출기 단독 평가기 (카메라/아루코 자동 라벨링, Jia 외 ICRA 2021 방식).

수집된 실물 세션에서:
  - 양성(user) 세션: ArUco PnP 또는 카메라 사람 검출 위치를 GT로 삼아
    거리 구간별(0.6~1.2, 1.2~2.0, 2.0~3.0, 3.0~4.0 m) 재현율·정밀도·위치 오차를 계산.
  - 빈 방(empty_room) 세션: 정적 장애물(의자·책상 다리·벽 모서리) 오검출 횟수(회/분)를 계산.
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

from mr_person.leg_detector import LegDetector, LegDetectorConfig, scan_to_base_points
from tracking_eval.metrics import wilson_ci


def evaluate_e2(
    user_sessions: list[Path],
    empty_sessions: list[Path],
    out_dir: Path,
    match_radius_m: float = 0.45,
) -> dict:
    det = LegDetector(LegDetectorConfig())
    bins = [(0.6, 1.2), (1.2, 2.0), (2.0, 3.0), (3.0, 4.0)]
    bin_stats = {f'{a:.1f}-{b:.1f}m': {'gt': 0, 'tp': 0, 'fp': 0, 'errs': []} for a, b in bins}

    for sdir in user_sessions:
        with (sdir / 'records.jsonl').open('r', encoding='utf-8') as f:
            for line in f:
                rec = json.loads(line)
                scan = rec.get('scan')
                pnp_list = rec.get('aruco_pnp', [])
                if not scan or not pnp_list:
                    continue
                gt = pnp_list[0]
                gx, gy = float(gt['scaled_bf_x_m']), float(gt['scaled_bf_y_m'])
                gr = math.hypot(gx, gy)
                bkey = None
                for a, b in bins:
                    if a <= gr < b:
                        bkey = f'{a:.1f}-{b:.1f}m'
                        break
                if bkey is None:
                    continue

                rngs = [r if r > 0 else float('nan') for r in scan['ranges']]
                xy, r_raw, valid = scan_to_base_points(rngs, scan['angle_min'], scan['angle_increment'])
                cands = det.detect_from_points(xy, r_raw, valid)

                bin_stats[bkey]['gt'] += 1
                matched = False
                best_err = float('inf')
                for c in cands:
                    err = math.hypot(c.x - gx, c.y - gy)
                    if err <= match_radius_m and err < best_err:
                        best_err = err
                        matched = True
                if matched:
                    bin_stats[bkey]['tp'] += 1
                    bin_stats[bkey]['errs'].append(best_err)
                    # 매칭되지 않은 나머지 후보는 FP
                    bin_stats[bkey]['fp'] += max(0, len(cands) - 1)
                else:
                    bin_stats[bkey]['fp'] += len(cands)

    # 빈 방 정적 장애물 오검출률 [회/분]
    empty_duration_s = 0.0
    empty_fp_pairs = 0
    empty_fp_all = 0
    for sdir in empty_sessions:
        meta = json.loads((sdir / 'meta.json').read_text())
        empty_duration_s += float(meta.get('duration_s', 0.0))
        with (sdir / 'records.jsonl').open('r', encoding='utf-8') as f:
            for line in f:
                rec = json.loads(line)
                scan = rec.get('scan')
                if not scan:
                    continue
                rngs = [r if r > 0 else float('nan') for r in scan['ranges']]
                xy, r_raw, valid = scan_to_base_points(rngs, scan['angle_min'], scan['angle_increment'])
                cands = det.detect_from_points(xy, r_raw, valid)
                empty_fp_all += len(cands)
                empty_fp_pairs += sum(1 for c in cands if c.is_pair)

    summary_bins = []
    for k, st in bin_stats.items():
        rec_rate, ci_lo, ci_hi = wilson_ci(st['tp'], st['gt'])
        prec = st['tp'] / max(1, st['tp'] + st['fp'])
        rms = float(np.sqrt(np.mean(np.square(st['errs'])))) if st['errs'] else float('nan')
        summary_bins.append({
            'range_bin': k,
            'gt_frames': st['gt'],
            'tp': st['tp'],
            'fp': st['fp'],
            'recall': rec_rate,
            'recall_ci95_low': ci_lo,
            'recall_ci95_high': ci_hi,
            'precision': prec,
            'pos_err_rms_m': rms,
        })

    empty_min = max(1e-6, empty_duration_s / 60.0)
    report = {
        'bins': summary_bins,
        'empty_room': {
            'duration_s': empty_duration_s,
            'fp_pair_per_min': empty_fp_pairs / empty_min if empty_duration_s > 0 else float('nan'),
            'fp_all_per_min': empty_fp_all / empty_min if empty_duration_s > 0 else float('nan'),
        },
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / 'e2_lidar_report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))

    # 거리별 재현율 곡선 그림
    fig, ax = plt.subplots(figsize=(8.0, 4.6))
    xs = np.arange(len(summary_bins))
    ys = [b['recall'] * 100.0 for b in summary_bins]
    elo = [max(0.0, b['recall'] * 100.0 - b['recall_ci95_low'] * 100.0) for b in summary_bins]
    ehi = [max(0.0, b['recall_ci95_high'] * 100.0 - b['recall'] * 100.0) for b in summary_bins]
    ax.bar(xs, ys, yerr=[elo, ehi], capsize=5, color='#2563EB', alpha=0.88)
    ax.axhline(90.0, color='#059669', ls='--', lw=1.4, label='E2 합격선 (재현율 90%)')
    ax.set_xticks(xs)
    ax.set_xticklabels([b['range_bin'] for b in summary_bins])
    ax.set_ylim(0, 108)
    ax.set_ylabel('다리 검출 재현율 [%] (Wilson 95% CI)')
    ax.set_xlabel('로봇-사람 수평 거리 구간')
    ax.set_title('E2. 2D 라이다 다리 검출기 거리별 재현율')
    ax.grid(axis='y', alpha=0.25)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out_dir / 'e2_lidar_recall.png', dpi=180)
    plt.close(fig)
    return report


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--user', type=Path, nargs='+', required=True)
    ap.add_argument('--empty', type=Path, nargs='*', default=[])
    ap.add_argument('--out-dir', type=Path, required=True)
    args = ap.parse_args()
    rep = evaluate_e2(args.user, args.empty, args.out_dir)
    print(json.dumps(rep, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
