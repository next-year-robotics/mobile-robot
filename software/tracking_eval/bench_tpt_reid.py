#!/usr/bin/env python3
"""E3 보조 공개 벤치마크: TPT-Bench 실제 혼잡 로봇 시점 시퀀스(0015)에서 재식별 ROC 검증."""
from __future__ import annotations

import json
import os
from pathlib import Path
import zipfile

import cv2
import numpy as np

from mr_person.identity_classifier import select_cost_optimal_threshold, sensitivity_operating_points
from mr_person.reid_gallery import (
    compute_lower_body_hsv_hist,
    OnnxReIDEmbedder,
    TargetAppearanceGallery,
)
from mr_person.yolo_detector import YoloPersonDetector
from tracking_eval.metrics import run_level_bootstrap_roc
from tracking_eval.plots import plot_e3_roc_and_weights


def _iou(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    area_a = max(1.0, (a[2] - a[0]) * (a[3] - a[1]))
    area_b = max(1.0, (b[2] - b[0]) * (b[3] - b[1]))
    return inter / (area_a + area_b - inter + 1e-6)


def main() -> None:
    ds_root = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking'))) / 'datasets/TPT-Bench'
    model_root = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking'))) / 'models'
    out_dir = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking'))) / 'runs/tpt_bench_e3'
    out_dir.mkdir(parents=True, exist_ok=True)

    gt = json.loads((ds_root / 'GTs/0015.json').read_text())
    zp = ds_root / 'panoramic_images/0015.zip'

    det = YoloPersonDetector(model_root / 'yolo26n_640.onnx', imgsz=640, conf_thresh=0.35)
    reid_osnet = OnnxReIDEmbedder(model_root / 'reid_osnet_x0_25_msmt17.onnx')
    reid_mnet = OnnxReIDEmbedder(model_root / 'reid_mobilenet_v3_small_256x128.onnx')

    gal_osnet = TargetAppearanceGallery()
    gal_mnet = TargetAppearanceGallery()

    # 시간순 정렬 후 균일 간격으로 300프레임 평가 (앞 15% = 갤러리 구축, 15~45% = 검증, 45~100% = 시험)
    keys = sorted(gt.keys())
    step = max(1, len(keys) // 320)
    sampled_keys = keys[::step]

    records = []
    with zipfile.ZipFile(zp) as z:
        name_map = {Path(n).stem: n for n in z.namelist() if n.endswith(('.jpg', '.png'))}
        for fi, k in enumerate(sampled_keys):
            if k not in name_map:
                continue
            info = gt[k]
            if not info.get('is_exist', 0) or not info.get('bbox'):
                continue
            gx, gy, gw, gh = info['bbox']
            gt_box = (float(gx), float(gy), float(gx + gw), float(gy + gh))

            buf = np.frombuffer(z.read(name_map[k]), dtype=np.uint8)
            img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            if img is None:
                continue
            h, w = img.shape[:2]

            # 앞 15% 구간: GT 크롭으로 아루코 닻 역할(갤러리 등록)
            if fi < int(len(sampled_keys) * 0.15):
                ix1, iy1 = max(0, int(gt_box[0])), max(0, int(gt_box[1]))
                ix2, iy2 = min(w, int(gt_box[2])), min(h, int(gt_box[3]))
                crop = img[iy1:iy2, ix1:ix2]
                if crop.shape[0] >= 30 and crop.shape[1] >= 15:
                    lh = compute_lower_body_hsv_hist(crop)
                    gal_osnet.add_confirmed(reid_osnet.embed(crop), lh, timestamp_s=float(fi))
                    gal_mnet.add_confirmed(reid_mnet.embed(crop), lh, timestamp_s=float(fi))
                continue

            # 검증/시험 구간: 실제 검출기(YOLO26n)가 잡은 모든 사람 후보 채점
            dets = det.detect(img)
            split = 'val' if fi < int(len(sampled_keys) * 0.45) else 'test'
            run_id = f'chunk_{fi // 20:02d}'

            for d in dets:
                box = (d.x1, d.y1, d.x2, d.y2)
                iou = _iou(box, gt_box)
                if iou >= 0.40:
                    label = 1
                elif iou <= 0.05:
                    label = 0
                else:
                    continue  # 모호한 부분 겹침 제외

                ix1, iy1 = max(0, int(d.x1)), max(0, int(d.y1))
                ix2, iy2 = min(w, int(d.x2)), min(h, int(d.y2))
                crop = img[iy1:iy2, ix1:ix2]
                if crop.shape[0] < 30 or crop.shape[1] < 15:
                    continue
                lh = compute_lower_body_hsv_hist(crop)
                sim_os, sim_col = gal_osnet.query(reid_osnet.embed(crop), lh, now_s=float(fi))
                sim_mn, _ = gal_mnet.query(reid_mnet.embed(crop), lh, now_s=float(fi))
                records.append({
                    'split': split,
                    'run_id': run_id,
                    'label': label,
                    'f6_color': sim_col,
                    'f1_mnet': sim_mn,
                    'f1_osnet': sim_os,
                    'osnet_plus_color': 0.75 * sim_os + 0.25 * sim_col,
                })

    val = [r for r in records if r['split'] == 'val']
    test = [r for r in records if r['split'] == 'test']
    y_va = np.array([r['label'] for r in val])
    y_te = np.array([r['label'] for r in test])
    rids_te = [r['run_id'] for r in test]

    models_out = []
    for key, label in (
        ('f6_color', '1. 하의 색만 (f6)'),
        ('f1_mnet', '2a. MobileNetV3-Small (ImageNet)'),
        ('f1_osnet', '2b. OSNet-x0.25 MSMT17 (제안 ReID)'),
        ('osnet_plus_color', '3. OSNet-x0.25 + 하의 색'),
    ):
        s_va = np.array([r[key] for r in val])
        s_te = np.array([r[key] for r in test])
        op10 = select_cost_optimal_threshold(y_va, s_va, c_fp=10.0, c_fn=1.0)
        sens = sensitivity_operating_points(y_va, s_va, ratios=(3.0, 10.0, 30.0))
        pred = s_te >= op10.threshold
        te_tpr = float(np.sum(pred & (y_te == 1)) / max(1, np.sum(y_te == 1)))
        te_fpr = float(np.sum(pred & (y_te == 0)) / max(1, np.sum(y_te == 0)))
        roc = run_level_bootstrap_roc(y_te, s_te, rids_te, n_boot=1000)
        models_out.append({
            'label': label,
            'roc': {'auc': roc.auc, 'ci_low': roc.ci_low, 'ci_high': roc.ci_high, 'fpr': roc.fpr, 'tpr': roc.tpr, 'n_runs': roc.n_runs},
            'operating_point_10x': {'val_threshold': op10.threshold, 'tpr': te_tpr, 'fpr': te_fpr},
            'sensitivity_val': [{'c_fp_ratio': s.c_fp, 'threshold': s.threshold, 'val_tpr': s.tpr, 'val_fpr': s.fpr} for s in sens],
        })
        print(f"{label:36s} AUC={roc.auc:.3f} [{roc.ci_low:.3f},{roc.ci_high:.3f}] | Test@10x: TPR={te_tpr:.3f}, FPR={te_fpr:.4f}")

    report = {
        'dataset': 'TPT-Bench seq 0015 (crowded robot-egocentric)',
        'gallery_size': gal_osnet.size,
        'n_val_pos': int(np.sum(y_va == 1)), 'n_val_neg': int(np.sum(y_va == 0)),
        'n_test_pos': int(np.sum(y_te == 1)), 'n_test_neg': int(np.sum(y_te == 0)),
        'models': models_out,
        'logistic_weights': {},
    }
    rp = out_dir / 'tpt_bench_e3_roc.json'
    rp.write_text(json.dumps(report, indent=2, ensure_ascii=False))
    plot_e3_roc_and_weights(rp, out_dir / 'tpt_bench_e3_roc.png')
    print(f"Saved TPT-Bench E3 ROC -> {rp} (test pos={report['n_test_pos']}, neg={report['n_test_neg']})")


if __name__ == '__main__':
    main()
