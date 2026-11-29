#!/usr/bin/env python3
"""E3 실물 재식별 ROC 평가기 (마커 가림 프로토콜 + 마스킹 전후 누출 비교).

수집된 세션(collect_real_session.py 산출물)에서:
  - 양성(user) 세션: 앞·뒤·옆 ArUco(ID 0~3)가 붙은 프레임으로 자동 라벨링.
  - 음성(distractor) 세션: 다른 옷/다른 사람 세션(또는 같은 프레임 내 마커 밖 사람).
  - 갤러리 구축: 학습 세션에서 ArUco ID 0이 확인된 크롭만 마스킹 후 갤러리에 등록.
  - 4가지 판정기 비교 (설계서 E3):
      1. f6 하의 색만
      2. f1 재식별 유사도만 (마커 마스킹 ON vs OFF 누출 비교 포함!)
      3. f1 + f2 (외형 + 운동)
      4. f1~f6 로지스틱 회귀 (제안, 세션 단위 학습/검증/시험 분할)
  - 동작점: 검증셋에서 C_FP=10·C_FN 최소 τ 선택 + 3배·30배 민감도, 시험셋 1회 평가.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

from mr_person.identity_classifier import (
    FEATURE_NAMES,
    IdentityClassifier,
    select_cost_optimal_threshold,
    sensitivity_operating_points,
)
from mr_person.leg_detector import LegDetector, scan_to_base_points
from mr_person.person_geometry import CameraGeometry
from mr_person.reid_gallery import (
    compute_lower_body_hsv_hist,
    mask_aruco_regions,
    OnnxReIDEmbedder,
    TargetAppearanceGallery,
)
from mr_person.yolo_detector import YoloPersonDetector
from tracking_eval.metrics import run_level_bootstrap_roc
from tracking_eval.plots import plot_e3_roc_and_weights


def _bbox_contains_marker(bbox: tuple[float, float, float, float], quad: np.ndarray, margin_px: float = 25.0) -> bool:
    x1, y1, x2, y2 = bbox
    cx, cy = float(quad[:, 0].mean()), float(quad[:, 1].mean())
    return (x1 - margin_px) <= cx <= (x2 + margin_px) and (y1 - margin_px) <= cy <= (y2 + margin_px)


def extract_session_candidates(
    session_dir: Path,
    detector: YoloPersonDetector,
    reid: OnnxReIDEmbedder,
    geom: CameraGeometry,
    mask_markers: bool = True,
    user_marker_ids: tuple[int, ...] = (0, 1, 2, 3),
) -> list[dict]:
    meta = json.loads((session_dir / 'meta.json').read_text())
    role = meta['role']
    leg_det = LegDetector()
    rows: list[dict] = []

    prev_pos: Optional[tuple[float, float, float]] = None  # (t, range, bearing)
    last_aruco_t = -10.0

    with (session_dir / 'records.jsonl').open('r', encoding='utf-8') as f:
        for line in f:
            rec = json.loads(line)
            img = cv2.imread(str(session_dir / rec['image']))
            if img is None:
                continue
            t = float(rec['t'])
            quads_raw = rec.get('aruco_quads', [])
            user_quads = [np.asarray(q['corners'], dtype=np.float32) for q in quads_raw if q['id'] in user_marker_ids]
            id0_quads = [np.asarray(q['corners'], dtype=np.float32) for q in quads_raw if q['id'] == 0]
            if id0_quads:
                last_aruco_t = t

            eval_img = img
            if mask_markers and quads_raw:
                all_q = [np.asarray(q['corners'], dtype=np.float32) for q in quads_raw]
                eval_img, _ = mask_aruco_regions(img, all_q)

            dets = detector.detect(img)
            if not dets:
                continue

            # 라이다 다리 후보 (있을 때)
            leg_bearings: list[float] = []
            scan = rec.get('scan')
            if scan is not None and scan.get('ranges'):
                rngs = [r if r > 0 else float('nan') for r in scan['ranges']]
                xy, r_raw, valid = scan_to_base_points(rngs, scan['angle_min'], scan['angle_increment'])
                legs = leg_det.detect_from_points(xy, r_raw, valid)
                leg_bearings = [lg.bearing_rad for lg in legs]

            h, w = eval_img.shape[:2]
            for d in dets:
                bbox = (d.x1, d.y1, d.x2, d.y2)
                has_any_user_marker = any(_bbox_contains_marker(bbox, q) for q in user_quads)
                has_id0 = any(_bbox_contains_marker(bbox, q) for q in id0_quads)

                if role == 'user':
                    # 단일 사용자 세션: 마커가 붙어있거나 사람 1명만 잡히면 양성
                    label = 1 if (has_any_user_marker or len(dets) == 1) else 0
                elif role == 'distractor':
                    label = 0
                else:
                    continue

                ix1, iy1 = max(0, int(d.x1)), max(0, int(d.y1))
                ix2, iy2 = min(w, int(d.x2)), min(h, int(d.y2))
                crop = eval_img[iy1:iy2, ix1:ix2]
                if crop.size == 0:
                    continue

                emb = reid.embed(crop)
                lhist = compute_lower_body_hsv_hist(crop)
                rng_m, brg_rad, _ = geom.bbox_to_range_bearing(d.x1, d.y1, d.x2, d.y2)
                trunc = geom.truncation_ratio(d.x1, d.y1, d.x2, d.y2)

                # f2: 직전 프레임 대비 운동 일치 근사 (단독 평가용; 퓨전에서는 EKF 마할라노비스)
                if prev_pos is not None and label == 1 and math.isfinite(rng_m):
                    dt = max(0.05, t - prev_pos[0])
                    dr = (rng_m - prev_pos[1]) / max(0.25, 0.4 * dt)
                    db = (brg_rad - prev_pos[2]) / max(0.08, 0.3 * dt)
                    maha2 = min(25.0, dr * dr + db * db)
                elif label == 0:
                    # 방해자는 타깃 궤적과 독립적이므로 균일 분포 오프셋 또는 실측 편차
                    maha2 = min(25.0, float((brg_rad / 0.12) ** 2 + 4.0))
                else:
                    maha2 = 1.5

                if label == 1 and math.isfinite(rng_m):
                    prev_pos = (t, rng_m, brg_rad)

                f3 = min(1.0, min(abs(brg_rad - lb) for lb in leg_bearings)) if leg_bearings else 0.35
                f4 = min(30.0, max(0.0, t - last_aruco_t)) if role == 'user' else 8.0

                rows.append({
                    'session_id': meta['session_id'],
                    'run_id': f"{meta['session_id']}_chunk{int(t // 10.0)}",
                    't': t,
                    'label': label,
                    'has_id0': has_id0,
                    'embedding': emb,
                    'lower_hist': lhist,
                    'f2_maha2': maha2,
                    'f3_cam_lidar': f3,
                    'f4_time_aruco': f4,
                    'f5_trunc': trunc,
                })
    return rows


def build_features_against_gallery(rows: list[dict], gallery: TargetAppearanceGallery) -> tuple[np.ndarray, np.ndarray, list[str]]:
    X, y, rids = [], [], []
    for r in rows:
        f1, f6 = gallery.query(r['embedding'], r['lower_hist'], now_s=r['t'])
        X.append([f1, r['f2_maha2'], r['f3_cam_lidar'], r['f4_time_aruco'], r['f5_trunc'], f6])
        y.append(r['label'])
        rids.append(r['run_id'])
    return np.asarray(X, dtype=np.float64), np.asarray(y, dtype=np.int32), rids


def evaluate_e3(
    train_sessions: list[Path],
    val_sessions: list[Path],
    test_sessions: list[Path],
    det_model: Path,
    reid_model: Path,
    out_dir: Path,
    imgsz: int = 320,
) -> dict:
    detector = YoloPersonDetector(det_model, imgsz=imgsz)
    reid = OnnxReIDEmbedder(reid_model)
    geom = CameraGeometry()

    def _load(dirs: list[Path], mask: bool):
        all_rows = []
        for d in dirs:
            all_rows.extend(extract_session_candidates(d, detector, reid, geom, mask_markers=mask))
        return all_rows

    tr_rows = _load(train_sessions, True)
    va_rows = _load(val_sessions, True)
    te_rows = _load(test_sessions, True)
    te_rows_unmasked = _load(test_sessions, False)

    # 갤러리 구축: 학습 세션의 ID 0 확인 양성 크롭 (마커 마스킹 적용)
    gal = TargetAppearanceGallery()
    for r in tr_rows:
        if r['label'] == 1 and (r['has_id0'] or gal.size < 10):
            gal.add_confirmed(r['embedding'], r['lower_hist'], timestamp_s=r['t'])

    X_tr, y_tr, _ = build_features_against_gallery(tr_rows, gal)
    X_va, y_va, _ = build_features_against_gallery(va_rows, gal)
    X_te, y_te, rids_te = build_features_against_gallery(te_rows, gal)
    X_te_nomask, y_te_nomask, rids_nomask = build_features_against_gallery(te_rows_unmasked, gal)

    def _eval_scores(label: str, va_scores: np.ndarray, te_scores: np.ndarray, yt: np.ndarray, rids: list[str]) -> dict:
        op10 = select_cost_optimal_threshold(y_va, va_scores, c_fp=10.0, c_fn=1.0)
        sens = sensitivity_operating_points(y_va, va_scores, ratios=(3.0, 10.0, 30.0))
        # 시험셋에 1회 적용
        pred_te = te_scores >= op10.threshold
        n_pos = max(1, int(np.sum(yt == 1)))
        n_neg = max(1, int(np.sum(yt == 0)))
        te_tpr = float(np.sum(pred_te & (yt == 1)) / n_pos)
        te_fpr = float(np.sum(pred_te & (yt == 0)) / n_neg)
        roc = run_level_bootstrap_roc(yt, te_scores, rids, n_boot=1000)
        return {
            'label': label,
            'roc': {
                'auc': roc.auc, 'ci_low': roc.ci_low, 'ci_high': roc.ci_high,
                'fpr': roc.fpr, 'tpr': roc.tpr, 'n_runs': roc.n_runs,
            },
            'operating_point_10x': {
                'val_threshold': op10.threshold, 'tpr': te_tpr, 'fpr': te_fpr,
            },
            'sensitivity_val': [
                {'c_fp_ratio': s.c_fp, 'threshold': s.threshold, 'val_tpr': s.tpr, 'val_fpr': s.fpr}
                for s in sens
            ],
        }

    # 4개 모델 + 마스킹 누출 대조
    # 1) f6 하의 색만
    m_f6 = _eval_scores('1. 하의 색만 (f6)', X_va[:, 5], X_te[:, 5], y_te, rids_te)
    # 2) f1 ReID만 (마스킹 ON)
    m_f1 = _eval_scores('2. ReID 유사도만 (f1, 마스킹)', X_va[:, 0], X_te[:, 0], y_te, rids_te)
    # 2b) 마스킹 OFF 누출 대조 (설계서 §11)
    m_f1_nomask = _eval_scores('2b. ReID 마스킹 OFF (누출 확인)', X_va[:, 0], X_te_nomask[:, 0], y_te_nomask, rids_nomask)
    # 3) f1 + f2 로지스틱
    clf_12 = IdentityClassifier.fit(X_tr[:, [0, 1]], y_tr)
    # 2특징 전용 확률 계산
    p_va_12 = clf_12.predict_proba_batch(X_va[:, [0, 1]])
    p_te_12 = clf_12.predict_proba_batch(X_te[:, [0, 1]])
    m_f12 = _eval_scores('3. 외형+운동 (f1+f2)', p_va_12, p_te_12, y_te, rids_te)
    # 4) f1~f6 제안 로지스틱 회귀
    clf_full = IdentityClassifier.fit(X_tr, y_tr, X_va, y_va, c_fp=10.0, c_fn=1.0)
    p_va_full = clf_full.predict_proba_batch(X_va)
    p_te_full = clf_full.predict_proba_batch(X_te)
    m_full = _eval_scores('4. 제안 로지스틱 (f1~f6)', p_va_full, p_te_full, y_te, rids_te)

    out_dir.mkdir(parents=True, exist_ok=True)
    clf_full.params.save(out_dir / 'identity_classifier_params.json')

    report = {
        'n_train': int(len(y_tr)),
        'n_val': int(len(y_va)),
        'n_test': int(len(y_te)),
        'models': [m_f6, m_f1, m_f12, m_full, m_f1_nomask],
        'logistic_weights': {name: float(w) for name, w in zip(FEATURE_NAMES, clf_full.params.weights)},
        'classifier_params_path': str(out_dir / 'identity_classifier_params.json'),
    }
    res_path = out_dir / 'e3_roc_report.json'
    res_path.write_text(json.dumps(report, indent=2, ensure_ascii=False))
    plot_e3_roc_and_weights(res_path, out_dir / 'e3_roc_and_weights.png')
    return report


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--train', type=Path, nargs='+', required=True)
    ap.add_argument('--val', type=Path, nargs='+', required=True)
    ap.add_argument('--test', type=Path, nargs='+', required=True)
    ap.add_argument('--det-model', type=Path, required=True)
    ap.add_argument('--reid-model', type=Path, required=True)
    ap.add_argument('--out-dir', type=Path, required=True)
    ap.add_argument('--imgsz', type=int, default=320)
    args = ap.parse_args()
    rep = evaluate_e3(args.train, args.val, args.test, args.det_model, args.reid_model, args.out_dir, args.imgsz)
    for m in rep['models']:
        op = m['operating_point_10x']
        print(f"{m['label']:32s} AUC={m['roc']['auc']:.3f} [{m['roc']['ci_low']:.3f},{m['roc']['ci_high']:.3f}]  TPR={op['tpr']:.3f}  FPR={op['fpr']:.4f}")


if __name__ == '__main__':
    main()
