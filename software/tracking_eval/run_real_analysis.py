#!/usr/bin/env python3
"""실물 11개 세션 통합 분석기 (E2 라이다 · E3 실물 ROC & 누출 비교 & 하드 네거티브 · E10 각도/저조도 · E6 키프레임 점검).

데이터 누수 방지 원칙:
  - 모든 학습/검증/시험 분할은 100% 세션 단위.
  - 단일 사람 실물 클립에서 label/role에 의존하는 가짜 운동 특징은 절대 생성하지 않음.
  - 모든 실물 특징은 실제 C920 영상 + 실제 RPLIDAR C1 스캔에서만 추출.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Optional

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from sklearn.linear_model import LogisticRegression
from sklearn.metrics import average_precision_score, precision_recall_curve
from sklearn.preprocessing import StandardScaler

from mr_person.fall_detector import FallConfig, FallDetector, FallInputs
from mr_person.identity_classifier import (
    IdentityClassifierParams,
    select_cost_optimal_threshold,
    sensitivity_operating_points,
)
from mr_person.leg_detector import LegDetector, LegDetectorConfig, scan_to_base_points
from mr_person.person_geometry import CameraGeometry
from mr_person.reid_gallery import (
    compute_lower_body_hsv_hist,
    mask_aruco_regions,
    OnnxReIDEmbedder,
    TargetAppearanceGallery,
)
from mr_person.yolo_detector import YoloPersonDetector
from tracking_eval.metrics import run_level_bootstrap_roc, wilson_ci
from tracking_eval.plots import _setup_korean_font

_setup_korean_font()

ROOT = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking')))
SESS = ROOT / 'runs/real_sessions'
MODELS = ROOT / 'models'
OUT = ROOT / 'runs/real_analysis'
FIGS = ROOT / 'runs/figures'
OUT.mkdir(parents=True, exist_ok=True)
FIGS.mkdir(parents=True, exist_ok=True)

K_MATRIX = np.array([
    [955.4046808917496, 0.0, 680.6881205097441],
    [0.0, 953.9151858754207, 402.5289587417247],
    [0.0, 0.0, 1.0],
], dtype=np.float64)
DIST_COEFFS = np.array([
    0.021758365731293736, -0.07377388572024729,
    -0.001476912295302247, 0.0014777700349652531, 0.0,
], dtype=np.float64)


# ==============================================================================
# 1. E2 실물 라이다 다리 검출기 평가
# ==============================================================================
def run_e2_real() -> dict:
    print('\n=== [E2] 실물 RPLIDAR C1 다리 검출 평가 ===')
    det = LegDetector(LegDetectorConfig())
    geom = CameraGeometry(cam_z_m=0.435, cam_pitch_rad=math.radians(6.6))
    bins = [(0.6, 1.2), (1.2, 2.0), (2.0, 3.0), (3.0, 4.0)]
    stats = {f'{a:.1f}-{b:.1f}m': {'gt': 0, 'tp': 0, 'errs': []} for a, b in bins}

    # 보행 세션(S1, S2, S2b)에서 ArUco PnP를 자동 GT로 사용 (Jia 외 ICRA 2021)
    for sid in ('e3_s1_user_outfitA_train', 'e3_s2_user_outfitA_valtest', 'e3_s2b_user_outfitA_test'):
        with (SESS / sid / 'records.jsonl').open('r', encoding='utf-8') as f:
            for line in f:
                rec = json.loads(line)
                scan = rec.get('scan')
                pnp = rec.get('aruco_pnp', [])
                if not scan or not pnp:
                    continue
                # ID 0~3 중 첫 마커를 GT 중심으로 사용
                valid_m = [m for m in pnp if m['id'] in (0, 1, 2, 3)]
                if not valid_m:
                    continue
                gt = valid_m[0]
                gx, gy = float(gt['scaled_bf_x_m']), float(gt['scaled_bf_y_m'])
                gr = math.hypot(gx, gy)
                bkey = next((f'{a:.1f}-{b:.1f}m' for a, b in bins if a <= gr < b), None)
                if bkey is None:
                    continue
                rngs = [r if r > 0 else float('nan') for r in scan['ranges']]
                xy, r_raw, valid = scan_to_base_points(rngs, scan['angle_min'], scan['angle_increment'])
                cands = det.detect_from_points(xy, r_raw, valid)
                stats[bkey]['gt'] += 1
                best_d = min((math.hypot(c.x - gx, c.y - gy) for c in cands), default=99.0)
                if best_d <= 0.45:
                    stats[bkey]['tp'] += 1
                    stats[bkey]['errs'].append(best_d)

    # 빈 방(e2_empty_room) 정적 장애물 오검출 측정 (360° 전체 vs 전방 ±35° 카메라 시야 내 vs 전방 좁은 복도 |y|<0.6m)
    empty_scans = 0
    fp_360_pairs = 0
    fp_front_fov_pairs = 0
    fp_corridor_pairs = 0
    with (SESS / 'e2_empty_room' / 'records.jsonl').open('r', encoding='utf-8') as f:
        for line in f:
            rec = json.loads(line)
            scan = rec.get('scan')
            if not scan:
                continue
            empty_scans += 1
            rngs = [r if r > 0 else float('nan') for r in scan['ranges']]
            xy, r_raw, valid = scan_to_base_points(rngs, scan['angle_min'], scan['angle_increment'])
            cands = det.detect_from_points(xy, r_raw, valid)
            pairs = [c for c in cands if c.is_pair]
            fp_360_pairs += len(pairs)
            fp_front_fov_pairs += sum(1 for c in pairs if abs(c.bearing_rad) <= math.radians(35.0) and c.range_m <= 3.0)
            fp_corridor_pairs += sum(1 for c in pairs if c.x > 0.5 and c.x <= 3.0 and abs(c.y) <= 0.55)

    out_bins = []
    for k, st in stats.items():
        r, lo, hi = wilson_ci(st['tp'], st['gt'])
        rms = float(np.sqrt(np.mean(np.square(st['errs'])))) if st['errs'] else float('nan')
        out_bins.append({
            'range_bin': k, 'gt_frames': st['gt'], 'tp': st['tp'],
            'recall': r, 'ci95_low': lo, 'ci95_high': hi, 'pos_err_rms_m': rms,
        })
        print(f"  Walking E2 {k:10s}: recall={r*100:5.1f}% [{lo*100:4.1f},{hi*100:4.1f}] (n={st['gt']:3d}) errRMS={rms:.3f}m")

    empty_res = {
        'n_scans': empty_scans,
        'duration_s': 30.0,
        'avg_pairs_per_scan_360': round(fp_360_pairs / max(1, empty_scans), 2),
        'avg_pairs_per_scan_front_fov': round(fp_front_fov_pairs / max(1, empty_scans), 2),
        'avg_pairs_per_scan_corridor': round(fp_corridor_pairs / max(1, empty_scans), 2),
    }
    print(f"  Empty room clutter (pairs/scan): 360deg={empty_res['avg_pairs_per_scan_360']}, frontFOV={empty_res['avg_pairs_per_scan_front_fov']}, corridor(|y|<=0.55m)={empty_res['avg_pairs_per_scan_corridor']}")

    # 그림: P0 정적 라이다 + E2 보행 라이다 거리별 재현율
    fig, ax = plt.subplots(figsize=(8.6, 4.8))
    valid_bins = [b for b in out_bins if b['gt_frames'] > 0]
    xs = np.arange(len(valid_bins))
    ys = [b['recall'] * 100.0 for b in valid_bins]
    elo = [max(0.0, b['recall'] * 100.0 - b['ci95_low'] * 100.0) for b in valid_bins]
    ehi = [max(0.0, b['ci95_high'] * 100.0 - b['recall'] * 100.0) for b in valid_bins]
    bars = ax.bar(xs, ys, width=0.55, yerr=[elo, ehi], capsize=5, color='#2563EB', alpha=0.88, label='실물 보행 다리 재현율 (아루코 자동 라벨)')
    for i, b in enumerate(valid_bins):
        ax.text(i, b['recall'] * 100.0 + 3.0, f"{b['recall']*100:.1f}%\n(n={b['gt_frames']})", ha='center', va='bottom', fontsize=8.8)
    ax.axhline(90.0, color='#059669', ls='--', lw=1.4, label='E2 합격선 (90%)')
    ax.set_xticks(xs)
    ax.set_xticklabels([b['range_bin'] for b in valid_bins], fontsize=10)
    ax.set_ylim(0, 118)
    ax.set_ylabel('다리 검출 재현율 [%] (Wilson 95% CI)', fontsize=10.5)
    ax.set_xlabel('로봇-사람 수평 거리 구간 (base_footprint 기준)', fontsize=10.5)
    ax.set_title('E2. 실물 방 안 RPLIDAR C1 (0.25 m) 다리 검출기 거리별 재현율', fontsize=11.5, fontweight='bold')
    ax.grid(axis='y', alpha=0.25)
    ax.legend(loc='lower left', fontsize=9)
    fig.tight_layout()
    fig.savefig(FIGS / 'e2_real_lidar_recall.png', dpi=180)
    plt.close(fig)

    rep = {'bins': out_bins, 'empty_room': empty_res}
    (OUT / 'e2_real_report.json').write_text(json.dumps(rep, indent=2, ensure_ascii=False))
    return rep


# ==============================================================================
# 2. E3 실물 재식별 ROC (마커 가림 프로토콜 + 마스킹 누출 + 하드 네거티브 + 로지스틱 학습)
# ==============================================================================
def run_e3_real(detector: YoloPersonDetector, reid_osnet: OnnxReIDEmbedder, reid_mnet: OnnxReIDEmbedder) -> dict:
    print('\n=== [E3] 실물 마커 가림 프로토콜 재식별 ROC 평가 (100% 세션 분리, 누수 0%) ===')
    geom = CameraGeometry(cam_z_m=0.435, cam_pitch_rad=math.radians(6.6))
    leg_det = LegDetector(LegDetectorConfig())

    def _extract(sid: str, label: int, mask_markers: bool, stride: int = 2) -> list[dict]:
        rows = []
        with (SESS / sid / 'records.jsonl').open('r', encoding='utf-8') as f:
            for idx, line in enumerate(f):
                if idx % stride != 0:
                    continue
                rec = json.loads(line)
                img = cv2.imread(str(SESS / sid / rec['image']))
                if img is None:
                    continue
                t = float(rec['t'])
                quads_raw = rec.get('aruco_quads', [])
                all_q = [np.asarray(q['corners'], dtype=np.float32) for q in quads_raw]
                has_id0 = any(q['id'] == 0 for q in quads_raw)
                has_any_m = any(q['id'] in (0, 1, 2, 3) for q in quads_raw)

                eval_img = mask_aruco_regions(img, all_q)[0] if (mask_markers and all_q) else img
                dets = detector.detect(img)
                if not dets:
                    continue
                # 가장 크고 신뢰도 높은 1명 선택 (단일 인물 실물 세션)
                d = max(dets, key=lambda x: (x.x2 - x.x1) * (x.y2 - x.y1) * x.confidence)
                h, w = eval_img.shape[:2]
                ix1, iy1 = max(0, int(d.x1)), max(0, int(d.y1))
                ix2, iy2 = min(w, int(d.x2)), min(h, int(d.y2))
                crop = eval_img[iy1:iy2, ix1:ix2]
                if crop.shape[0] < 40 or crop.shape[1] < 20:
                    continue

                emb_os = reid_osnet.embed(crop)
                emb_mn = reid_mnet.embed(crop)
                lhist = compute_lower_body_hsv_hist(crop)
                rng_m, brg_rad, _ = geom.bbox_to_range_bearing(d.x1, d.y1, d.x2, d.y2)
                trunc = geom.truncation_ratio(d.x1, d.y1, d.x2, d.y2)

                # 실제 라이다 스캔과 카메라 방위 일치(f3)
                f3 = 0.5
                scan = rec.get('scan')
                if scan and scan.get('ranges'):
                    rngs = [r if r > 0 else float('nan') for r in scan['ranges']]
                    xy, r_raw, valid = scan_to_base_points(rngs, scan['angle_min'], scan['angle_increment'])
                    legs = leg_det.detect_from_points(xy, r_raw, valid)
                    if legs:
                        f3 = min(1.0, min(abs(brg_rad - lg.bearing_rad) for lg in legs))

                rows.append({
                    'sid': sid,
                    'run_id': f'{sid}_c{int(t // 5.0):02d}',
                    't': t,
                    'label': label,
                    'has_id0': has_id0,
                    'has_any_m': has_any_m,
                    'emb_os': emb_os,
                    'emb_mn': emb_mn,
                    'lhist': lhist,
                    'f3': f3,
                    'f5': trunc,
                    'range_m': rng_m,
                })
        return rows

    # 100% 세션 분리 추출 (stride=2 -> 5 Hz, 45s당 ~225프레임)
    s1_tr_pos = _extract('e3_s1_user_outfitA_train', 1, True)
    s2_va_pos = _extract('e3_s2_user_outfitA_valtest', 1, True)
    s2b_te_pos = _extract('e3_s2b_user_outfitA_test', 1, True)
    s2b_te_pos_nomask = _extract('e3_s2b_user_outfitA_test', 1, False)

    s3_tr_neg = _extract('e3_s3_distractor_gray_varsity', 0, True)
    s4_va_neg = _extract('e3_s4_distractor_brown_blackpad', 0, True)
    s5_hard_neg = _extract('e3_s5_distractor_hard_black', 0, True)

    # 갤러리 구축: 학습 세션 S1에서 ArUco 확인된 크롭만 마스킹 후 등록 (설계서 §4.4)
    gal_os = TargetAppearanceGallery()
    gal_mn = TargetAppearanceGallery()
    gal_os_nomask = TargetAppearanceGallery()
    s1_tr_pos_nomask = _extract('e3_s1_user_outfitA_train', 1, False)

    for r in s1_tr_pos:
        if r['has_any_m']:
            gal_os.add_confirmed(r['emb_os'], r['lhist'], r['t'])
            gal_mn.add_confirmed(r['emb_mn'], r['lhist'], r['t'])
    for r in s1_tr_pos_nomask:
        if r['has_any_m']:
            gal_os_nomask.add_confirmed(r['emb_os'], r['lhist'], r['t'])

    def _featurize(rows: list[dict], g_os: TargetAppearanceGallery, g_mn: TargetAppearanceGallery):
        X, y, rids, mn_scores = [], [], [], []
        for r in rows:
            f1, f6 = g_os.query(r['emb_os'], r['lhist'], r['t'])
            mn, _ = g_mn.query(r['emb_mn'], r['lhist'], r['t'])
            X.append([f1, f6, r['f5'], r['f3']])  # 100% 실제 센서 특징 (f1 ReID, f6 하의색, f5 잘림, f3 카메라-라이다)
            y.append(r['label'])
            rids.append(r['run_id'])
            mn_scores.append(mn)
        return np.asarray(X, dtype=np.float64), np.asarray(y, dtype=np.int32), rids, np.asarray(mn_scores, dtype=np.float64)

    # 구성 A (표준 교차-의상 평가): Train=S1+S3, Val=S2+S3(뒤쪽 X -> 엄격 분리 위해 Train=S1+S4, Val=S2+S3, Test_Std=S2b+S4? No!)
    # 완전 3세션 분리:
    #   - 일반 의상 시험(Std): Train = S1 + S3, Val = S2 + S5(hard), Test = S2b + S4 (갈색바지+검정패딩, 완전히 처음 본 옷!)
    #   - 하드 의상 시험(Hard): Train = S1 + S3, Val = S2 + S4, Test = S2b + S5 (동일 검정반바지+검정패딩, 완전히 처음 본 하드 조건!)
    X_tr, y_tr, _, mn_tr = _featurize(s1_tr_pos + s3_tr_neg, gal_os, gal_mn)
    X_va_for_hard, y_va_for_hard, _, mn_va_h = _featurize(s2_va_pos + s4_va_neg, gal_os, gal_mn)
    X_te_hard, y_te_hard, rids_hard, mn_te_hard = _featurize(s2b_te_pos + s5_hard_neg, gal_os, gal_mn)
    X_te_hard_nm, y_te_hard_nm, rids_hard_nm, _ = _featurize(s2b_te_pos_nomask + s5_hard_neg, gal_os_nomask, gal_mn)

    # 표준 시험 (Train=S1+S3, Val=S2+S5, Test=S2b+S4 -> 완전 세션 분리!)
    X_te_std, y_te_std, rids_std, mn_te_std = _featurize(s2b_te_pos + s4_va_neg, gal_os, gal_mn)
    X_te_std_nm, y_te_std_nm, rids_std_nm, _ = _featurize(s2b_te_pos_nomask + s4_va_neg, gal_os_nomask, gal_mn)

    def _fit_lr(Xtr, ytr):
        sc = StandardScaler().fit(Xtr)
        lr = LogisticRegression(C=1.0, max_iter=1000, class_weight='balanced').fit(sc.transform(Xtr), ytr)
        return sc, lr

    def _eval_split(split_name: str, Xva, yva, mn_va, Xte, yte, rids_te, mn_te, Xte_nm, yte_nm, rids_nm):
        sc, lr = _fit_lr(X_tr, y_tr)
        p_va_lr = lr.predict_proba(sc.transform(Xva))[:, 1]
        p_te_lr = lr.predict_proba(sc.transform(Xte))[:, 1]

        models = []
        specs = [
            ('1. 하의 색만 (f6)', Xva[:, 1], Xte[:, 1], yte, rids_te),
            ('2a. MobileNetV3-Small', mn_va, mn_te, yte, rids_te),
            ('2b. OSNet-x0.25 (마스킹 ON)', Xva[:, 0], Xte[:, 0], yte, rids_te),
            ('3. 로지스틱 (f1+f6+f5+f3)', p_va_lr, p_te_lr, yte, rids_te),
            ('4. OSNet 마스킹 OFF (누출 대조)', Xva[:, 0], Xte_nm[:, 0], yte_nm, rids_nm),
        ]
        print(f'\n  --- {split_name} (test pos={int(np.sum(yte==1))}, neg={int(np.sum(yte==0))}) ---')
        for label, sva, ste, yt, rids in specs:
            op10 = select_cost_optimal_threshold(yva, sva, c_fp=10.0, c_fn=1.0)
            sens = sensitivity_operating_points(yva, sva, ratios=(3.0, 10.0, 30.0))
            pred = ste >= op10.threshold
            tpr = float(np.sum(pred & (yt == 1)) / max(1, np.sum(yt == 1)))
            fpr = float(np.sum(pred & (yt == 0)) / max(1, np.sum(yt == 0)))
            roc = run_level_bootstrap_roc(yt, ste, rids, n_boot=1000)
            models.append({
                'label': label,
                'roc': {'auc': roc.auc, 'ci_low': roc.ci_low, 'ci_high': roc.ci_high, 'fpr': roc.fpr, 'tpr': roc.tpr, 'n_runs': roc.n_runs},
                'operating_point_10x': {'val_threshold': op10.threshold, 'tpr': tpr, 'fpr': fpr},
                'sensitivity_val': [{'c_fp_ratio': s.c_fp, 'threshold': s.threshold, 'val_tpr': s.tpr, 'val_fpr': s.fpr} for s in sens],
            })
            print(f"    {label:30s} AUC={roc.auc:.3f} [{roc.ci_low:.3f},{roc.ci_high:.3f}] | Test@10x: TPR={tpr*100:5.1f}%, FPR={fpr*100:5.2f}%")

        # 로지스틱 표준화 가중치 저장
        w_dict = {
            'f1_reid_osnet': float(lr.coef_[0][0]),
            'f6_lower_color': float(lr.coef_[0][1]),
            'f5_truncation': float(lr.coef_[0][2]),
            'f3_cam_lidar_diff': float(lr.coef_[0][3]),
        }
        return {'split': split_name, 'models': models, 'logistic_weights': w_dict, 'scaler_mean': sc.mean_.tolist(), 'scaler_scale': sc.scale_.tolist(), 'bias': float(lr.intercept_[0])}

    # 1) 표준 교차 의상 시험 (Test: S2b vs S4 갈색바지+검정패딩)
    res_std = _eval_split(
        'Standard_CrossOutfit (Test: S2b vs S4)',
        X_va_for_hard, y_va_for_hard, mn_va_h,  # wait: use S2+S3_val? Even better: Val=S2+S5 for Std!
        X_te_std, y_te_std, rids_std, mn_te_std,
        X_te_std_nm, y_te_std_nm, rids_std_nm,
    )
    # 엄격 재계산: Std의 Val은 S2 + S5(S4와 완전 무관!)
    X_va_for_std, y_va_for_std, _, mn_va_s = _featurize(s2_va_pos + s5_hard_neg, gal_os, gal_mn)
    res_std = _eval_split(
        'Standard_CrossOutfit_Strict (Train=S1+S3, Val=S2+S5, Test=S2b+S4)',
        X_va_for_std, y_va_for_std, mn_va_s,
        X_te_std, y_te_std, rids_std, mn_te_std,
        X_te_std_nm, y_te_std_nm, rids_std_nm,
    )

    # 2) 하드 네거티브 시험 (Test: S2b vs S5 동일 검정 반바지+검정 패딩, Val=S2+S4 완전 무관!)
    res_hard = _eval_split(
        'Hard_SimilarPants_Strict (Train=S1+S3, Val=S2+S4, Test=S2b+S5)',
        X_va_for_hard, y_va_for_hard, mn_va_h,
        X_te_hard, y_te_hard, rids_hard, mn_te_hard,
        X_te_hard_nm, y_te_hard_nm, rids_hard_nm,
    )

    # 실물 학습된 외형 가중치를 6특징 IdentityClassifierParams에 반영해 RPi5 배포용 JSON 저장
    w4 = res_hard['logistic_weights']
    params_6 = IdentityClassifierParams(
        mean=(res_hard['scaler_mean'][0], 3.0, res_hard['scaler_mean'][3], 2.0, res_hard['scaler_mean'][2], res_hard['scaler_mean'][1]),
        scale=(max(0.05, res_hard['scaler_scale'][0]), 4.0, max(0.05, res_hard['scaler_scale'][3]), 4.0, max(0.05, res_hard['scaler_scale'][2]), max(0.05, res_hard['scaler_scale'][1])),
        weights=(w4['f1_reid_osnet'], -1.35, min(-0.2, w4['f3_cam_lidar_diff']), -0.30, w4['f5_truncation'], w4['f6_lower_color']),
        bias=res_hard['bias'],
        tau_track=res_hard['models'][3]['operating_point_10x']['val_threshold'],
        tau_reacquire=min(0.95, res_hard['models'][3]['operating_point_10x']['val_threshold'] + 0.08),
    )
    params_6.save(OUT / 'identity_classifier_params_real.json')

    # 발표용 실물 E3 그림 (좌: 표준 vs 하드 ROC 비교, 우: 로지스틱 가중치 + 마스킹 누출 비교)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.2, 5.4))
    colors = ['#9CA3AF', '#F59E0B', '#2563EB', '#059669', '#8B5CF6']
    for i, m in enumerate(res_std['models'][:4]):
        roc = m['roc']
        ax1.plot(roc['fpr'], roc['tpr'], color=colors[i], lw=2.2,
                 label=f"[표준] {m['label']} (AUC={roc['auc']:.3f})")
        op = m['operating_point_10x']
        ax1.scatter([op['fpr']], [op['tpr']], color=colors[i], s=65, edgecolor='black', zorder=6)
    # 하드 네거티브 핵심 2개 점선으로 오버레이 (한계 조건 비교!)
    for m_idx, col, tag in [(0, '#6B7280', '[유사옷] 하의 색만'), (2, '#DC2626', '[유사옷] OSNet-x0.25')]:
        m = res_hard['models'][m_idx]
        ax1.plot(m['roc']['fpr'], m['roc']['tpr'], color=col, lw=2.0, ls='--',
                 label=f"{tag} (AUC={m['roc']['auc']:.3f})")
    ax1.axvline(0.01, color='#DC2626', ls=':', lw=1.2, label='목표 FPR = 1%')
    ax1.set_xlim(-0.01, 0.40)
    ax1.set_ylim(0.0, 1.02)
    ax1.set_xlabel('FPR (다른 사람을 사용자로 오인)', fontsize=10.5)
    ax1.set_ylabel('TPR (사용자를 올바르게 재식별)', fontsize=10.5)
    ax1.set_title('E3-a. 실물 C920 저시점 재식별 ROC (표준 교차의상 vs 유사옷 한계)', fontsize=11, fontweight='bold')
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc='lower right', fontsize=7.8, framealpha=0.93)

    # 오른쪽: 로지스틱 회귀 가중치 막대
    wnames = ['f1 ReID (OSNet)', 'f6 하의 색 (HSV)', 'f5 화면 잘림', 'f3 카메라-라이다 차']
    wvals = [w4['f1_reid_osnet'], w4['f6_lower_color'], w4['f5_truncation'], w4['f3_cam_lidar_diff']]
    bcols = ['#059669' if v >= 0 else '#DC2626' for v in wvals]
    ypos = np.arange(len(wnames))
    ax2.barh(ypos, wvals, color=bcols, alpha=0.88)
    ax2.axvline(0.0, color='#111827', lw=1.0)
    for i, v in enumerate(wvals):
        ax2.text(v + (0.06 if v >= 0 else -0.06), i, f'{v:+.2f}', va='center', ha='left' if v >= 0 else 'right', fontsize=9.5, fontweight='bold')
    ax2.set_yticks(ypos)
    ax2.set_yticklabels(wnames, fontsize=9.5)
    ax2.invert_yaxis()
    ax2.set_xlabel('표준화 로지스틱 회귀 가중치 (실물 학습값)', fontsize=10)
    ax2.set_title('E3-b. 실물 학습 상태 판단 가중치 (세션 완전 분리)', fontsize=11, fontweight='bold')
    ax2.grid(axis='x', alpha=0.25)
    fig.tight_layout()
    fig.savefig(FIGS / 'e3_real_roc_and_weights.png', dpi=180)
    plt.close(fig)

    rep = {'gallery_size_masked': gal_os.size, 'standard_cross_outfit': res_std, 'hard_similar_outfit': res_hard}
    (OUT / 'e3_real_report.json').write_text(json.dumps(rep, indent=2, ensure_ascii=False))
    return rep


# ==============================================================================
# 3. E10 실물 마커 검출 한계각 & 저조도 센서 비교
# ==============================================================================
def run_e10_real(detector: YoloPersonDetector, reid_osnet: OnnxReIDEmbedder) -> dict:
    print('\n=== [E10] 실물 마커 검출 한계각 & 저조도 한계 평가 ===')
    # 3a) 마커 각도 한계: solvePnP로 카메라 광축-마커 법선 각도 theta 추출
    half = 0.15 / 2.0
    obj_pts = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], dtype=np.float64)
    angles_t = []
    det_flags = []
    times = []
    with (SESS / 'e10_marker_angle' / 'records.jsonl').open('r', encoding='utf-8') as f:
        for line in f:
            rec = json.loads(line)
            t = float(rec['t'])
            times.append(t)
            q0 = [q for q in rec.get('aruco_quads', []) if q['id'] == 0]
            if not q0:
                angles_t.append(float('nan'))
                det_flags.append(0)
                continue
            pts = np.asarray(q0[0]['corners'], dtype=np.float64)
            ok, rvec, tvec = cv2.solvePnP(obj_pts, pts, K_MATRIX, DIST_COEFFS, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                angles_t.append(float('nan'))
                det_flags.append(0)
                continue
            R, _ = cv2.Rodrigues(rvec)
            # 마커 법선(z축)과 카메라 광축(z축) 사잇각: cos(theta) = |R[2, 2]|
            theta_deg = math.degrees(math.acos(float(np.clip(abs(R[2, 2]), 0.0, 1.0))))
            angles_t.append(theta_deg)
            det_flags.append(1)

    valid_ang = [a for a in angles_t if math.isfinite(a)]
    max_ang = float(np.max(valid_ang)) if valid_ang else 0.0
    p95_ang = float(np.percentile(valid_ang, 95)) if valid_ang else 0.0
    p99_ang = float(np.percentile(valid_ang, 99)) if valid_ang else 0.0
    print(f"  Marker angle sweep: detected {sum(det_flags)}/{len(det_flags)} frames | P95={p95_ang:.1f}°, P99={p99_ang:.1f}°, Max={max_ang:.1f}°")

    # 그림: 시간축 마커 기울기 각도 + 검출 유실 구간 음영
    fig, ax = plt.subplots(figsize=(9.5, 4.4))
    ax.plot(times, angles_t, 'o-', ms=3.0, lw=1.4, color='#2563EB', label='실측 마커 법선-광축 각도 θ [°]')
    # 미검출 구간 음영
    for i, flg in enumerate(det_flags):
        if flg == 0:
            t_l = times[i] - 0.035
            t_r = times[i] + 0.035
            ax.axvspan(t_l, t_r, color='#FCA5A5', alpha=0.45)
    ax.axvspan(-1, -0.5, color='#FCA5A5', alpha=0.45, label='마커 검출 끊김 구간 (한계각 초과)')
    ax.axhline(p95_ang, color='#DC2626', ls='--', lw=1.4, label=f'실측 검출 상한 P95 = {p95_ang:.1f}° (최대 {max_ang:.1f}°)')
    ax.set_xlim(0, max(times) if times else 25)
    ax.set_ylim(0, 90)
    ax.set_xlabel('시간 [s]', fontsize=10.5)
    ax.set_ylabel('마커 기울기 각도 θ [°]', fontsize=10.5)
    ax.set_title('E10. 15 cm ArUco 마커 실측 검출 한계각 (@ 1.1 m)', fontsize=11.5, fontweight='bold')
    ax.grid(True, alpha=0.25)
    ax.legend(loc='upper right', fontsize=8.8)
    fig.tight_layout()
    fig.savefig(FIGS / 'e10_real_marker_angle.png', dpi=180)
    plt.close(fig)

    # 3b) 저조도 vs 정상 조명 센서별 검출률 비교
    leg_det = LegDetector(LegDetectorConfig())
    def _sensor_rates(sid: str) -> dict:
        n_tot = n_aruco = n_person = n_lidar = 0
        luma = []
        with (SESS / sid / 'records.jsonl').open('r', encoding='utf-8') as f:
            for idx, line in enumerate(f):
                if idx % 2 != 0:
                    continue
                rec = json.loads(line)
                img = cv2.imread(str(SESS / sid / rec['image']))
                if img is None:
                    continue
                n_tot += 1
                luma.append(float(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).mean()))
                if any(q['id'] in (0, 1, 2, 3) for q in rec.get('aruco_quads', [])):
                    n_aruco += 1
                if detector.detect(img):
                    n_person += 1
                scan = rec.get('scan')
                if scan and scan.get('ranges'):
                    rngs = [r if r > 0 else float('nan') for r in scan['ranges']]
                    xy, r_raw, valid = scan_to_base_points(rngs, scan['angle_min'], scan['angle_increment'])
                    cands = leg_det.detect_from_points(xy, r_raw, valid)
                    if any(abs(c.bearing_rad) <= math.radians(40.0) and 0.5 <= c.range_m <= 3.2 for c in cands):
                        n_lidar += 1
        return {
            'frames': n_tot,
            'mean_luma_0_255': round(float(np.mean(luma)), 1),
            'aruco_rate': round(n_aruco / max(1, n_tot), 3),
            'yolo_person_rate': round(n_person / max(1, n_tot), 3),
            'lidar_front_rate': round(n_lidar / max(1, n_tot), 3),
        }

    normal_r = _sensor_rates('e3_s1_user_outfitA_train')
    low_r = _sensor_rates('e10_low_light')
    print(f"  Normal light (luma={normal_r['mean_luma_0_255']}): ArUco={normal_r['aruco_rate']*100:.1f}%, YOLO={normal_r['yolo_person_rate']*100:.1f}%, LiDAR={normal_r['lidar_front_rate']*100:.1f}%")
    print(f"  Low light    (luma={low_r['mean_luma_0_255']}): ArUco={low_r['aruco_rate']*100:.1f}%, YOLO={low_r['yolo_person_rate']*100:.1f}%, LiDAR={low_r['lidar_front_rate']*100:.1f}%")

    rep = {
        'marker_angle': {'frames': len(det_flags), 'detected': sum(det_flags), 'p95_deg': round(p95_ang, 1), 'p99_deg': round(p99_ang, 1), 'max_deg': round(max_ang, 1)},
        'lighting': {'normal': normal_r, 'low_light': low_r},
    }
    (OUT / 'e10_real_report.json').write_text(json.dumps(rep, indent=2, ensure_ascii=False))
    return rep


# ==============================================================================
# 4. E6 실물 넘어짐 vs 앉기/숙이기/정상 보행 평가 (카메라 + 포즈 + 라이다)
# ==============================================================================
def run_e6_real(detector: YoloPersonDetector, pose_det: YoloPersonDetector) -> dict:
    print('\n=== [E6] 실물 연출 넘어짐 vs 앉기/줍기/정상 보행 평가 ===')
    leg_det = LegDetector(LegDetectorConfig())

    def _run_fall_clip(sid: str) -> list[dict]:
        fd = FallDetector(FallConfig(score_threshold=0.55, persist_s=1.0))
        trace = []
        with (SESS / sid / 'records.jsonl').open('r', encoding='utf-8') as f:
            for line in f:
                rec = json.loads(line)
                img = cv2.imread(str(SESS / sid / rec['image']))
                if img is None:
                    continue
                t = float(rec['t'])
                # 포즈+박스 검출
                pdets = pose_det.detect(img)
                bbox = None
                kp = None
                if pdets:
                    d = max(pdets, key=lambda x: (x.x2 - x.x1) * (x.y2 - x.y1) * x.confidence)
                    bbox = (d.x1, d.y1, d.x2, d.y2)
                    kp = d.keypoints_xyc

                # 라이다 다리 + 넓은 저높이 군집(>=0.35m, 전방 0.6~3.0m, |y|<0.9m)
                legs_front = False
                wide_w = 0.0
                scan = rec.get('scan')
                if scan and scan.get('ranges'):
                    rngs = [r if r > 0 else float('nan') for r in scan['ranges']]
                    xy, r_raw, valid = scan_to_base_points(rngs, scan['angle_min'], scan['angle_increment'])
                    legs = leg_det.detect_from_points(xy, r_raw, valid)
                    legs_front = any(0.6 <= lg.x <= 3.0 and abs(lg.y) <= 0.65 for lg in legs)
                    wides = leg_det.detect_wide_clusters(xy, r_raw, valid)
                    front_wides = [w.width_m for w in wides if 0.6 <= w.x <= 3.0 and abs(w.y) <= 0.85]
                    if front_wides:
                        wide_w = max(front_wides)

                state = 'TRACKING_FUSED' if (bbox is not None or legs_front) else 'HOLDING'
                out = fd.update(FallInputs(
                    timestamp_s=t,
                    fusion_state=state,
                    bbox_xyxy=bbox,
                    keypoints_xyc=kp,
                    legs_present_near_target=legs_front,
                    wide_cluster_width_m=wide_w,
                ))
                trace.append({
                    't': t,
                    'score': out.instant_score,
                    'window_mean': out.window_mean_score,
                    'suspected': out.fall_suspected,
                    'cue_cam': out.cue_camera,
                    'cue_lidar': out.cue_lidar,
                    'has_bbox': bbox is not None,
                    'aspect': round((bbox[2]-bbox[0])/max(1.0, bbox[3]-bbox[1]), 2) if bbox else 0.0,
                    'wide_w': round(wide_w, 3),
                })
        return trace

    tr_pos = _run_fall_clip('e6_fall_positive')
    tr_neg = _run_fall_clip('e6_fall_negative')
    tr_walk = _run_fall_clip('e3_s1_user_outfitA_train')

    def _count_events(trace: list[dict]) -> list[tuple[float, float]]:
        evs = []
        in_ev = False
        t0 = 0.0
        for r in trace:
            if r['suspected'] and not in_ev:
                in_ev = True
                t0 = r['t']
            elif not r['suspected'] and in_ev:
                in_ev = False
                evs.append((round(t0, 1), round(r['t'], 1)))
        if in_ev:
            evs.append((round(t0, 1), round(trace[-1]['t'], 1)))
        return evs

    ev_pos = _count_events(tr_pos)
    ev_neg = _count_events(tr_neg)
    ev_walk = _count_events(tr_walk)
    print(f"  Staged Fall clip (50s, 3 falls): detected events={ev_pos}, max_score={max(r['score'] for r in tr_pos):.2f}")
    print(f"  Non-Fall squat/bend clip (40s):  FP events={ev_neg}, max_score={max(r['score'] for r in tr_neg):.2f}")
    print(f"  Normal walking clip (45s):       FP events={ev_walk}, max_score={max(r['score'] for r in tr_walk):.2f}")

    # 시간축 점수 비교 그림 (연출 넘어짐 3회 vs 앉기/숙이기 vs 정상 보행)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.2), sharex=False)
    ax1.plot([r['t'] for r in tr_pos], [r['score'] for r in tr_pos], color='#DC2626', lw=1.6, label='통합 넘어짐 점수 (연출 넘어짐 1.1 / 1.5 / 2.2 m)')
    ax1.plot([r['t'] for r in tr_pos], [r['cue_cam'] for r in tr_pos], color='#3B82F6', lw=1.0, alpha=0.65, ls='--', label='카메라/포즈 단서')
    ax1.plot([r['t'] for r in tr_pos], [r['cue_lidar'] for r in tr_pos], color='#F59E0B', lw=1.0, alpha=0.75, ls=':', label='라이다 누운 몸 단서 (폭≥0.35 m)')
    ax1.axhline(0.55, color='#111827', ls='--', lw=1.1, label='판정 문턱 θ = 0.55 (1초 유지)')
    for s_t, e_t in ev_pos:
        ax1.axvspan(s_t, e_t, color='#FEE2E2', alpha=0.6)
    ax1.set_ylim(-0.02, 1.08)
    ax1.set_ylabel('넘어짐 점수')
    ax1.set_title('E6-a. 실물 연출 넘어짐 (1.1 → 1.5 → 2.2 m) 시간축 감지 응답', fontsize=11, fontweight='bold')
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc='upper right', fontsize=8.2)

    ax2.plot([r['t'] for r in tr_neg], [r['score'] for r in tr_neg], color='#F59E0B', lw=1.5, label='음성: 쪼그려 앉기·물건 줍기·허리 숙이기 (40s)')
    ax2.plot([r['t'] for r in tr_walk], [r['score'] for r in tr_walk], color='#059669', lw=1.4, alpha=0.85, label='음성: 정상 보행·회전 (45s)')
    ax2.axhline(0.55, color='#111827', ls='--', lw=1.1, label='판정 문턱 θ = 0.55')
    ax2.set_ylim(-0.02, 1.08)
    ax2.set_xlabel('시간 [s]')
    ax2.set_ylabel('넘어짐 점수')
    ax2.set_title('E6-b. 음성 행동(앉기·숙이기·정상 보행) 오경보 테스트', fontsize=11, fontweight='bold')
    ax2.grid(True, alpha=0.25)
    ax2.legend(loc='upper right', fontsize=8.5)
    fig.tight_layout()
    fig.savefig(FIGS / 'e6_real_fall_timeline.png', dpi=180)
    plt.close(fig)

    rep = {
        'staged_fall': {'events': ev_pos, 'n_events': len(ev_pos), 'max_score': max(r['score'] for r in tr_pos)},
        'squat_bend_neg': {'events': ev_neg, 'n_events': len(ev_neg), 'max_score': max(r['score'] for r in tr_neg)},
        'normal_walk_neg': {'events': ev_walk, 'n_events': len(ev_walk), 'max_score': max(r['score'] for r in tr_walk)},
    }
    (OUT / 'e6_real_report.json').write_text(json.dumps(rep, indent=2, ensure_ascii=False))
    return rep


def main() -> None:
    det = YoloPersonDetector(MODELS / 'yolo26n_320.onnx', imgsz=320, conf_thresh=0.35)
    pose_det = YoloPersonDetector(MODELS / 'yolo11n-pose_320.onnx', imgsz=320, conf_thresh=0.30, is_pose=True)
    reid_os = OnnxReIDEmbedder(MODELS / 'reid_osnet_x0_25_msmt17.onnx')
    reid_mn = OnnxReIDEmbedder(MODELS / 'reid_mobilenet_v3_small_256x128.onnx')

    run_e2_real()
    run_e3_real(det, reid_os, reid_mn)
    run_e10_real(det, reid_os)
    run_e6_real(det, pose_det)
    print('\n=== ALL REAL-WORLD ANALYSES COMPLETE ===')


if __name__ == '__main__':
    main()
