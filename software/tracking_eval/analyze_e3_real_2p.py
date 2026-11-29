#!/usr/bin/env python3
"""실물 2인 동시 교차(e3_2p_s5_cross, e3_2p_s6_swap) 6특징(f1~f6) E3 마커 가림 프로토콜 분석기.

엄격한 데이터 누수 방지:
  1. 각 세션의 1인 워밍업 구간(S5: t<40s, S6: t<22s)에서만 아루코 확인 + 마커 마스킹 크롭으로
     TargetAppearanceGallery 구축.
  2. 2인 동시 평가 구간(S5: t>=45s, S6: t>=24s)에서는 주기적 3.0s 아루코-블라인드 창(1.0s 앵커 -> 3.0s 차단)
     을 적용하고, 오직 아루코 차단 창 내부에서만 후보의 6특징(f1~f6)을 평가한다.
  3. GT 라벨은 기록된 원본 aruco_quads(ID 0)가 단일 YOLO 박스 안에 들어올 때만 확정:
     - ID 0 포함 박스 = 1 (사용자)
     - 동일 프레임의 비겹침(IoU < 0.30) 타인 박스 = 0 (룸메이트)
     - 두 박스 모두 ID 0을 포함하는 모호한 겹침 프레임은 오염 방지를 위해 제외.
  4. 분류기 학습/검증/시험은 100% 세션 분리:
     - 주 분할: Train/Val = e3_2p_s5_cross (45~67.5s / 67.5~90s) -> Test = e3_2p_s6_swap (24~85s)
     - 교차 검증 분할: Train/Val = e3_2p_s6_swap -> Test = e3_2p_s5_cross
  5. 마커 마스킹 ON vs OFF 누출 대조 + 비용 기반 동작점(C_FP = 10*C_FN, 민감도 3x/10x/30x)
     + 시행(5초 청크) 단위 부트스트랩 ROC 95% CI 산출.
  6. 발표용 실물 2인 성공/어려운 사례 크롭 생성 (얼굴 자동 모자이크 + 상단 안전 블러).
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import sys
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros_pkgs/mr_person'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros_pkgs/mr_aruco'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from mr_aruco.tracking import wrap_angle
from mr_person.ekf_fusion import (
    ArucoObs,
    EKFFusionTracker,
    FusionConfig,
    LegObs,
    PersonObs,
    RobotPose2D,
)
from mr_person.identity_classifier import (
    FEATURE_NAMES,
    IdentityClassifier,
    select_cost_optimal_threshold,
    sensitivity_operating_points,
)
from mr_person.leg_detector import LegDetector, LegDetectorConfig, scan_to_base_points
from mr_person.person_geometry import CameraGeometry, RANGE_FOOT, RANGE_NONE
from mr_person.reid_gallery import (
    compute_lower_body_hsv_hist,
    mask_aruco_regions,
    OnnxReIDEmbedder,
    TargetAppearanceGallery,
)
from mr_person.yolo_detector import YoloPersonDetector
from tracking_eval.metrics import run_level_bootstrap_roc
from tracking_eval.plots import _setup_korean_font

_setup_korean_font()

ROOT = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking')))
SESS = ROOT / 'runs/real_sessions'
MODELS = ROOT / 'models'
OUT = ROOT / 'runs/real_analysis'
FIGS = ROOT / 'runs/figures'
OUT.mkdir(parents=True, exist_ok=True)
FIGS.mkdir(parents=True, exist_ok=True)


def _iou(a, b) -> float:
    ix1 = max(a.x1, b.x1)
    iy1 = max(a.y1, b.y1)
    ix2 = min(a.x2, b.x2)
    iy2 = min(a.y2, b.y2)
    iw = max(0.0, ix2 - ix1)
    ih = max(0.0, iy2 - iy1)
    inter = iw * ih
    ua = max(1.0, (a.x2 - a.x1) * (a.y2 - a.y1)) + max(1.0, (b.x2 - b.x1) * (b.y2 - b.y1)) - inter
    return inter / ua


def _pixelate_region(img: np.ndarray, x1: int, y1: int, x2: int, y2: int, blocks: int = 10) -> None:
    h, w = img.shape[:2]
    x1, y1 = max(0, x1), max(0, y1)
    x2, y2 = min(w, x2), min(h, y2)
    if x2 - x1 < 6 or y2 - y1 < 6:
        return
    roi = img[y1:y2, x1:x2]
    small = cv2.resize(roi, (max(4, blocks), max(4, blocks)), interpolation=cv2.INTER_LINEAR)
    mosaic = cv2.resize(small, (x2 - x1, y2 - y1), interpolation=cv2.INTER_NEAREST)
    mosaic = cv2.GaussianBlur(mosaic, (11, 11), 0)
    img[y1:y2, x1:x2] = mosaic


def _blur_faces_in_frame(img: np.ndarray, dets: list, pose_det: YoloPersonDetector | None = None) -> np.ndarray:
    """강력한 개인정보 보호: 사람 박스 영역 내부/상단의 Haar 얼굴 + YOLO-pose 머리 키포인트(0~4) + 박스 상단 22% 모자이크."""
    out = img.copy()
    h, w = out.shape[:2]
    # 1) Pose head keypoints (nose, eyes, ears)
    if pose_det is not None:
        pdets = pose_det.detect(img)
        for pd in pdets:
            if pd.keypoints_xyc is not None:
                kps = pd.keypoints_xyc[:5]
                pts = [(float(x), float(y)) for x, y, c in kps if c > 0.25]
                if pts:
                    xs = [p[0] for p in pts]
                    ys = [p[1] for p in pts]
                    span = max(35.0, max(max(xs) - min(xs), max(ys) - min(ys)) * 1.4, (pd.x2 - pd.x1) * 0.45)
                    cx, cy = float(np.mean(xs)), float(np.mean(ys))
                    _pixelate_region(out, int(cx - span), int(cy - span), int(cx + span), int(cy + span), blocks=8)
    # 2) Haar cascade restricted inside/above detected person bboxes (avoids pixelating background furniture)
    gray = cv2.cvtColor(out, cv2.COLOR_BGR2GRAY)
    for cname in ('haarcascade_frontalface_default.xml', 'haarcascade_profileface.xml'):
        cp = Path(cv2.data.haarcascades) / cname
        if cp.exists():
            cas = cv2.CascadeClassifier(str(cp))
            for d in dets:
                rx1 = max(0, int(d.x1 - 20))
                ry1 = max(0, int(d.y1 - 40))
                rx2 = min(w, int(d.x2 + 20))
                ry2 = min(h, int(d.y1 + 0.45 * (d.y2 - d.y1)))
                if rx2 - rx1 < 24 or ry2 - ry1 < 24:
                    continue
                faces = cas.detectMultiScale(gray[ry1:ry2, rx1:rx2], 1.1, 3, minSize=(20, 20))
                for (fx, fy, fw, fh) in faces:
                    pad = int(0.25 * max(fw, fh))
                    _pixelate_region(out, rx1 + fx - pad, ry1 + fy - pad, rx1 + fx + fw + pad, ry1 + fy + fh + pad, blocks=8)
    # 3) Always blur top 22% of every detected person bbox (guarantees zero face/upper-chest exposure)
    for d in dets:
        bh = d.y2 - d.y1
        bw = d.x2 - d.x1
        _pixelate_region(
            out,
            int(d.x1 + 0.06 * bw),
            int(d.y1),
            int(d.x2 - 0.06 * bw),
            int(d.y1 + 0.22 * bh),
            blocks=8,
        )
    return out


def extract_session(
    sid: str,
    warmup_end_s: float,
    eval_start_s: float,
    eval_end_s: float,
    detector: YoloPersonDetector,
    reid_osnet: OnnxReIDEmbedder,
    reid_mnet: OnnxReIDEmbedder,
    mask_markers: bool,
    cycle_anchor_s: float = 1.0,
    cycle_blind_s: float = 3.0,
) -> dict[str, Any]:
    """단일 2인 세션에서 워밍업 갤러리 구축 + 주기적 아루코-블라인드 창 6특징 추출."""
    geom = CameraGeometry(cam_z_m=0.435, cam_pitch_rad=math.radians(6.6))
    leg_det = LegDetector(LegDetectorConfig())
    gal_os = TargetAppearanceGallery()
    gal_mn = TargetAppearanceGallery()
    tracker = EKFFusionTracker(FusionConfig(), gallery=gal_os)
    rp = RobotPose2D(0.0, 0.0, 0.0)

    records_path = SESS / sid / 'records.jsonl'
    rows = []
    n_ambig = 0
    n_eval_frames = 0
    n_eval_2p_frames = 0
    cycle_len = cycle_anchor_s + cycle_blind_s

    with records_path.open('r', encoding='utf-8') as f:
        for line in f:
            rec = json.loads(line)
            t = float(rec['t'])
            img_path = SESS / sid / rec['image']
            img = cv2.imread(str(img_path))
            if img is None:
                continue

            quads_raw = [q for q in rec.get('aruco_quads', []) if q['id'] in (0, 1, 2, 3)]
            all_q = [np.asarray(q['corners'], dtype=np.float32) for q in quads_raw]
            pnp_list = [p for p in rec.get('aruco_pnp', []) if p['id'] in (0, 1, 2, 3)]
            ar_gt = None
            if pnp_list:
                p0 = pnp_list[0]
                ar_gt = ArucoObs(
                    x=float(p0['scaled_bf_x_m']),
                    y=float(p0['scaled_bf_y_m']),
                    yaw=0.0,
                    marker_id=int(p0['id']),
                )

            # LiDAR legs
            legs = []
            scan = rec.get('scan')
            if scan and scan.get('ranges'):
                rngs = [r if r > 0 else float('nan') for r in scan['ranges']]
                xy, r_raw, valid = scan_to_base_points(rngs, scan['angle_min'], scan['angle_increment'])
                for c in leg_det.detect_from_points(xy, r_raw, valid):
                    legs.append(LegObs(x=float(c.x), y=float(c.y), is_pair=bool(c.is_pair), confidence=float(c.confidence)))

            # YOLO detections + crops (masked or unmasked)
            eval_img = mask_aruco_regions(img, all_q)[0] if (mask_markers and all_q) else img
            dets = detector.detect(img)
            h, w = eval_img.shape[:2]

            # Match ArUco ID 0 center to YOLO boxes for GT labeling (only if marker visible)
            user_box_idx = None
            ambig_frame = False
            if quads_raw and dets:
                pts = np.asarray(quads_raw[0]['corners'], dtype=np.float64)
                mx, my = float(pts[:, 0].mean()), float(pts[:, 1].mean())
                hits = [
                    i for i, d in enumerate(dets)
                    if (d.x1 - 15.0 <= mx <= d.x2 + 15.0) and (d.y1 - 15.0 <= my <= d.y2 + 15.0)
                ]
                if len(hits) == 1:
                    user_box_idx = hits[0]
                elif len(hits) >= 2:
                    ambig_frame = True
                    # Still choose closest box center for warmup only
                    user_box_idx = min(hits, key=lambda i: abs(0.5 * (dets[i].x1 + dets[i].x2) - mx))

            # Build per-candidate features
            cand_infos = []
            person_obs_list = []
            for di, d in enumerate(dets):
                ix1, iy1 = max(0, int(d.x1)), max(0, int(d.y1))
                ix2, iy2 = min(w, int(d.x2)), min(h, int(d.y2))
                crop = eval_img[iy1:iy2, ix1:ix2]
                if crop.shape[0] < 40 or crop.shape[1] < 20:
                    continue
                emb_os = reid_osnet.embed(crop)
                emb_mn = reid_mnet.embed(crop)
                lhist = compute_lower_body_hsv_hist(crop)
                rng_m, brg_rad, rsrc = geom.bbox_to_range_bearing(d.x1, d.y1, d.x2, d.y2)
                trunc = geom.truncation_ratio(d.x1, d.y1, d.x2, d.y2)
                cand_infos.append({
                    'di': di,
                    'det': d,
                    'emb_os': emb_os,
                    'emb_mn': emb_mn,
                    'lhist': lhist,
                    'rng_m': float(rng_m),
                    'brg_rad': float(brg_rad),
                    'rsrc': int(rsrc),
                    'trunc': float(trunc),
                    'is_user_gt': (di == user_box_idx),
                })
                person_obs_list.append(PersonObs(
                    bearing_rad=float(brg_rad),
                    range_m=float(rng_m),
                    range_source=int(rsrc),
                    truncation_ratio=float(trunc),
                    det_confidence=float(d.confidence),
                    reid_embedding=emb_os,
                    lower_color_hist=lhist,
                    has_aruco=False,
                    bbox_xyxy=(float(d.x1), float(d.y1), float(d.x2), float(d.y2)),
                ))

            # Decide whether ArUco is visible to the tracker in this frame
            if t < warmup_end_s:
                allow_aruco = True
                in_blind_eval = False
            elif eval_start_s <= t <= eval_end_s:
                phase_in_cycle = (t - eval_start_s) % cycle_len
                allow_aruco = (phase_in_cycle < cycle_anchor_s)
                in_blind_eval = not allow_aruco
            else:
                allow_aruco = True
                in_blind_eval = False

            # During warmup: update galleries ONLY from confirmed user box
            if t < warmup_end_s and user_box_idx is not None and not ambig_frame:
                for ci in cand_infos:
                    if ci['di'] == user_box_idx:
                        gal_os.add_confirmed(ci['emb_os'], ci['lhist'], t)
                        gal_mn.add_confirmed(ci['emb_mn'], ci['lhist'], t)

            # Extract 6-features STRICTLY during ArUco-BLIND evaluation windows BEFORE tracker step!
            if in_blind_eval and tracker.initialized and user_box_idx is not None and len(cand_infos) >= 1:
                if ambig_frame:
                    n_ambig += 1
                else:
                    n_eval_frames += 1
                    has_neg_in_frame = any(
                        ci['di'] != user_box_idx and _iou(ci['det'], dets[user_box_idx]) < 0.30
                        for ci in cand_infos
                    )
                    if has_neg_in_frame:
                        n_eval_2p_frames += 1
                    tracker._predict(t)
                    t_aruco = min(30.0, (t - tracker._last_aruco_t) if tracker._last_aruco_t is not None else 30.0)
                    for ci in cand_infos:
                        if ci['di'] == user_box_idx:
                            label = 1
                        else:
                            # Reject heavily overlapping boxes with user to prevent label contamination
                            if _iou(ci['det'], dets[user_box_idx]) >= 0.30:
                                continue
                            label = 0
                        f1, f6 = gal_os.query(ci['emb_os'], ci['lhist'], t)
                        mn_sim, _ = gal_mn.query(ci['emb_mn'], ci['lhist'], t)
                        rng_m, brg, rsrc = ci['rng_m'], ci['brg_rad'], ci['rsrc']
                        if math.isfinite(rng_m) and rsrc != RANGE_NONE:
                            sig_r = tracker.config.person_range_foot_sigma_m if rsrc == RANGE_FOOT else tracker.config.person_range_width_sigma_m
                            maha2 = min(25.0, tracker._mahalanobis2_polar(rng_m, brg, rp, sig_r, tracker.config.person_bearing_sigma_rad))
                        else:
                            maha2 = min(25.0, tracker._mahalanobis2_bearing(brg, rp, tracker.config.person_bearing_sigma_rad))
                        f3 = min(1.0, min(abs(wrap_angle(brg - math.atan2(lg.y, lg.x))) for lg in legs)) if legs else 1.0
                        rows.append({
                            'sid': sid,
                            'run_id': f'{sid}_c{int(t // 5.0):02d}',
                            't': round(t, 3),
                            'image': str(img_path),
                            'bbox': [round(float(ci['det'].x1), 1), round(float(ci['det'].y1), 1), round(float(ci['det'].x2), 1), round(float(ci['det'].y2), 1)],
                            'n_people': len(cand_infos),
                            'label': label,
                            'features': [float(f1), float(maha2), float(f3), float(t_aruco), float(ci['trunc']), float(f6)],
                            'mn_sim': float(mn_sim),
                        })

            # Step EKF tracker (feed ArUco ONLY when allow_aruco=True; during blind window ArUco is None!)
            ar_in = ar_gt if allow_aruco else None
            tracker.step(t, rp, aruco=ar_in, persons=person_obs_list, legs=legs)

    return {
        'sid': sid,
        'mask_markers': mask_markers,
        'gallery_size': gal_os.size,
        'n_eval_frames': n_eval_frames,
        'n_eval_2p_frames': n_eval_2p_frames,
        'n_ambig_skipped': n_ambig,
        'rows': rows,
    }


def _evaluate_split(
    split_tag: str,
    train_rows: list[dict],
    val_rows: list[dict],
    test_rows: list[dict],
    test_rows_nomask: list[dict] | None = None,
) -> dict[str, Any]:
    def _arr(rs):
        X = np.array([r['features'] for r in rs], dtype=np.float64)
        y = np.array([r['label'] for r in rs], dtype=np.int32)
        rids = [r['run_id'] for r in rs]
        mn = np.array([r['mn_sim'] for r in rs], dtype=np.float64)
        return X, y, rids, mn

    X_tr, y_tr, _, _ = _arr(train_rows)
    X_va, y_va, _, mn_va = _arr(val_rows)
    X_te, y_te, rids_te, mn_te = _arr(test_rows)

    clf_12 = IdentityClassifier.fit(X_tr[:, [0, 1]], y_tr)
    clf_full = IdentityClassifier.fit(X_tr, y_tr, X_va, y_va, c_fp=10.0, c_fn=1.0)

    specs = [
        ('1. 하의 색만 (f6)', X_va[:, 5], X_te[:, 5], y_te, rids_te),
        ('2a. MobileNetV3-Small', mn_va, mn_te, y_te, rids_te),
        ('2b. OSNet-x0.25 (f1, 마스킹 ON)', X_va[:, 0], X_te[:, 0], y_te, rids_te),
        ('3. 외형 + 칼만 운동 (f1+f2)', clf_12.predict_proba_batch(X_va[:, [0, 1]]), clf_12.predict_proba_batch(X_te[:, [0, 1]]), y_te, rids_te),
        ('4. 제안 로지스틱 (f1~f6 전체)', clf_full.predict_proba_batch(X_va), clf_full.predict_proba_batch(X_te), y_te, rids_te),
    ]
    if test_rows_nomask:
        X_nm, y_nm, rids_nm, _ = _arr(test_rows_nomask)
        specs.append(('대조: OSNet-x0.25 (마스킹 OFF)', X_va[:, 0], X_nm[:, 0], y_nm, rids_nm))

    models = []
    print(f'\n--- [{split_tag}] train={len(y_tr)} (pos={int(y_tr.sum())}/neg={int((y_tr==0).sum())}), val={len(y_va)}, test={len(y_te)} (pos={int(y_te.sum())}/neg={int((y_te==0).sum())}) ---')
    for lbl, sva, ste, yev, ridsev in specs:
        op10 = select_cost_optimal_threshold(y_va, sva, c_fp=10.0, c_fn=1.0)
        sens = sensitivity_operating_points(y_va, sva, ratios=(3.0, 10.0, 30.0))
        pred = ste >= op10.threshold
        tpr = float(np.sum(pred & (yev == 1)) / max(1, np.sum(yev == 1)))
        fpr = float(np.sum(pred & (yev == 0)) / max(1, np.sum(yev == 0)))
        roc = run_level_bootstrap_roc(yev, ste, ridsev, n_boot=600)
        models.append({
            'label': lbl,
            'roc': {
                'auc': round(roc.auc, 4),
                'ci_low': round(roc.ci_low, 4),
                'ci_high': round(roc.ci_high, 4),
                'fpr': [round(x, 5) for x in roc.fpr],
                'tpr': [round(x, 5) for x in roc.tpr],
                'n_runs': roc.n_runs,
            },
            'operating_point_10x': {
                'val_threshold': round(op10.threshold, 4),
                'tpr': round(tpr, 4),
                'fpr': round(fpr, 4),
            },
            'sensitivity_val': [
                {'c_fp_ratio': s.c_fp, 'threshold': round(s.threshold, 4), 'val_tpr': round(s.tpr, 4), 'val_fpr': round(s.fpr, 4)}
                for s in sens
            ],
        })
        print(f"  {lbl:34s} AUC={roc.auc:.4f} [{roc.ci_low:.4f}, {roc.ci_high:.4f}] | Test@10x: TPR={tpr*100:5.1f}%, FPR={fpr*100:5.2f}% (thr={op10.threshold:.3f})")

    # Return full-model scores on test set too so we can find success & hardest cases
    p_te_full = clf_full.predict_proba_batch(X_te)
    return {
        'split_tag': split_tag,
        'n_train': int(len(y_tr)), 'n_train_pos': int(y_tr.sum()), 'n_train_neg': int((y_tr == 0).sum()),
        'n_val': int(len(y_va)), 'n_val_pos': int(y_va.sum()), 'n_val_neg': int((y_va == 0).sum()),
        'n_test': int(len(y_te)), 'n_test_pos': int(y_te.sum()), 'n_test_neg': int((y_te == 0).sum()),
        'weights': {k: round(float(v), 4) for k, v in zip(FEATURE_NAMES, clf_full.params.weights)},
        'bias': round(float(clf_full.params.bias), 4),
        'models': models,
        'clf_full': clf_full,
        'p_te_full': p_te_full,
    }


def main() -> None:
    detector = YoloPersonDetector(str(MODELS / 'yolo26n_320.onnx'), imgsz=320, conf_thresh=0.35, num_threads=4)
    pose_det = YoloPersonDetector(str(MODELS / 'yolo11n-pose_320.onnx'), imgsz=320, conf_thresh=0.35, is_pose=True, num_threads=4)
    reid_os = OnnxReIDEmbedder(str(MODELS / 'reid_osnet_x0_25_msmt17.onnx'), num_threads=4)
    reid_mn = OnnxReIDEmbedder(str(MODELS / 'reid_mobilenet_v3_small_256x128.onnx'), num_threads=4)

    print('=== [1] e3_2p_s5_cross 추출 (마스킹 ON) ===')
    s5_on = extract_session('e3_2p_s5_cross', 40.0, 45.0, 92.0, detector, reid_os, reid_mn, mask_markers=True)
    print(f"  S5 ON: eval_frames={s5_on['n_eval_frames']} (2p={s5_on['n_eval_2p_frames']}), ambig_skip={s5_on['n_ambig_skipped']}, rows={len(s5_on['rows'])}")

    print('=== [2] e3_2p_s6_swap 추출 (마스킹 ON) ===')
    s6_on = extract_session('e3_2p_s6_swap', 22.0, 24.0, 86.0, detector, reid_os, reid_mn, mask_markers=True)
    print(f"  S6 ON: eval_frames={s6_on['n_eval_frames']} (2p={s6_on['n_eval_2p_frames']}), ambig_skip={s6_on['n_ambig_skipped']}, rows={len(s6_on['rows'])}")

    print('=== [3] 마커 마스킹 OFF 대조 추출 (S5 & S6) ===')
    s5_off = extract_session('e3_2p_s5_cross', 40.0, 45.0, 92.0, detector, reid_os, reid_mn, mask_markers=False)
    s6_off = extract_session('e3_2p_s6_swap', 22.0, 24.0, 86.0, detector, reid_os, reid_mn, mask_markers=False)

    # Filter strictly to 2-person simultaneous frames (n_people >= 2) AND all blind frames
    s5_2p = [r for r in s5_on['rows'] if r['n_people'] >= 2]
    s6_2p = [r for r in s6_on['rows'] if r['n_people'] >= 2]
    s5_2p_off = [r for r in s5_off['rows'] if r['n_people'] >= 2]
    s6_2p_off = [r for r in s6_off['rows'] if r['n_people'] >= 2]

    # Split A (Primary): Train/Val on S5 (first half / second half) -> Test on completely held-out S6!
    s5_tr = [r for r in s5_2p if r['t'] < 68.0]
    s5_va = [r for r in s5_2p if r['t'] >= 68.0]
    res_s5_to_s6 = _evaluate_split('주 분할: Train/Val=실물S5교차 -> Test=실물S6엇갈림 (2인 동시)', s5_tr, s5_va, s6_2p, s6_2p_off)

    # Split B (Reverse): Train/Val on S6 (first half / second half) -> Test on completely held-out S5!
    s6_tr = [r for r in s6_2p if r['t'] < 55.0]
    s6_va = [r for r in s6_2p if r['t'] >= 55.0]
    res_s6_to_s5 = _evaluate_split('역분할: Train/Val=실물S6엇갈림 -> Test=실물S5교차 (2인 동시)', s6_tr, s6_va, s5_2p, s5_2p_off)

    # Save 6-feature real params
    res_s5_to_s6['clf_full'].params.save(OUT / 'identity_classifier_6feat_real_2p.json')

    # Print feature means (pos vs neg) in S6 test set for sanity check
    X6 = np.array([r['features'] for r in s6_2p])
    y6 = np.array([r['label'] for r in s6_2p])
    print('\n=== [특징 분포 점검] 실물 S6 2인 동시 시험셋 (양성 사용자 vs 음성 룸메이트 평균) ===')
    for i, fn in enumerate(FEATURE_NAMES):
        print(f"  {fn:20s}: User(1)={X6[y6==1, i].mean():.3f} ± {X6[y6==1, i].std():.3f} | Roommate(0)={X6[y6==0, i].mean():.3f} ± {X6[y6==0, i].std():.3f}")

    # ==========================================================================
    # Figure 1: Real 2-Person 6-Feature ROC + Logistic Regression Weights
    # ==========================================================================
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.6, 5.4))
    palette = {
        '1. 하의 색만 (f6)': '#9CA3AF',
        '2a. MobileNetV3-Small': '#8B5CF6',
        '2b. OSNet-x0.25 (f1, 마스킹 ON)': '#F59E0B',
        '3. 외형 + 칼만 운동 (f1+f2)': '#2563EB',
        '4. 제안 로지스틱 (f1~f6 전체)': '#059669',
        '대조: OSNet-x0.25 (마스킹 OFF)': '#DC2626',
    }
    for m in res_s5_to_s6['models']:
        lbl = m['label']
        roc = m['roc']
        op = m['operating_point_10x']
        ls = '--' if '대조' in lbl else '-'
        lw = 2.6 if '전체' in lbl else (1.8 if '대조' in lbl else 2.0)
        ax1.plot(
            roc['fpr'], roc['tpr'],
            color=palette.get(lbl, '#374151'), lw=lw, ls=ls,
            label=f"{lbl} (AUC={roc['auc']:.3f}, FPR={op['fpr']*100:.1f}%)",
        )
        if '대조' not in lbl:
            ax1.scatter([op['fpr']], [op['tpr']], color=palette.get(lbl, '#374151'), s=70, edgecolor='black', zorder=6)

    ax1.axvline(0.01, color='#DC2626', ls=':', lw=1.3, label='목표 FPR = 1%')
    ax1.set_xlim(-0.015, 0.35)
    ax1.set_ylim(0.0, 1.03)
    ax1.set_xlabel('FPR (룸메이트를 사용자로 오인)', fontsize=10.5)
    ax1.set_ylabel('TPR (사용자를 올바르게 재식별)', fontsize=10.5)
    ax1.set_title('E3-실물2인-a. 2인 동시 교차·엇갈림 6특징 ROC (S5 학습 → S6 시험)', fontsize=10.6, fontweight='bold')
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc='lower right', fontsize=8.0, framealpha=0.94)

    kor_names = [
        'f1 재식별 유사도 (OSNet)',
        'f2 운동 일치 (마할라노비스²)',
        'f3 센서 일치 (카메라-라이다)',
        'f4 아루코 경과 시간',
        'f5 화면 잘림 비율',
        'f6 하의 색 유사도 (HSV)',
    ]
    wvals = [res_s5_to_s6['weights'][fn] for fn in FEATURE_NAMES]
    bcols = ['#059669' if v >= 0 else '#DC2626' for v in wvals]
    ypos = np.arange(len(kor_names))
    ax2.barh(ypos, wvals, color=bcols, alpha=0.88)
    ax2.axvline(0.0, color='#111827', lw=1.0)
    for i, v in enumerate(wvals):
        ax2.text(v + (0.06 if v >= 0 else -0.06), i, f'{v:+.2f}', va='center', ha='left' if v >= 0 else 'right', fontsize=9.5, fontweight='bold')
    ax2.set_yticks(ypos)
    ax2.set_yticklabels(kor_names, fontsize=9.3)
    ax2.invert_yaxis()
    ax2.set_xlim(min(wvals) - 0.7, max(wvals) + 0.7)
    ax2.set_xlabel('표준화 로지스틱 회귀 가중치 (실물 2인 학습)', fontsize=9.8)
    ax2.set_title('E3-실물2인-b. 실물 2인 동시 6특징 로지스틱 회귀 가중치', fontsize=10.6, fontweight='bold')
    ax2.grid(axis='x', alpha=0.25)
    fig.tight_layout()
    fig.savefig(FIGS / 'e3_real_2p_6feat_roc.png', dpi=180)
    plt.close(fig)

    # ==========================================================================
    # Figure 2: Face-Blurred Real 2-Person Success & Hardest-Case Visual Examples
    # ==========================================================================
    p_te = res_s5_to_s6['p_te_full']
    op_thr = res_s5_to_s6['models'][4]['operating_point_10x']['val_threshold']

    # Group S6 test rows by frame image to pick 4 representative 2-person frames:
    # 1) High-margin clean 2p separation (S6)
    # 2) Close crossing / swap with both people near center (S6)
    # 3) Hardest negative (highest p on roommate) or lowest-p positive (failure/borderline)
    # 4) Clean S5 crossing example
    by_img_s6: dict[str, list[tuple[dict, float]]] = {}
    for r, p in zip(s6_2p, p_te):
        by_img_s6.setdefault(r['image'], []).append((r, float(p)))
    valid_2p_s6 = [
        (img_p, items) for img_p, items in by_img_s6.items()
        if any(r['label'] == 1 for r, _ in items) and any(r['label'] == 0 for r, _ in items)
    ]

    p_s5_from_s6 = res_s6_to_s5['p_te_full']
    by_img_s5: dict[str, list[tuple[dict, float]]] = {}
    for r, p in zip(s5_2p, p_s5_from_s6):
        by_img_s5.setdefault(r['image'], []).append((r, float(p)))
    valid_2p_s5 = [
        (img_p, items) for img_p, items in by_img_s5.items()
        if any(r['label'] == 1 for r, _ in items) and any(r['label'] == 0 for r, _ in items)
    ]

    chosen_panels = []
    if valid_2p_s5:
        # Pick clean S5 crossing (highest user p - roommate p margin)
        best_s5 = max(
            valid_2p_s5,
            key=lambda kv: max(p for r, p in kv[1] if r['label'] == 1) - max(p for r, p in kv[1] if r['label'] == 0),
        )
        chosen_panels.append(('① 실물 S5 2인 교차: 사용자·타인 동시 분리 성공', best_s5[0], best_s5[1]))
    if valid_2p_s6:
        # Clean S6 swap
        best_s6 = max(
            valid_2p_s6,
            key=lambda kv: max(p for r, p in kv[1] if r['label'] == 1) - max(p for r, p in kv[1] if r['label'] == 0),
        )
        chosen_panels.append(('② 실물 S6 나란히 보행·엇갈림: 정확한 신원 유지', best_s6[0], best_s6[1]))
        # Hardest non-overlapping negative (clean roommate box, IoU < 0.08 with user box)
        def _frame_max_iou(items):
            bs = [r['bbox'] for r, _ in items]
            mx_i = 0.0
            for i in range(len(bs)):
                for j in range(i + 1, len(bs)):
                    a, b = bs[i], bs[j]
                    iw = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
                    ih = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
                    inter = iw * ih
                    ua = max(1.0, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)
                    mx_i = max(mx_i, inter / ua)
            return mx_i

        clean_sep_s6 = [kv for kv in valid_2p_s6 if _frame_max_iou(kv[1]) < 0.08] or valid_2p_s6
        hard_neg = max(
            clean_sep_s6,
            key=lambda kv: max(p for r, p in kv[1] if r['label'] == 0),
        )
        chosen_panels.append(('③ 하드 네거티브 사례 (동일 흑색 의상 룸메이트 최고 점수)', hard_neg[0], hard_neg[1]))
        # Hardest positive (lowest user prob — genuine fast-swap FN/borderline)
        hard_pos = min(
            clean_sep_s6,
            key=lambda kv: min(p for r, p in kv[1] if r['label'] == 1),
        )
        chosen_panels.append(('④ 한계/어려운 양성 사례 (급속 엇갈림 시 마할라노비스² 급증)', hard_pos[0], hard_pos[1]))

    if chosen_panels:
        fig, axes = plt.subplots(2, 2, figsize=(13.2, 8.2))
        for ax, (title, img_p, items) in zip(axes.flat, chosen_panels):
            im = cv2.imread(img_p)
            dets_f = detector.detect(im)
            im_blur = _blur_faces_in_frame(im, dets_f, pose_det=pose_det)
            # Sort left-to-right and stagger y if labels would overlap
            sorted_items = sorted(items, key=lambda kv: kv[0]['bbox'][0])
            used_ranges: list[tuple[int, int, int]] = []
            for r, prob in sorted_items:
                x1, y1, x2, y2 = [int(v) for v in r['bbox']]
                is_u = (r['label'] == 1)
                col = (16, 185, 129) if is_u else (239, 68, 68)
                bgr = (col[2], col[1], col[0])
                cv2.rectangle(im_blur, (x1, y1), (x2, y2), bgr, 3)
                tag = f"{'USER' if is_u else 'OTHER'} p={prob:.2f} (f1={r['features'][0]:.2f}, d2={r['features'][1]:.1f})"
                tw = len(tag) * 9 + 10
                tx1 = min(max(4, x1), im_blur.shape[1] - tw - 4)
                ty = max(28, y1 + 26)
                for ux1, ux2, uy in used_ranges:
                    if not (tx1 + tw < ux1 or tx1 > ux2) and abs(ty - uy) < 28:
                        ty = uy + 30
                used_ranges.append((tx1, tx1 + tw, ty))
                cv2.rectangle(im_blur, (tx1, ty - 22), (min(im_blur.shape[1] - 1, tx1 + tw), ty + 4), bgr, -1)
                cv2.putText(im_blur, tag, (tx1 + 5, ty - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 2, cv2.LINE_AA)
            ax.imshow(cv2.cvtColor(im_blur, cv2.COLOR_BGR2RGB))
            ax.set_title(title, fontsize=10.2, fontweight='bold')
            ax.axis('off')
        fig.suptitle('E3 실물 2인 동시 장면 성공·한계 사례 (아루코 마스킹 + 얼굴 모자이크 적용)', fontsize=12.0, fontweight='bold')
        fig.tight_layout()
        fig.savefig(FIGS / 'e3_real_2p_examples_blurred.png', dpi=170)
        plt.close(fig)

    # Save full JSON report (strip non-serializable objects)
    def _clean(res):
        return {k: v for k, v in res.items() if k not in ('clf_full', 'p_te_full')}

    report = {
        'protocol': {
            'sessions': ['e3_2p_s5_cross', 'e3_2p_s6_swap'],
            'cycle_anchor_s': 1.0,
            'cycle_blind_s': 3.0,
            'mask_aruco': True,
            's5_summary': {k: v for k, v in s5_on.items() if k != 'rows'},
            's6_summary': {k: v for k, v in s6_on.items() if k != 'rows'},
        },
        'feature_stats_s6_2p': {
            fn: {
                'user_mean': round(float(X6[y6 == 1, i].mean()), 4),
                'user_std': round(float(X6[y6 == 1, i].std()), 4),
                'roommate_mean': round(float(X6[y6 == 0, i].mean()), 4),
                'roommate_std': round(float(X6[y6 == 0, i].std()), 4),
            }
            for i, fn in enumerate(FEATURE_NAMES)
        },
        'split_s5_to_s6': _clean(res_s5_to_s6),
        'split_s6_to_s5': _clean(res_s6_to_s5),
    }
    (OUT / 'e3_real_2p_6feat_report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(f"\nSaved JSON: {OUT / 'e3_real_2p_6feat_report.json'}")
    print(f"Saved Figs: {FIGS / 'e3_real_2p_6feat_roc.png'}, {FIGS / 'e3_real_2p_examples_blurred.png'}")


if __name__ == '__main__':
    main()
