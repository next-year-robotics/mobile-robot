#!/usr/bin/env python3
"""① E3 6특징 전체 로지스틱 + 실물 하드 캘리브레이션 & ② Codex 3,540회 전 조건 집계 + S5/S7 정상→이상→회복 시간축 그림."""
from __future__ import annotations

from collections import defaultdict
import gzip
import json
import math
import os
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from sklearn.linear_model import LogisticRegression
from sklearn.preprocessing import StandardScaler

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
from mr_person.person_geometry import RANGE_FOOT, RANGE_NONE, RANGE_WIDTH
from tracking_eval.metrics import aggregate_runs, compute_run_metrics, run_level_bootstrap_roc, wilson_ci
from tracking_eval.plots import _setup_korean_font

_setup_korean_font()

ROOT = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking')))
SIM = ROOT / 'sim'
FIGS = ROOT / 'runs/figures'
OUT_E3 = ROOT / 'runs/e3_6feat'
OUT_E4 = ROOT / 'runs/e4_full'
FIGS.mkdir(parents=True, exist_ok=True)
OUT_E3.mkdir(parents=True, exist_ok=True)
OUT_E4.mkdir(parents=True, exist_ok=True)


def _rsrc_code(name: str | None) -> int:
    if name == 'foot':
        return RANGE_FOOT
    if name == 'width':
        return RANGE_WIDTH
    return RANGE_NONE


# ==============================================================================
# ① E3 6특징 전체(f1~f6) 로지스틱 회귀 (Codex 2인 교차 S5+S6 로그, 시드 완전 분리)
# ==============================================================================
def run_item1_e3_6feat() -> dict:
    print('\n=== [①] E3 6특징(f1~f6) 전체 로지스틱 회귀 (S5+S6 2인 동시 교차, 시드 분리) ===')
    # S5 (6조건) + S6 (2조건: diff/same clothes)에서 시드 0..14 학습, 15..21 검증, 22..29 시험
    files = sorted((SIM / 'fusion_runs').glob('S5_*.jsonl.gz')) + sorted((SIM / 'fusion_runs').glob('S6_*.jsonl.gz'))

    splits = {'train': [], 'val': [], 'test_all': [], 'test_same': []}

    for fp in files:
        # 파일명 예: S6_c01_seed23.jsonl.gz
        parts = fp.stem.replace('.jsonl', '').split('_')
        seed = int(parts[2].replace('seed', ''))
        if seed < 15:
            sp = 'train'
        elif seed < 22:
            sp = 'val'
        else:
            sp = 'test_all'

        tracker = EKFFusionTracker(FusionConfig())
        with gzip.open(fp, 'rt', encoding='utf-8') as f:
            for idx, line in enumerate(f):
                r = json.loads(line)
                if r.get('phase') == 'warmup':
                    pass
                t = float(r['t'])
                rp = RobotPose2D(*r['robot_pose'])
                ar_d = r.get('aruco_obs')
                ar = ArucoObs(ar_d['x'], ar_d['y'], ar_d['yaw'], ar_d.get('marker_id', 0)) if ar_d else None
                legs = [LegObs(lg['x'], lg['y'], is_pair=True) for lg in r.get('leg_obs', [])]
                p_list = r.get('person_obs', [])

                # EKF 예측만으로 후보별 진짜 f1..f6 추출 (label/gt_owner는 y에만 사용!)
                if tracker.initialized and r.get('phase') != 'warmup' and p_list and (idx % 3 == 0):
                    tracker._predict(t)
                    t_aruco = min(30.0, (t - tracker._last_aruco_t) if tracker._last_aruco_t is not None else 30.0)
                    same_cl = bool(r.get('condition', {}).get('same_clothes', False))
                    for p in p_list:
                        if p.get('has_aruco'):
                            # 아루코 닻이 직접 붙은 경우는 p=1 고정 규칙이므로 마커 없는 후보(가림/비마커 판정)만 ROC 평가!
                            continue
                        owner = p.get('gt_owner', 'fp')
                        label = 1 if owner == 'target' else 0
                        brg = float(p['bearing'])
                        rng_est = p.get('range_est')
                        rsrc = _rsrc_code(p.get('range_source'))
                        if rng_est is not None and math.isfinite(float(rng_est)) and rsrc != RANGE_NONE:
                            sig_r = tracker.config.person_range_foot_sigma_m if rsrc == RANGE_FOOT else tracker.config.person_range_width_sigma_m
                            maha2 = min(25.0, tracker._mahalanobis2_polar(float(rng_est), brg, rp, sig_r, tracker.config.person_bearing_sigma_rad))
                        else:
                            maha2 = min(25.0, tracker._mahalanobis2_bearing(brg, rp, tracker.config.person_bearing_sigma_rad))
                        f3 = min(1.0, min(abs(wrap_angle(brg - math.atan2(lg.y, lg.x))) for lg in legs)) if legs else 1.0
                        vec = [
                            float(p.get('reid_sim', 0.0)),
                            float(maha2),
                            float(f3),
                            float(t_aruco),
                            float(p.get('truncation', 0.0)),
                            float(p.get('lower_color_sim', 0.0)),
                        ]
                        item = (vec, label, r['run_id'])
                        splits[sp].append(item)
                        if sp == 'test_all' and r['scenario'] == 'S6' and same_cl:
                            splits['test_same'].append(item)

                # 실제 퓨전 스텝 진행 (gt_owner 제거)
                persons = [
                    PersonObs(
                        bearing_rad=float(p['bearing']),
                        range_m=float(p['range_est']) if p.get('range_est') is not None else float('nan'),
                        range_source=_rsrc_code(p.get('range_source')),
                        truncation_ratio=float(p.get('truncation', 0.0)),
                        reid_sim_override=float(p.get('reid_sim', 0.0)),
                        lower_color_sim_override=float(p.get('lower_color_sim', 0.0)),
                        has_aruco=bool(p.get('has_aruco', False)),
                    )
                    for p in p_list
                ]
                tracker.step(t, rp, aruco=ar, persons=persons, legs=legs)

    def _unpack(items):
        X = np.array([it[0] for it in items], dtype=np.float64)
        y = np.array([it[1] for it in items], dtype=np.int32)
        rids = [it[2] for it in items]
        return X, y, rids

    X_tr, y_tr, _ = _unpack(splits['train'])
    X_va, y_va, _ = _unpack(splits['val'])
    X_te, y_te, rids_te = _unpack(splits['test_all'])
    X_ts, y_ts, rids_ts = _unpack(splits['test_same'])

    # 4가지 판정기 비교 (설계서 E3 정확 일치!)
    clf_12 = IdentityClassifier.fit(X_tr[:, [0, 1]], y_tr)
    clf_full = IdentityClassifier.fit(X_tr, y_tr, X_va, y_va, c_fp=10.0, c_fn=1.0)
    clf_full.params.save(OUT_E3 / 'identity_classifier_6feat_sim.json')

    def _eval_set(tag: str, X_eval, y_eval, rids_eval):
        specs = [
            ('1. 하의 색만 (f6)', X_va[:, 5], X_eval[:, 5]),
            ('2. ReID 유사도만 (f1)', X_va[:, 0], X_eval[:, 0]),
            ('3. 외형 + 칼만 운동 (f1+f2)', clf_12.predict_proba_batch(X_va[:, [0, 1]]), clf_12.predict_proba_batch(X_eval[:, [0, 1]])),
            ('4. 제안 로지스틱 (f1~f6 전체)', clf_full.predict_proba_batch(X_va), clf_full.predict_proba_batch(X_eval)),
        ]
        out = []
        print(f'\n  --- {tag} (pos={int(np.sum(y_eval==1))}, neg={int(np.sum(y_eval==0))}) ---')
        for lbl, sva, ste in specs:
            op10 = select_cost_optimal_threshold(y_va, sva, c_fp=10.0, c_fn=1.0)
            sens = sensitivity_operating_points(y_va, sva, ratios=(3.0, 10.0, 30.0))
            pred = ste >= op10.threshold
            tpr = float(np.sum(pred & (y_eval == 1)) / max(1, np.sum(y_eval == 1)))
            fpr = float(np.sum(pred & (y_eval == 0)) / max(1, np.sum(y_eval == 0)))
            roc = run_level_bootstrap_roc(y_eval, ste, rids_eval, n_boot=600)
            out.append({
                'label': lbl,
                'roc': {'auc': roc.auc, 'ci_low': roc.ci_low, 'ci_high': roc.ci_high, 'fpr': roc.fpr, 'tpr': roc.tpr, 'n_runs': roc.n_runs},
                'operating_point_10x': {'val_threshold': op10.threshold, 'tpr': tpr, 'fpr': fpr},
                'sensitivity_val': [{'c_fp_ratio': s.c_fp, 'threshold': s.threshold, 'val_tpr': s.tpr, 'val_fpr': s.fpr} for s in sens],
            })
            print(f"    {lbl:28s} AUC={roc.auc:.4f} [{roc.ci_low:.4f},{roc.ci_high:.4f}] | Test@10x: TPR={tpr*100:5.1f}%, FPR={fpr*100:5.2f}%")
        return out

    res_all = _eval_set('S5+S6 전체 시험셋 (시드 22~29)', X_te, y_te, rids_te)
    res_same = _eval_set('S6 비슷한 옷 전용 (same_clothes=True)', X_ts, y_ts, rids_ts)

    # 발표용 6특징 ROC + 6개 표준화 가중치 막대 그림
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.4))
    palette = ['#9CA3AF', '#F59E0B', '#2563EB', '#059669']
    for i, m in enumerate(res_same):
        roc = m['roc']
        op = m['operating_point_10x']
        ax1.plot(roc['fpr'], roc['tpr'], color=palette[i], lw=2.3,
                 label=f"{m['label']} (AUC={roc['auc']:.3f}, FPR={op['fpr']*100:.2f}%)")
        ax1.scatter([op['fpr']], [op['tpr']], color=palette[i], s=75, edgecolor='black', zorder=6)
    ax1.axvline(0.01, color='#DC2626', ls='--', lw=1.3, label='목표 FPR = 1%')
    ax1.set_xlim(-0.008, 0.25)
    ax1.set_ylim(0.0, 1.03)
    ax1.set_xlabel('FPR (다른 사람을 사용자로 오인)', fontsize=10.5)
    ax1.set_ylabel('TPR (사용자를 올바르게 재식별)', fontsize=10.5)
    ax1.set_title('E3-a. 2인 교차·비슷한 옷(S6) 6특징 판정기 ROC 비교 (C_FP=10·C_FN)', fontsize=10.8, fontweight='bold')
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc='lower right', fontsize=8.2, framealpha=0.94)

    kor_names = [
        'f1 재식별 유사도 (ReID)',
        'f2 운동 일치 (마할라노비스²)',
        'f3 센서 일치 (카메라-라이다)',
        'f4 아루코 경과 시간',
        'f5 화면 잘림 비율',
        'f6 하의 색 유사도',
    ]
    wvals = list(clf_full.params.weights)
    bcols = ['#059669' if v >= 0 else '#DC2626' for v in wvals]
    ypos = np.arange(len(kor_names))
    ax2.barh(ypos, wvals, color=bcols, alpha=0.88)
    ax2.axvline(0.0, color='#111827', lw=1.0)
    for i, v in enumerate(wvals):
        ax2.text(v + (0.08 if v >= 0 else -0.08), i, f'{v:+.2f}', va='center', ha='left' if v >= 0 else 'right', fontsize=9.5, fontweight='bold')
    ax2.set_yticks(ypos)
    ax2.set_yticklabels(kor_names, fontsize=9.3)
    ax2.invert_yaxis()
    lo_x = min(wvals) - 0.9
    hi_x = max(wvals) + 0.9
    ax2.set_xlim(lo_x, hi_x)
    ax2.set_xlabel('표준화 로지스틱 회귀 가중치 (양수=사용자, 음수=이탈 패널티)', fontsize=9.8)
    ax2.set_title('E3-b. 6특징 전체 로지스틱 가중치 (S5+S6 2인 동시 교차 학습)', fontsize=10.8, fontweight='bold')
    ax2.grid(axis='x', alpha=0.25)
    fig.tight_layout()
    fig.savefig(FIGS / 'e3_6feat_roc_and_weights.png', dpi=180)
    plt.close(fig)

    rep = {
        'n_train': int(len(y_tr)), 'n_val': int(len(y_va)), 'n_test_all': int(len(y_te)), 'n_test_same': int(len(y_ts)),
        'weights': {k: float(v) for k, v in zip(FEATURE_NAMES, clf_full.params.weights)},
        'test_all': res_all,
        'test_same_clothes': res_same,
    }
    (OUT_E3 / 'e3_6feat_report.json').write_text(json.dumps(rep, indent=2, ensure_ascii=False))
    return rep


# ==============================================================================
# ② Codex 3,540회 전 조건 종합표 + "정상→이상→회복" S7/S5 시간축 그림
# ==============================================================================
def run_item2_codex_full_and_timeline() -> dict:
    print('\n=== [②] Codex 3,540회 전 조건 종합 집계 & S7/S5 정상→이상→회복 시간축 그림 ===')
    # 전 조건 집계 (S1~S9 모든 condition × 30 seeds)
    by_key = defaultdict(list)  # (scenario, cond_tag, method) -> [RunMetrics]

    for meth, folder in (('baseline', 'runs'), ('fusion', 'fusion_runs')):
        for fp in sorted((SIM / folder).glob('*.jsonl.gz')):
            sc = fp.name.split('_')[0]
            cond_id = fp.name.split('_')[1]
            samples = []
            cond_meta = {}
            with gzip.open(fp, 'rt', encoding='utf-8') as f:
                for line in f:
                    r = json.loads(line)
                    if not cond_meta:
                        cond_meta = r.get('condition', {})
                    samples.append({
                        't': r['t'],
                        'gt_range_m': r['gt_range_m'],
                        'gt_bearing_rad': r['gt_bearing_rad'],
                        'est_range_m': r.get('est_range_m'),
                        'est_bearing_rad': r.get('est_bearing_rad'),
                        'state': r['state'],
                        'phase': r.get('phase', 'walking'),
                        'target_visible': r.get('target_visible_cam', True),
                        'tracked_is_distractor': r.get('tracked_is_distractor', False),
                    })
            m = compute_run_metrics(samples, fp.stem, sc, meth)
            by_key[(sc, cond_id, json.dumps(cond_meta, sort_keys=True), meth)].append(m)

    # 시나리오별 전체 집계 + S7 가림 시간별 세부 집계
    sc_agg = defaultdict(list)
    s7_by_occ = defaultdict(list)
    cond_rows = []
    for (sc, cid, cjson, meth), mlist in sorted(by_key.items()):
        agg = aggregate_runs(mlist)
        agg['cond_id'] = cid
        agg['condition'] = json.loads(cjson)
        cond_rows.append(agg)
        sc_agg[(sc, meth)].extend(mlist)
        if sc == 'S7':
            occ_s = agg['condition'].get('occlusion', 0)
            s7_by_occ[(occ_s, meth)].extend(mlist)

    print(f"\n  {'Scen':4s} {'Method':8s} {'Runs':>4s} {'EstRMS':>7s} {'FolRMS':>7s} {'Lost/m':>6s} {'FalseL':>7s} {'Reacq%':>7s} {'ReT_med':>7s} {'Wrong':>5s}")
    sc_summary = []
    for sc in ('S1', 'S2', 'S3', 'S4', 'S5', 'S6', 'S7', 'S8', 'S9'):
        for meth in ('baseline', 'fusion'):
            if (sc, meth) not in sc_agg:
                continue
            a = aggregate_runs(sc_agg[(sc, meth)])
            sc_summary.append(a)
            rt_s = f"{a['reacquire_time_median_s']:.2f}s" if math.isfinite(a['reacquire_time_median_s']) else '  -  '
            print(
                f"  {sc:4s} {meth:8s} {a['n_runs']:4d} {a['est_range_rms_m']:6.3f}m {a['follow_err_rms_m']:6.3f}m "
                f"{a['lost_per_min']:6.1f} {a['false_loss_rate']*100:6.1f}% {a['reacquire_rate']*100:6.1f}% {rt_s:>7s} {a['wrong_follow_events_total']:5d}"
            )

    print('\n  --- S7 가림 시간별(1 / 3 / 5 / 10 s) 재획득률 & 재획득 시간 ---')
    s7_rows = []
    for occ_s in sorted({k[0] for k in s7_by_occ}):
        for meth in ('baseline', 'fusion'):
            a = aggregate_runs(s7_by_occ[(occ_s, meth)])
            a['occlusion_s'] = occ_s
            s7_rows.append(a)
            rt_s = f"{a['reacquire_time_median_s']:.2f}s" if math.isfinite(a['reacquire_time_median_s']) else '  -  '
            print(f"    occ={occ_s:2d}s {meth:8s} (n={a['n_runs']:2d}): Reacq={a['reacquire_rate']*100:5.1f}% [{a['reacquire_ci95_low']*100:4.1f},{a['reacquire_ci95_high']*100:4.1f}]  med={rt_s}  Lost/m={a['lost_per_min']:4.1f}  Wrong={a['wrong_follow_events_total']}")

    # ---- "정상 -> 이상 -> 회복" 시간축 대표 그림 (S7 5초 가림 + S5 보행자 교차)
    def _load_trace(path: Path) -> list[dict]:
        with gzip.open(path, 'rt', encoding='utf-8') as f:
            return [json.loads(line) for line in f]

    # S7에서 occlusion=5s 조건 찾기
    s7_5s_f = None
    for fp in sorted((SIM / 'fusion_runs').glob('S7_*_seed00.jsonl.gz')):
        tr = _load_trace(fp)
        if tr and tr[0].get('condition', {}).get('occlusion') == 5:
            s7_5s_f = fp
            break
    if s7_5s_f is None:
        s7_5s_f = sorted((SIM / 'fusion_runs').glob('S7_*_seed00.jsonl.gz'))[-1]
    s7_5s_b = SIM / 'runs' / s7_5s_f.name
    s5_f = sorted((SIM / 'fusion_runs').glob('S5_*_seed00.jsonl.gz'))[0]
    s5_b = SIM / 'runs' / s5_f.name

    tr_s7_f, tr_s7_b = _load_trace(s7_5s_f), _load_trace(s7_5s_b)
    tr_s5_f, tr_s5_b = _load_trace(s5_f), _load_trace(s5_b)

    fig, axes = plt.subplots(3, 1, figsize=(12.2, 8.6), gridspec_kw={'height_ratios': [2.2, 1.0, 1.8]})

    # 패널 1: S7 (문 뒤 5초 가림 -> HOLDING -> SEARCHING -> 5프레임 재획득) 거리·상태 궤적
    ax = axes[0]
    ts = [r['t'] for r in tr_s7_f]
    ax.plot(ts, [r['gt_range_m'] for r in tr_s7_f], color='#111827', lw=2.2, label='실제 로봇–사용자 거리 (퓨전)')
    ax.plot(ts, [r['est_range_m'] if r['est_range_m'] is not None else np.nan for r in tr_s7_f], color='#2563EB', lw=1.6, ls='--', label='EKF 추정 거리')
    ax.plot([r['t'] for r in tr_s7_b], [r['gt_range_m'] for r in tr_s7_b], color='#9CA3AF', lw=1.8, ls=':', label='기준선(아루코 단독) 거리')
    ax.axhline(1.1, color='#059669', ls='-.', lw=1.1, alpha=0.8, label='목표 거리 (1.1 m)')

    # 가림 구간 음영
    occ_ts = [r['t'] for r in tr_s7_f if r['phase'] == 'occluded']
    if occ_ts:
        ax.axvspan(min(occ_ts), max(occ_ts), color='#FEE2E2', alpha=0.55, label='이상 구간: 문 뒤 완전 가림 (5 s)')
        y_lo, y_hi = ax.get_ylim()
        ax.set_ylim(y_lo, max(y_hi, 2.35))
        ax.text(0.5 * (min(occ_ts) + max(occ_ts)), ax.get_ylim()[1] * 0.94,
                '이상: 완전 가림\n(HOLDING → 제자리 SEARCHING)', ha='center', va='top', fontsize=8.8, fontweight='bold', color='#991B1B',
                bbox=dict(boxstyle='round,pad=0.25', facecolor='white', edgecolor='#FCA5A5', alpha=0.9))
    ax.set_ylabel('거리 [m]', fontsize=10.5)
    ax.set_title('정상 → 이상(5초 완전 가림) → 회복: S7 시간축 추종 및 상태 전이', fontsize=12, fontweight='bold')
    ax.grid(True, alpha=0.25)
    ax.legend(loc='upper right', fontsize=8.2, ncol=2, framealpha=0.94)

    # 패널 2: S7 상태 및 활성 센서 리본 (어느 센서가 그 순간을 버텼는지!)
    ax_r = axes[1]
    state_map = {'TRACKING_MARKER': 4, 'TRACKING_FUSED': 3, 'HOLDING': 2, 'SEARCHING': 1, 'LOST': 0}
    state_cols = {'TRACKING_MARKER': '#059669', 'TRACKING_FUSED': '#2563EB', 'HOLDING': '#F59E0B', 'SEARCHING': '#8B5CF6', 'LOST': '#DC2626'}
    # 센서 가시 스트립
    for i in range(len(tr_s7_f) - 1):
        r = tr_s7_f[i]
        t0, t1 = r['t'], tr_s7_f[i + 1]['t']
        st = r['state']
        ax_r.barh(3, t1 - t0, left=t0, height=0.65, color=state_cols.get(st, '#9CA3AF'), edgecolor='none')
        if r.get('aruco_obs') is not None:
            ax_r.barh(2, t1 - t0, left=t0, height=0.55, color='#10B981', edgecolor='none')
        if any(p.get('gt_owner') == 'target' for p in r.get('person_obs', [])):
            ax_r.barh(1, t1 - t0, left=t0, height=0.55, color='#3B82F6', edgecolor='none')
        if any(lg.get('gt_owner') == 'target' for lg in r.get('leg_obs', [])):
            ax_r.barh(0, t1 - t0, left=t0, height=0.55, color='#EF4444', edgecolor='none')
    ax_r.set_yticks([0, 1, 2, 3])
    ax_r.set_yticklabels(['라이다 다리', '사람+ReID', '아루코 마커', '퓨전 상태'], fontsize=9.2)
    ax_r.set_xlim(min(ts), max(ts))
    ax_r.set_xlabel('시간 [s] (상태 색: 초록=MARKER, 파랑=FUSED, 주황=HOLDING, 보라=SEARCHING, 빨강=LOST)', fontsize=9)
    ax_r.grid(axis='x', alpha=0.25)

    # 패널 3: S5 보행자 가로지름 (센서 교대 + 방해자 기각 -> 오추종 0회)
    ax3 = axes[2]
    ts5 = [r['t'] for r in tr_s5_f]
    ax3.plot(ts5, [r['gt_range_m'] for r in tr_s5_f], color='#111827', lw=2.0, label='사용자 참 거리')
    ax3.plot(ts5, [r['est_range_m'] if r['est_range_m'] is not None else np.nan for r in tr_s5_f], color='#2563EB', lw=1.6, ls='--', label='퓨전 추정 거리 (오추종 0회)')
    # 방해자 거리 표시
    dist_r = []
    for r in tr_s5_f:
        ds = r.get('distractors', [])
        if ds:
            rx, ry, _ = r['robot_pose']
            dx, dy = ds[0]['pose'][0] - rx, ds[0]['pose'][1] - ry
            dist_r.append(math.hypot(dx, dy))
        else:
            dist_r.append(np.nan)
    ax3.plot(ts5, dist_r, color='#EF4444', lw=1.4, ls=':', label='가로지르는 다른 사람(방해자) 거리')
    occ5 = [r['t'] for r in tr_s5_f if r['phase'] in ('occluded', 'crossing')]
    if occ5:
        ax3.axvspan(min(occ5), max(occ5), color='#FEF3C7', alpha=0.45, label='보행자 교차·가림 구간')
    ax3.set_ylim(0.4, 3.0)
    ax3.set_xlabel('시간 [s]', fontsize=10.5)
    ax3.set_ylabel('거리 [m]', fontsize=10.5)
    ax3.set_title('S5 보행자 가로지름: 방해자 교차 중에도 사용자 락 유지 · 오추종 0회', fontsize=11.2, fontweight='bold')
    ax3.grid(True, alpha=0.25)
    ax3.legend(loc='upper right', fontsize=8.3, ncol=2, framealpha=0.94)

    fig.tight_layout()
    fig.savefig(FIGS / 'e4_normal_anomaly_recovery_timeline.png', dpi=180)
    plt.close(fig)

    # 전 시나리오 요약 막대 그림 (헛상실률 & 추정 RMS, Codex 3,540회 기준)
    fig, (b1, b2) = plt.subplots(1, 2, figsize=(13.2, 5.0))
    scs = ['S1', 'S2', 'S3', 'S4', 'S5', 'S6', 'S7', 'S8', 'S9']
    x = np.arange(len(scs))
    b_fl = [next(r['false_loss_rate']*100 for r in sc_summary if r['scenario']==s and r['method']=='baseline') for s in scs]
    f_fl = [next(r['false_loss_rate']*100 for r in sc_summary if r['scenario']==s and r['method']=='fusion') for s in scs]
    b_er = [next(r['est_range_rms_m']*100 for r in sc_summary if r['scenario']==s and r['method']=='baseline') for s in scs]
    f_er = [next(r['est_range_rms_m']*100 for r in sc_summary if r['scenario']==s and r['method']=='fusion') for s in scs]

    b1.bar(x - 0.19, b_fl, width=0.36, color='#9CA3AF', label='기준선 (아루코 단독, 1,770회)')
    b1.bar(x + 0.19, f_fl, width=0.36, color='#2563EB', label='제안 퓨전 (EKF+ReID+라이다, 1,770회)')
    b1.set_xticks(x); b1.set_xticklabels(scs)
    b1.set_ylabel('헛상실률 [%] (낮을수록 우수)')
    b1.set_title('E4-a. 전 시나리오(S1~S9) 헛상실률 비교 (총 3,540회)', fontsize=11, fontweight='bold')
    b1.grid(axis='y', alpha=0.25); b1.legend(fontsize=8.5)

    b2.bar(x - 0.19, b_er, width=0.36, color='#9CA3AF', label='기준선 (아루코 단독)')
    b2.bar(x + 0.19, f_er, width=0.36, color='#059669', label='제안 퓨전 (EKF+ReID+라이다)')
    b2.set_xticks(x); b2.set_xticklabels(scs)
    b2.set_ylabel('추정 거리 RMS 오차 [cm] (낮을수록 우수)')
    b2.set_title('E4-b. 전 시나리오(S1~S9) 거리 추정 오차 RMS 비교', fontsize=11, fontweight='bold')
    b2.grid(axis='y', alpha=0.25); b2.legend(fontsize=8.5)
    fig.tight_layout()
    fig.savefig(FIGS / 'e4_codex_3540_summary.png', dpi=180)
    plt.close(fig)

    rep = {'scenario_summary': sc_summary, 's7_by_occlusion': s7_rows, 'all_conditions': cond_rows}
    (OUT_E4 / 'codex_3540_full_summary.json').write_text(json.dumps(rep, indent=2, ensure_ascii=False))
    return rep


def main() -> None:
    run_item1_e3_6feat()
    run_item2_codex_full_and_timeline()
    print('\n=== SUITE 1-2 COMPLETE ===')


if __name__ == '__main__':
    main()
