#!/usr/bin/env python3
"""실험 설계서 §10 발표용 그림 생성기 (JSON 입력 -> 고해상도 PNG).

모든 그림은 실험 결과 JSON에서만 생성해 재현성을 보장한다.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Optional

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np

# 한글 폰트 자동 탐색 (Noto Sans CJK / Nanum / DejaVu 폴백)
def _setup_korean_font() -> None:
    import matplotlib.font_manager as fm
    candidates = [
        'Noto Sans CJK KR', 'Noto Sans KR', 'NanumGothic', 'NanumBarunGothic',
        'Malgun Gothic', 'AppleGothic', 'UnDotum', 'DejaVu Sans',
    ]
    available = {f.name for f in fm.fontManager.ttflist}
    for name in candidates:
        if name in available:
            plt.rcParams['font.family'] = name
            break
    plt.rcParams['axes.unicode_minus'] = False
    plt.rcParams['figure.dpi'] = 180


_setup_korean_font()


def plot_p0_fov_map(
    out_path: str | Path,
    cam_z_m: float = 0.435,
    cam_pitch_deg: float = 0.0,
    lidar_z_m: float = 0.250,
    p0_json_path: Optional[str | Path] = None,
) -> Path:
    """P0 산출물: 옆에서 본 카메라 시야 창 + 라이다 평면 + 사람 실루엣 + (있으면) 실측점 오버레이."""
    from mr_person.person_geometry import CameraGeometry

    geom = CameraGeometry(cam_z_m=cam_z_m, cam_pitch_rad=math.radians(cam_pitch_deg))
    fig, ax = plt.subplots(figsize=(10.5, 5.4))

    d = np.linspace(0.0, 3.2, 200)
    z_bot, z_top = zip(*(geom.vertical_band_at_distance(float(x)) for x in d))
    z_bot = np.maximum(0.0, np.array(z_bot))
    z_top = np.array(z_top)

    # 카메라 시야 채우기
    ax.fill_between(d, z_bot, z_top, color='#3B82F6', alpha=0.18, label=f'C920 카메라 시야 (높이 {cam_z_m:.3f} m, pitch {cam_pitch_deg:+.1f}°)')
    ax.plot(d, z_top, color='#2563EB', lw=2.0)
    ax.plot(d, z_bot, color='#2563EB', lw=1.6, ls='--')

    # 2.3도 틸트 참고선 (수평계 실측 참고용, pitch=0일 때만 연하게 표시)
    if abs(cam_pitch_deg) < 0.05:
        g_up = CameraGeometry(cam_z_m=cam_z_m, cam_pitch_rad=math.radians(2.3))
        _, z_top_u = zip(*(g_up.vertical_band_at_distance(float(x)) for x in d))
        ax.plot(d, z_top_u, color='#93C5FD', lw=1.1, ls=':', label='참고: pitch +2.3° 상단 경계')

    # 라이다 스캔 평면
    ax.axhline(lidar_z_m, color='#EF4444', lw=2.2, ls='-', label=f'RPLIDAR C1 스캔 평면 (높이 {lidar_z_m:.2f} m, 정강이)')

    # 로봇 본체 표시
    ax.add_patch(patches.Rectangle((-0.25, 0.0), 0.25, cam_z_m + 0.03, facecolor='#374151', alpha=0.85))
    ax.plot(0.0, cam_z_m, 'o', color='#2563EB', ms=7, zorder=5)
    ax.plot(-0.23, lidar_z_m, 's', color='#EF4444', ms=6, zorder=5)
    ax.text(-0.12, cam_z_m + 0.07, '로봇\n(C920/C1)', ha='center', va='bottom', fontsize=8.5, color='#1F2937')

    # 목표 거리 1.1 m 및 2.7 m 사람 실루엣 (키 1.60 m 고령자 기준)
    def _draw_person(x_pos: float, height_m: float = 1.60, alpha: float = 0.75, tag: str = ''):
        # 다리(0~0.78), 몸통(0.78~1.35), 머리(1.35~1.60)
        ax.plot([x_pos - 0.03, x_pos - 0.03], [0.0, 0.78], color='#111827', lw=3.5, alpha=alpha)
        ax.plot([x_pos + 0.03, x_pos + 0.03], [0.0, 0.78], color='#111827', lw=3.5, alpha=alpha)
        ax.add_patch(patches.Rectangle((x_pos - 0.08, 0.78), 0.16, 0.54, facecolor='#6B7280', edgecolor='#111827', alpha=alpha * 0.7))
        ax.add_patch(patches.Circle((x_pos, 1.46), 0.11, facecolor='#9CA3AF', edgecolor='#111827', alpha=alpha * 0.8))
        if tag:
            ax.text(x_pos, height_m + 0.05, tag, ha='center', va='bottom', fontsize=8.5, fontweight='bold', color='#111827')

    _draw_person(1.10, 1.60, 0.90, '목표 거리 1.1 m\n(엉덩이~다리만 보임)')
    _draw_person(2.70, 1.60, 0.45, '2.7 m\n(전신 보임)')

    # 주요 기하 주석
    d_floor = geom.floor_visible_min_distance_m()
    _, z11 = geom.vertical_band_at_distance(1.1)
    ax.axvline(1.10, color='#10B981', lw=1.2, ls='-.', alpha=0.8)
    ax.annotate(
        f'1.1 m 상단 {z11:.2f} m\n(등 마커 1.15 m는 시야 밖!)',
        xy=(1.10, z11), xytext=(1.35, 1.28),
        arrowprops=dict(arrowstyle='->', color='#DC2626', lw=1.3),
        fontsize=9, fontweight='bold', color='#B91C1C',
        bbox=dict(boxstyle='round,pad=0.3', fc='#FEF2F2', ec='#FCA5A5'),
    )
    if math.isfinite(d_floor) and d_floor < 3.0:
        ax.annotate(
            f'바닥 최초 가시 {d_floor:.2f} m\n(더 가까우면 바닥 사각지대)',
            xy=(d_floor, 0.02), xytext=(d_floor + 0.15, 0.10),
            arrowprops=dict(arrowstyle='->', color='#1D4ED8', lw=1.2),
            fontsize=8.5, color='#1E40AF',
        )

    # 실측 P0 JSON 오버레이 (있을 경우)
    if p0_json_path and Path(p0_json_path).exists():
        doc = json.loads(Path(p0_json_path).read_text())
        recs = doc.get('records', [])
        det_x, det_y, miss_x, miss_y = [], [], [], []
        for r in recs:
            td = r.get('true_dist_m')
            th = r.get('true_height_m')
            if td is None or th is None:
                continue
            if r.get('det_rate', 0.0) >= 0.5:
                det_x.append(td)
                det_y.append(th)
            else:
                miss_x.append(td)
                miss_y.append(th)
        if det_x:
            ax.scatter(det_x, det_y, c='#059669', s=75, marker='o', edgecolor='white', lw=1.0, zorder=8, label='P0 실측: 마커 검출 (≥50%)')
        if miss_x:
            ax.scatter(miss_x, miss_y, c='#DC2626', s=75, marker='x', lw=2.0, zorder=8, label='P0 실측: 미검출 (<50%)')

    ax.set_xlim(-0.32, 3.25)
    ax.set_ylim(0.0, 1.85)
    ax.set_xlabel('카메라 전방 거리 d [m]', fontsize=11)
    ax.set_ylabel('바닥 기준 높이 z [m]', fontsize=11)
    ax.set_title('P0 센서 시야 기하 지도 — 왜 1.1 m 근거리에서 라이다·사람 퓨전이 필수인가', fontsize=12.5, fontweight='bold')
    ax.grid(True, alpha=0.25)
    ax.legend(loc='upper left', fontsize=8.5, framealpha=0.92)
    fig.tight_layout()
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out)
    plt.close(fig)
    return out


def plot_e5_tradeoff(e5_json_path: str | Path, out_path: str | Path) -> Path:
    """E5 산출물: Pi 5 모델/런타임/해상도별 지연(ms) vs 실측 PMIC 소비전력(W) 비교 그림."""
    doc = json.loads(Path(e5_json_path).read_text())
    models = [m for m in doc.get('models', []) if 'error' not in m and m.get('kind') in ('detect', 'pose', 'reid', 'aruco')]
    if not models:
        raise ValueError('No valid models in E5 JSON')

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.0, 5.4))

    # 왼쪽: 모델별 p50 지연 막대 (ONNX vs NCNN 색상 분리)
    det_models = [m for m in models if m['kind'] in ('detect', 'pose')]
    det_models.sort(key=lambda m: m['latency_p50_ms'])
    names = [m['name'].replace('_ncnn_model', ' [NCNN]').replace('.onnx', ' [ONNX]') for m in det_models]
    lats = [m['latency_p50_ms'] for m in det_models]
    colors = ['#10B981' if m['runtime'] == 'ncnn' else '#3B82F6' for m in det_models]

    y_pos = np.arange(len(names))
    bars = ax1.barh(y_pos, lats, color=colors, alpha=0.88)
    ax1.axvline(100.0, color='#EF4444', ls='--', lw=1.4, label='10 FPS 예산선 (100 ms)')
    ax1.axvline(200.0, color='#F59E0B', ls=':', lw=1.3, label='5 FPS 예산선 (200 ms)')
    for b, val in zip(bars, lats):
        ax1.text(val + 3.0, b.get_y() + b.get_height() / 2, f'{val:.1f} ms ({1000/val:.1f} FPS)', va='center', fontsize=8)
    ax1.set_yticks(y_pos)
    ax1.set_yticklabels(names, fontsize=8.5)
    ax1.invert_yaxis()
    ax1.set_xlabel('추론 지연 중앙값 p50 [ms] (Pi 5, 4 threads)', fontsize=10)
    ax1.set_title('E5-a. 모델·해상도·런타임별 Pi 5 지연 시간', fontsize=11.5, fontweight='bold')
    ax1.set_xlim(0, max(lats) * 1.34)
    ax1.grid(axis='x', alpha=0.25)
    ax1.legend(loc='upper right', fontsize=8.5, framealpha=0.95)

    # 오른쪽: 스케줄 방식별 평균 연산 전력(PMIC W) & FPS 트레이드오프
    scheds = doc.get('schedules', [])
    if scheds:
        style_map = {
            'always_max': ('o', '#EF4444', '상시 최대 실행'),
            'fixed_5hz': ('s', '#F59E0B', '5 Hz 고정'),
            'adaptive_aruco_gated': ('^', '#10B981', '적응형(아루코 연동, 제안)'),
        }
        for mode, (mk, col, lbl) in style_map.items():
            sub = [s for s in scheds if s['schedule'] == mode]
            if not sub:
                continue
            xs = [s['compute_pmic_w'] for s in sub]
            ys = [s['effective_fps'] for s in sub]
            ax2.scatter(xs, ys, marker=mk, c=col, s=75, alpha=0.88, label=lbl, edgecolor='white', lw=0.7)
            for s in sub:
                if 'yolo26n_320_ncnn' in s['model']:
                    off = (6, 4) if mode != 'adaptive_aruco_gated' else (6, 8)
                    ax2.annotate(
                        f"yolo26n_320 ({s['compute_pmic_w']:.1f}W)",
                        (s['compute_pmic_w'], s['effective_fps']),
                        xytext=off, textcoords='offset points', fontsize=8, fontweight='bold', color='#111827',
                    )
        ax2.set_xlabel('평균 연산 소비 전력 (Pi 5 PMIC 합계) [W]', fontsize=10)
        ax2.set_ylabel('가림 시 유효 검출 FPS [Hz]', fontsize=10)
        ax2.set_ylim(0, 33)
        ax2.set_title('E5-b. 스케줄링별 전력–응답성 트레이드오프', fontsize=11.5, fontweight='bold')
        ax2.grid(True, alpha=0.25)
        ax2.legend(loc='upper left', fontsize=8.5, framealpha=0.95)

    fig.tight_layout()
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out)
    plt.close(fig)
    return out


def plot_e3_roc_and_weights(e3_json_path: str | Path, out_path: str | Path) -> Path:
    """E3 산출물: 4개 판정기 ROC 곡선(동작점 + 3x/10x/30x 민감도) 및 로지스틱 가중치 막대."""
    doc = json.loads(Path(e3_json_path).read_text())
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.5, 5.2))

    palette = ['#9CA3AF', '#F59E0B', '#3B82F6', '#059669', '#8B5CF6']
    for idx, m in enumerate(doc.get('models', [])):
        col = palette[idx % len(palette)]
        auc_v = m['roc']['auc']
        lo, hi = m['roc']['ci_low'], m['roc']['ci_high']
        lbl = f"{m['label']} (AUC={auc_v:.3f}, 95%CI [{lo:.3f},{hi:.3f}])"
        ax1.plot(m['roc']['fpr'], m['roc']['tpr'], color=col, lw=2.2, label=lbl)
        if 'operating_point_10x' in m:
            op = m['operating_point_10x']
            ax1.scatter([op['fpr']], [op['tpr']], color=col, s=70, zorder=6, edgecolor='black', lw=1.0)

    ax1.axvline(0.01, color='#DC2626', ls='--', lw=1.2, alpha=0.8, label='목표 FPR = 1%')
    ax1.plot([0, 1], [0, 1], color='#D1D5DB', ls=':', lw=1.2)
    ax1.set_xlim(-0.01, 0.35)
    ax1.set_ylim(0.0, 1.02)
    ax1.set_xlabel('FPR (다른 사람을 사용자로 오인)', fontsize=10.5)
    ax1.set_ylabel('TPR (사용자를 올바르게 재식별)', fontsize=10.5)
    ax1.set_title('E3-a. 신원 판정기 ROC 비교 및 비용 기반 동작점 (C_FP=10·C_FN)', fontsize=11, fontweight='bold')
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc='lower right', fontsize=8)

    # 오른쪽: 로지스틱 회귀 표준화 가중치
    weights = doc.get('logistic_weights', {})
    if weights:
        fnames = list(weights.keys())
        fvals = [weights[k] for k in fnames]
        bar_cols = ['#059669' if v >= 0 else '#DC2626' for v in fvals]
        y_pos = np.arange(len(fnames))
        ax2.barh(y_pos, fvals, color=bar_cols, alpha=0.88)
        ax2.axvline(0.0, color='#111827', lw=1.0)
        for i, v in enumerate(fvals):
            ax2.text(v + (0.05 if v >= 0 else -0.05), i, f'{v:+.2f}', va='center', ha='left' if v >= 0 else 'right', fontsize=9)
        ax2.set_yticks(y_pos)
        ax2.set_yticklabels(fnames, fontsize=9)
        ax2.invert_yaxis()
        ax2.set_xlabel('표준화 로지스틱 회귀 가중치 (양수=사용자 신호, 음수=이탈/오차 패널티)', fontsize=9.5)
        ax2.set_title('E3-b. 상태 판단 가중치 (해석 가능한 6특징 분류기)', fontsize=11, fontweight='bold')
        ax2.grid(axis='x', alpha=0.25)
    else:
        # 가중치가 없을 때(공개 벤치마크 등): 비용비(3x/10x/30x)에 따른 동작점 민감도 표시
        best_m = max(doc.get('models', []), key=lambda x: x['roc']['auc'], default=None)
        if best_m and best_m.get('sensitivity_val'):
            sens = best_m['sensitivity_val']
            labels = [f"{int(s['c_fp_ratio'])}×" for s in sens]
            tprs = [s['val_tpr'] * 100.0 for s in sens]
            fprs = [s['val_fpr'] * 100.0 for s in sens]
            xs = np.arange(len(labels))
            ax2.bar(xs - 0.18, tprs, width=0.34, color='#2563EB', label='TPR [%]')
            ax2.bar(xs + 0.18, fprs, width=0.34, color='#DC2626', label='FPR [%]')
            for i, (t, f) in enumerate(zip(tprs, fprs)):
                ax2.text(i - 0.18, t + 1.5, f'{t:.1f}%', ha='center', fontsize=8.5)
                ax2.text(i + 0.18, f + 1.5, f'{f:.2f}%', ha='center', fontsize=8.5)
            ax2.set_xticks(xs)
            ax2.set_xticklabels([f'C_FP = {l}·C_FN' for l in labels], fontsize=9.5)
            ax2.set_ylim(0, 110)
            ax2.set_ylabel('비율 [%]', fontsize=10)
            ax2.set_title(f"E3-b. 오추종 비용비 민감도 ({best_m['label']})", fontsize=10.5, fontweight='bold')
            ax2.grid(axis='y', alpha=0.25)
            ax2.legend(loc='upper right', fontsize=9)

    fig.tight_layout()
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out)
    plt.close(fig)
    return out


def plot_e4_before_after(e4_json_path: str | Path, out_path: str | Path) -> Path:
    """E1 vs E4 산출물: 시나리오별 재획득률(Wilson 95% CI) + 오추종 횟수 + 거리 RMS 비교."""
    doc = json.loads(Path(e4_json_path).read_text())
    rows = doc.get('summary', [])
    scenarios = sorted({r['scenario'] for r in rows})
    methods = ['baseline', 'fusion', 'fusion_ff']
    methods = [m for m in methods if any(r['method'] == m for r in rows)]
    method_labels = {'baseline': '기준선 (아루코 단독)', 'fusion': '제안 (EKF 다중센서 퓨전)', 'fusion_ff': '퓨전 + 속도 앞먹임(E4b)'}
    method_colors = {'baseline': '#9CA3AF', 'fusion': '#2563EB', 'fusion_ff': '#059669'}

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.0, 5.2))
    x = np.arange(len(scenarios))
    w = 0.78 / max(1, len(methods))

    for mi, meth in enumerate(methods):
        rates, err_lo, err_hi, rms_vals = [], [], [], []
        for sc in scenarios:
            match = [r for r in rows if r['scenario'] == sc and r['method'] == meth]
            if match:
                r = match[0]
                rt = r['reacquire_rate'] * 100.0
                rates.append(rt)
                err_lo.append(max(0.0, rt - r['reacquire_ci95_low'] * 100.0))
                err_hi.append(max(0.0, r['reacquire_ci95_high'] * 100.0 - rt))
                rms_vals.append(r['follow_err_rms_m'] if math.isfinite(r['follow_err_rms_m']) else 0.0)
            else:
                rates.append(0.0); err_lo.append(0.0); err_hi.append(0.0); rms_vals.append(0.0)

        offs = (mi - (len(methods) - 1) / 2.0) * w
        ax1.bar(x + offs, rates, width=w * 0.92, yerr=[err_lo, err_hi], capsize=4,
                color=method_colors.get(meth, '#6B7280'), label=method_labels.get(meth, meth), alpha=0.9)
        ax2.bar(x + offs, rms_vals, width=w * 0.92,
                color=method_colors.get(meth, '#6B7280'), label=method_labels.get(meth, meth), alpha=0.9)

    ax1.set_xticks(x); ax1.set_xticklabels(scenarios, fontsize=10)
    ax1.set_ylim(0, 110)
    ax1.set_ylabel('3초 내 올바른 재획득률 [%] (Wilson 95% CI)', fontsize=10)
    ax1.set_title('E4-a. 가림·시야 이탈 후 재획득률 비교', fontsize=11.5, fontweight='bold')
    ax1.grid(axis='y', alpha=0.25)
    ax1.legend(loc='lower right', fontsize=8.5)

    ax2.set_xticks(x); ax2.set_xticklabels(scenarios, fontsize=10)
    ax2.set_ylabel('추종 거리 RMS 오차 [m]', fontsize=10)
    ax2.set_title('E4-b. 시나리오별 추종 거리 RMS 오차 비교', fontsize=11.5, fontweight='bold')
    ax2.grid(axis='y', alpha=0.25)
    ax2.legend(loc='upper right', fontsize=8.5)

    fig.tight_layout()
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out)
    plt.close(fig)
    return out


def plot_e1_e4b_speed_lag(speed_json_path: str | Path, out_path: str | Path) -> Path:
    """E1 & E4b 산출물: 보행 속도 vs 정상상태 추종 거리 지연(예측선 v/0.6 + 기준선 + 앞먹임)."""
    doc = json.loads(Path(speed_json_path).read_text())
    fig, ax = plt.subplots(figsize=(8.2, 5.0))

    v_grid = np.linspace(0.05, 0.32, 60)
    ax.plot(v_grid, v_grid / 0.6, color='#6B7280', ls='--', lw=2.0, label='이론 P-제어 지연 예측 (v / 0.6)')
    ax.axvline(0.25, color='#DC2626', ls=':', lw=1.6, label='현 운용 속도 상한 (0.25 m/s)')

    for key, col, mk, lbl in (
        ('baseline', '#EF4444', 'o', '기준선 (P 제어)'),
        ('fusion', '#2563EB', 's', '퓨전 (동일 P 제어)'),
        ('fusion_ff', '#059669', '^', '퓨전 + 칼만 속도 앞먹임 (E4b)'),
    ):
        pts = doc.get(key, [])
        if pts:
            xs = [p['speed_mps'] for p in pts]
            ys = [p['mean_lag_m'] for p in pts]
            ax.plot(xs, ys, color=col, marker=mk, ms=7.5, lw=2.0, label=lbl)

    ax.axhline(0.0, color='#111827', lw=0.8)
    ax.set_xlabel('사람 보행 속도 v [m/s]', fontsize=11)
    ax.set_ylabel('정상상태 추종 거리 지연 (d_gt - 1.1 m) [m]', fontsize=11)
    ax.set_title('E1 / E4b. 보행 속도별 추종 거리 지연 — 예측 검증 및 칼만 앞먹임 효과', fontsize=11.5, fontweight='bold')
    ax.grid(True, alpha=0.25)
    ax.legend(loc='upper left', fontsize=9)
    fig.tight_layout()
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out)
    plt.close(fig)
    return out
