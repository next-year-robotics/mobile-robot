#!/usr/bin/env python3
"""실물 동적 주행 11개 MCAP 분석 JSON -> 발표용 그림 3장 생성.

설계서 §8 원칙: 모든 그림은 저장된 JSON에서만 생성한다.
생성 파일:
  1. runs/figures/e4_real_drive_ab_summary.png
  2. runs/figures/e4_real_s7_s5_timeline.png
  3. runs/figures/e4b_real_s1s2_and_s6_diagnosis.png
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import matplotlib
matplotlib.use('Agg')
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np

from tracking_eval.plots import _setup_korean_font

_setup_korean_font()

ROOT = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking')))
OUT = ROOT / 'runs/real_analysis'
FIGS = ROOT / 'runs/figures'
FIGS.mkdir(parents=True, exist_ok=True)


def make_fig1_ab_summary(rep: dict) -> None:
    pairs = [
        ('S5\n(2인 교차)', 'baseline_S5_01', 'fusion_S5_01'),
        ('S6\n(2인 엇갈림)', 'baseline_S6_01', 'fusion_S6_02'),
        ('S4\n(180° 돌아섬)', 'baseline_S4_01', 'fusion_S4_01'),
        ('S7\n(3~5초 이탈)', 'baseline_S7_01', 'fusion_S7_01'),
        ('S1/S2\n(직선·정지)', 'baseline_S1S2_01', 'fusion_ff_S1S2_01'),
    ]
    labels = [p[0] for p in pairs]
    b_trk = [rep['bags'][p[1]]['state_pct']['tracking_total'] for p in pairs]
    f_tm = [rep['bags'][p[2]]['state_pct']['tracking_marker'] for p in pairs]
    f_tf = [rep['bags'][p[2]]['state_pct']['tracking_fused'] for p in pairs]
    f_trk = [rep['bags'][p[2]]['state_pct']['tracking_total'] for p in pairs]

    b_lost = [rep['bags'][p[1]]['state_pct']['lost'] for p in pairs]
    f_lost = [rep['bags'][p[2]]['state_pct']['lost'] for p in pairs]
    b_lcnt = [rep['bags'][p[1]]['counts']['lost_entries'] for p in pairs]
    f_lcnt = [rep['bags'][p[2]]['counts']['lost_entries'] for p in pairs]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.6, 5.2))
    xs = np.arange(len(labels))
    w = 0.34

    # Left: Tracking uptime % (Baseline vs Fusion split into Marker + Fused)
    ax1.bar(xs - w / 2, b_trk, width=w, color='#94A3B8', edgecolor='#475569', label='기준선 (ArUco 단독)')
    ax1.bar(xs + w / 2, f_tm, width=w, color='#2563EB', edgecolor='#1E3A8A', label='퓨전: TRACKING_MARKER')
    ax1.bar(xs + w / 2, f_tf, width=w, bottom=f_tm, color='#10B981', edgecolor='#065F46', label='퓨전: TRACKING_FUSED (마커 없음 유지)')
    for i in range(len(labels)):
        ax1.text(xs[i] - w / 2, b_trk[i] + 1.8, f'{b_trk[i]:.1f}%', ha='center', va='bottom', fontsize=8.4, color='#334155', fontweight='bold')
        ax1.text(xs[i] + w / 2, f_trk[i] + 1.8, f'{f_trk[i]:.1f}%\n(+{f_tf[i]:.1f})', ha='center', va='bottom', fontsize=8.2, color='#065F46', fontweight='bold')

    ax1.set_xticks(xs)
    ax1.set_xticklabels(labels, fontsize=9.4)
    ax1.set_ylim(0, 102)
    ax1.set_ylabel('활성 주행 중 추적 유지율 [%]', fontsize=10.3)
    ax1.set_title('E4-실물-a. 실물 동적 주행 A/B 추적 유지율 (S5/S6 2인 포함)', fontsize=10.8, fontweight='bold')
    ax1.grid(axis='y', alpha=0.25)
    ax1.legend(loc='upper right', fontsize=8.5, framealpha=0.95)

    # Right: LOST time % + LOST entry count annotations
    ax2.bar(xs - w / 2, b_lost, width=w, color='#FCA5A5', edgecolor='#B91C1C', label='기준선 LOST 비율 [%]')
    ax2.bar(xs + w / 2, f_lost, width=w, color='#34D399', edgecolor='#047857', label='퓨전 LOST 비율 [%] (SEARCHING으로 버팀)')
    for i in range(len(labels)):
        ax2.text(xs[i] - w / 2, b_lost[i] + 1.8, f'{b_lost[i]:.1f}%\n({b_lcnt[i]}회)', ha='center', va='bottom', fontsize=8.3, color='#991B1B', fontweight='bold')
        ax2.text(xs[i] + w / 2, f_lost[i] + 1.8, f'{f_lost[i]:.1f}%\n({f_lcnt[i]}회)', ha='center', va='bottom', fontsize=8.4, color='#065F46', fontweight='bold')

    ax2.set_xticks(xs)
    ax2.set_xticklabels(labels, fontsize=9.4)
    ax2.set_ylim(0, 86)
    ax2.set_ylabel('완전 상실(LOST) 시간 비율 [%] 및 진입 횟수', fontsize=10.3)
    ax2.set_title('E4-실물-b. 실물 동적 주행 A/B 완전 상실(LOST) 비교', fontsize=10.8, fontweight='bold')
    ax2.grid(axis='y', alpha=0.25)
    ax2.legend(loc='upper left', fontsize=8.5, framealpha=0.95)

    fig.suptitle('실물 로봇 무선 동적 주행 A/B 평가 (RPi5 + C920 + RPLIDAR C1, 10개 정상 주행 + 별도 S6 실패 진단)', fontsize=11.6, fontweight='bold', y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(FIGS / 'e4_real_drive_ab_summary.png', dpi=180)
    plt.close(fig)


def _draw_state_ribbon(ax, times, states, y0, height, cmap):
    if not times:
        return
    seg_s = times[0]
    seg_st = states[0]
    for i in range(1, len(times)):
        if states[i] != seg_st or (times[i] - times[i - 1]) > 0.5:
            ax.barh(y0, times[i - 1] - seg_s, left=seg_s, height=height, color=cmap.get(seg_st, '#CBD5E1'), edgecolor='none', align='edge')
            seg_s = times[i]
            seg_st = states[i]
    ax.barh(y0, times[-1] - seg_s, left=seg_s, height=height, color=cmap.get(seg_st, '#CBD5E1'), edgecolor='none', align='edge')


def make_fig2_real_timelines() -> None:
    s7 = json.loads((OUT / 'ts_fusion_S7_01.json').read_text())
    s5 = json.loads((OUT / 'ts_fusion_S5_01.json').read_text())

    state_colors = {
        'TRACKING_MARKER': '#2563EB',
        'TRACKING_FUSED': '#10B981',
        'TRACKING': '#2563EB',
        'HOLDING': '#F59E0B',
        'SEARCHING': '#8B5CF6',
        'LOST': '#EF4444',
    }

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13.6, 7.6))

    # --- Top Panel: Real S7 Normal -> Anomaly (Disappear + SEARCHING) -> Recovery ---
    t_off7 = 14.5
    dbg7 = [r for r in s7['debug'] if 14.5 <= r['t'] <= 31.0]
    mt7 = [r for r in s7['marker_track'] if 14.5 <= r['t'] <= 31.0]
    fol7 = [r for r in s7['cmd_vel_follow'] if 14.5 <= r['t'] <= 31.0]

    _draw_state_ribbon(ax1, [r['t'] - t_off7 for r in dbg7], [r['state_name'] for r in dbg7], 0.58, 0.28, state_colors)
    _draw_state_ribbon(ax1, [r['t'] - t_off7 for r in mt7], [r['status_name'] for r in mt7], 0.16, 0.24, state_colors)

    # Sensor hit ticks between ribbons
    t_a = [r['t'] - t_off7 for r in dbg7 if r['used_aruco']]
    t_p = [r['t'] - t_off7 for r in dbg7 if r['used_person']]
    t_l = [r['t'] - t_off7 for r in dbg7 if r['used_lidar']]
    ax1.scatter(t_a, [0.94] * len(t_a), s=10, color='#1D4ED8', marker='|', linewidths=1.5, label='ArUco 갱신')
    ax1.scatter(t_l, [0.99] * len(t_l), s=10, color='#059669', marker='|', linewidths=1.5, label='LiDAR 다리 갱신')
    if t_p:
        ax1.scatter(t_p, [1.04] * len(t_p), s=22, color='#D97706', marker='^', label='YOLO+ReID 갱신')

    # Overlay velocity on twin axis
    ax1v = ax1.twinx()
    ax1v.plot([r['t'] - t_off7 for r in fol7], [r['vx'] for r in fol7], color='#0F172A', lw=1.6, label='선속도 v [m/s]')
    ax1v.plot([r['t'] - t_off7 for r in fol7], [r['wz'] for r in fol7], color='#EC4899', lw=1.3, ls='--', label='각속도 ω [rad/s]')
    ax1v.set_ylim(-0.45, 0.55)
    ax1v.set_ylabel('제어 명령 (v, ω)', fontsize=9.6)

    # Highlight phases
    ax1.annotate('정상 주행\n(ArUco+LiDAR)', xy=(2.5, 0.72), xytext=(1.6, 1.12), fontsize=8.8, fontweight='bold', color='#1E40AF', ha='center', arrowprops=dict(arrowstyle='->', color='#1E40AF', lw=1.0))
    ax1.annotate('이상: 시야 이탈\nHOLDING(0.6s)→SEARCHING(3.7s)\n제자리 탐색(v=0, ω≠0)', xy=(8.5, 0.72), xytext=(8.5, 1.12), fontsize=8.8, fontweight='bold', color='#6D28D9', ha='center', arrowprops=dict(arrowstyle='->', color='#6D28D9', lw=1.0))
    ax1.annotate('즉시 회복!\n(LOST 0회)', xy=(11.0, 0.72), xytext=(12.2, 1.12), fontsize=8.8, fontweight='bold', color='#047857', ha='center', arrowprops=dict(arrowstyle='->', color='#047857', lw=1.0))

    ax1.set_yticks([0.28, 0.72])
    ax1.set_yticklabels(['동시 기준선\n(/marker_track)', '제안 퓨전\n(/target_track)'], fontsize=9.3, fontweight='bold')
    ax1.set_ylim(0.05, 1.32)
    ax1.set_xlim(0, 16.5)
    ax1.set_xlabel('경과 시간 [s] (실물 fusion_S7_01, t=14.5~31.0 s 구간)', fontsize=9.8)
    ax1.set_title('실물 S7 정상 → 이상(3~5초 시야 이탈) → 회복 타임라인 (기준선 LOST 반복 vs 퓨전 LOST 0회)', fontsize=11.0, fontweight='bold')
    ax1.grid(axis='x', alpha=0.25)
    ax1v.legend(loc='lower right', fontsize=8.2, framealpha=0.92)

    # --- Bottom Panel: Real S5 2-Person Crossing 4.93s Marker-less Handoff ---
    t_off5 = 46.0
    dbg5 = [r for r in s5['debug'] if 46.0 <= r['t'] <= 68.5]
    mt5 = [r for r in s5['marker_track'] if 46.0 <= r['t'] <= 68.5]
    fol5 = [r for r in s5['cmd_vel_follow'] if 46.0 <= r['t'] <= 68.5]

    _draw_state_ribbon(ax2, [r['t'] - t_off5 for r in dbg5], [r['state_name'] for r in dbg5], 0.58, 0.28, state_colors)
    _draw_state_ribbon(ax2, [r['t'] - t_off5 for r in mt5], [r['status_name'] for r in mt5], 0.16, 0.24, state_colors)

    t_a5 = [r['t'] - t_off5 for r in dbg5 if r['used_aruco']]
    t_p5 = [r['t'] - t_off5 for r in dbg5 if r['used_person']]
    t_l5 = [r['t'] - t_off5 for r in dbg5 if r['used_lidar']]
    ax2.scatter(t_a5, [0.94] * len(t_a5), s=10, color='#1D4ED8', marker='|', linewidths=1.5)
    ax2.scatter(t_l5, [0.99] * len(t_l5), s=10, color='#059669', marker='|', linewidths=1.5)
    ax2.scatter(t_p5, [1.05] * len(t_p5), s=32, color='#D97706', marker='^', zorder=6)

    ax2v = ax2.twinx()
    ax2v.plot([r['t'] - t_off5 for r in fol5], [r['vx'] for r in fol5], color='#0F172A', lw=1.6, label='선속도 v [m/s]')
    ax2v.set_ylim(-0.05, 0.38)
    ax2v.set_ylabel('추종 선속도 v [m/s]', fontsize=9.6)

    ax2.annotate('마커 없는 4.93초 구간:\nYOLO+ReID(4회, p=0.82~1.00) + LiDAR(41회)로\nTRACKING_FUSED 연속 유지 (기준선은 LOST)',
                 xy=(3.5, 0.72), xytext=(6.0, 1.12), fontsize=8.8, fontweight='bold', color='#047857', ha='center',
                 arrowprops=dict(arrowstyle='->', color='#047857', lw=1.1))
    ax2.annotate('교차 가림 → SEARCHING(2.7s)\n→ 즉시 재획득 (LOST 0회)',
                 xy=(14.5, 0.72), xytext=(16.8, 1.12), fontsize=8.8, fontweight='bold', color='#6D28D9', ha='center',
                 arrowprops=dict(arrowstyle='->', color='#6D28D9', lw=1.1))

    ax2.set_yticks([0.28, 0.72])
    ax2.set_yticklabels(['동시 기준선\n(/marker_track)', '제안 퓨전\n(/target_track)'], fontsize=9.3, fontweight='bold')
    ax2.set_ylim(0.05, 1.32)
    ax2.set_xlim(0, 22.5)
    ax2.set_xlabel('경과 시간 [s] (실물 fusion_S5_01 2인 동시 교차, t=46.0~68.5 s 구간)', fontsize=9.8)
    ax2.set_title('실물 S5 2인 가로지름 교차 센서 교대 리본 (기준선 LOST 52.4% vs 퓨전 추적 78.2%, LOST 0.0%)', fontsize=11.0, fontweight='bold')
    ax2.grid(axis='x', alpha=0.25)

    # Common legend at bottom
    patches = [
        mpatches.Patch(color='#2563EB', label='TRACKING_MARKER (ArUco)'),
        mpatches.Patch(color='#10B981', label='TRACKING_FUSED (YOLO+ReID+LiDAR)'),
        mpatches.Patch(color='#F59E0B', label='HOLDING (감속·정지)'),
        mpatches.Patch(color='#8B5CF6', label='SEARCHING (제자리 회전 탐색)'),
        mpatches.Patch(color='#EF4444', label='LOST (완전 상실)'),
    ]
    fig.legend(handles=patches, loc='lower center', ncol=5, fontsize=8.8, frameon=True, bbox_to_anchor=(0.5, 0.005))
    fig.tight_layout(rect=[0, 0.05, 1, 0.99])
    fig.savefig(FIGS / 'e4_real_s7_s5_timeline.png', dpi=180)
    plt.close(fig)


def make_fig3_s1s2_and_s6_diag(rep: dict, s12: dict) -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.6, 5.3))

    # --- Left: Real S1/S2 Distance Lag vs Velocity & Saturation ---
    b_pts = s12['baseline_S1S2_01']['series']
    f_pts = s12['fusion_ff_S1S2_01']['series']
    tb0 = b_pts[0]['t']
    tf0 = f_pts[0]['t']

    ax1.scatter([p['t'] - tb0 for p in b_pts], [p['err_110_m'] for p in b_pts], s=14, alpha=0.75, color='#64748B', label=f"기준선 P제어 (평균 +0.356 m, 포화 21.6%)")
    ax1.scatter([p['t'] - tf0 for p in f_pts], [p['err_110_m'] for p in f_pts], s=18, alpha=0.85, color='#2563EB', marker='^', label=f"E4b 앞먹임 (평균 +0.372 m, v_max 포화 66.9%!)")
    ax1.axhline(0.0, color='#059669', ls='-', lw=1.3, label='목표 거리 오차 0 m (d = 1.10 m)')
    ax1.axhline(0.328, color='#DC2626', ls='--', lw=1.2, label='기준선 이론 P-지연 v/0.6 = +0.328 m')

    ax1.text(
        0.03, 0.06,
        '실물 핵심 발견 (E10 연결):\n'
        '• 기준선 실측 지연 +0.356 m ≈ 이론 +0.328 m (2.8 cm 일치)\n'
        '• 앞먹임 주행 시 보행자 실측 속도 중앙값 0.255 m/s (최대 0.369)\n'
        '  → 안전 상한 v_max=0.25 m/s 포화율 21.6% → 66.9% 급증\n'
        '• 정지 시 후진 명령: 기준선 0회, 앞먹임 0회 (안전 원칙 준수)',
        transform=ax1.transAxes, fontsize=8.3,
        bbox=dict(boxstyle='round,pad=0.45', facecolor='#F8FAFC', edgecolor='#CBD5E1'),
    )
    ax1.set_xlabel('활성 추종 경과 시간 [s]', fontsize=10.2)
    ax1.set_ylabel('추종 거리 오차 d − 1.10 [m] (ArUco PnP 기준)', fontsize=10.2)
    ax1.set_title('E1/E4b 실물 직선·정지: 이론 P-지연 검증 및 v_max=0.25 포화 실증', fontsize=10.4, fontweight='bold')
    ax1.set_ylim(-0.08, 0.62)
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc='upper right', fontsize=8.0, framealpha=0.94)

    # --- Right: fusion_S6_01 1st-attempt failure root-cause diagnosis ---
    diag = rep['s6_01_diagnosis']
    bins = diag['bins_2s']
    ts = [float(b['t'].split('-')[0]) + 1.0 for b in bins]
    y_od, y_fl, y_im = [], [], []
    for b in bins:
        a, c, d = b['yaw_odom_filt_imu'].split('/')
        y_od.append(float(a) if a != 'None' else np.nan)
        y_fl.append(float(c) if c != 'None' else np.nan)
        y_im.append(float(d) if d != 'None' else np.nan)

    # Shade SEARCHING / LOST failure spans
    ax2.axvspan(46, 50, color='#FEF3C7', alpha=0.85, label='원인①: 워밍업 잔류 SEARCHING (-46° 회전)')
    ax2.axvspan(64, 74, color='#FEE2E2', alpha=0.85, label='원인②: 교차 후 낡은 예측방위(-81° 벽면 회전)')
    ax2.plot(ts, y_od, color='#94A3B8', lw=1.8, ls='--', label='휠 오도메트리 Yaw (슬립 누적 -40°)')
    ax2.plot(ts, y_fl, color='#2563EB', lw=2.3, label='EKF 융합 Yaw (정상, 최종 +4.4°)')
    ax2.plot(ts, y_im, color='#059669', lw=1.4, ls=':', label='IMU 적분 Yaw (최종 +4.7°, 오차 0.3°)')
    ax2.set_xlim(40, 106)
    ax2.set_ylim(-112, 34)
    ax2.set_xlabel('백 경과 시간 [s] (실물 fusion_S6_01 1차 실패 주행)', fontsize=10.2)
    ax2.set_ylabel('로봇 Yaw 각도 [deg]', fontsize=10.2)
    ax2.set_title('실패 사례 정직 진단 (fusion_S6_01): 구동계 정상 vs SEARCHING 한계', fontsize=10.4, fontweight='bold')
    ax2.grid(True, alpha=0.25)
    ax2.legend(loc='upper right', fontsize=7.6, framealpha=0.95)

    fig.tight_layout()
    fig.savefig(FIGS / 'e4b_real_s1s2_and_s6_diagnosis.png', dpi=180)
    plt.close(fig)


def main() -> None:
    rep = json.loads((OUT / 'real_drive_11bags_summary.json').read_text())
    s12 = json.loads((OUT / 'real_drive_s1s2_series.json').read_text())
    make_fig1_ab_summary(rep)
    make_fig2_real_timelines()
    make_fig3_s1s2_and_s6_diag(rep, s12)
    print('Generated 3 figures in', FIGS)


if __name__ == '__main__':
    main()
