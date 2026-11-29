"""실험 설계서 §6 정량 지표 및 통계(Wilson 95% CI, 시행 단위 부트스트랩 ROC, PR-AUC).

모든 결과 JSON은 이 모듈의 함수로 계산하고, 발표 그림은 JSON에서만 그린다(재현성 보장).
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Iterable, Sequence

import numpy as np


def wilson_ci(successes: int, total: int, z: float = 1.959963984540054) -> tuple[float, float, float]:
    """이항 비율의 Wilson 95% 신뢰구간 (rate, low, high)."""
    if total <= 0:
        return 0.0, 0.0, 0.0
    p = successes / total
    denom = 1.0 + (z * z) / total
    center = (p + (z * z) / (2.0 * total)) / denom
    half = (z * math.sqrt((p * (1.0 - p) + (z * z) / (4.0 * total)) / total)) / denom
    return float(p), float(max(0.0, center - half)), float(min(1.0, center + half))


@dataclass(frozen=True)
class BootstrapROCResult:
    auc: float
    ci_low: float
    ci_high: float
    fpr: list[float]
    tpr: list[float]
    thresholds: list[float]
    n_runs: int
    n_boot: int


def run_level_bootstrap_roc(
    y_true: Sequence[int] | np.ndarray,
    y_score: Sequence[float] | np.ndarray,
    run_ids: Sequence[str | int],
    n_boot: int = 1000,
    seed: int = 42,
) -> BootstrapROCResult:
    """프레임 독립성 위반을 피하기 위해 시행(run) 단위로 리샘플링하는 부트스트랩 ROC AUC 95% CI."""
    from sklearn.metrics import roc_auc_score, roc_curve

    yt = np.asarray(y_true, dtype=np.int32)
    ys = np.asarray(y_score, dtype=np.float64)
    rids = np.asarray(run_ids)
    uniq_runs = np.unique(rids)

    base_auc = float(roc_auc_score(yt, ys)) if len(np.unique(yt)) == 2 else float('nan')
    fpr, tpr, thr = roc_curve(yt, ys) if len(np.unique(yt)) == 2 else (np.array([0.0, 1.0]), np.array([0.0, 1.0]), np.array([1.0, 0.0]))

    # 시행별 인덱스 사전 묶기
    run_indices = [np.where(rids == r)[0] for r in uniq_runs]
    rng = np.random.default_rng(seed)
    aucs: list[float] = []
    m = len(run_indices)
    if m >= 2:
        for _ in range(n_boot):
            chosen = rng.integers(0, m, size=m)
            idx = np.concatenate([run_indices[i] for i in chosen])
            yb = yt[idx]
            if np.any(yb == 1) and np.any(yb == 0):
                aucs.append(float(roc_auc_score(yb, ys[idx])))

    if aucs:
        lo, hi = float(np.percentile(aucs, 2.5)), float(np.percentile(aucs, 97.5))
    else:
        lo, hi = base_auc, base_auc

    return BootstrapROCResult(
        auc=base_auc,
        ci_low=lo,
        ci_high=hi,
        fpr=fpr.tolist(),
        tpr=tpr.tolist(),
        thresholds=thr.tolist(),
        n_runs=m,
        n_boot=len(aucs),
    )


def compute_pr_metrics(
    y_true: Sequence[int] | np.ndarray,
    y_score: Sequence[float] | np.ndarray,
) -> dict:
    """불균형 사건(넘어짐 등)용 PR 곡선 및 PR-AUC (Saito & Rehmsmeier 2015)."""
    from sklearn.metrics import average_precision_score, precision_recall_curve

    yt = np.asarray(y_true, dtype=np.int32)
    ys = np.asarray(y_score, dtype=np.float64)
    if len(np.unique(yt)) < 2:
        return {'pr_auc': float('nan'), 'precision': [], 'recall': [], 'thresholds': []}
    prec, rec, thr = precision_recall_curve(yt, ys)
    ap = float(average_precision_score(yt, ys))
    return {
        'pr_auc': ap,
        'precision': prec.tolist(),
        'recall': rec.tolist(),
        'thresholds': thr.tolist(),
    }


@dataclass
class RunMetrics:
    run_id: str
    scenario: str
    method: str
    duration_s: float
    # 거리·방위 추정 및 추종 오차
    est_range_rms_m: float
    est_range_p95_m: float
    est_range_max_m: float
    follow_err_rms_m: float
    follow_err_mean_m: float      # 지연 편향 (+면 목표 1.1 m보다 뒤처짐)
    follow_err_p95_m: float
    bearing_rms_deg: float
    # 추적 유지 및 복귀
    lost_entries: int
    lost_per_min: float
    false_loss_rate: float        # 사용자가 실제 보이는데 HOLDING/SEARCHING/LOST인 시간 비율
    occlusion_events: int
    reacquired_within_3s: int
    reacquire_times_s: list[float]
    # 안전 최핵심: 오추종
    wrong_follow_time_ratio: float
    wrong_follow_events: int

    def to_dict(self) -> dict:
        return asdict(self)


def compute_run_metrics(
    samples: Sequence[dict],
    run_id: str,
    scenario: str,
    method: str,
    target_range_m: float = 1.1,
    wrong_follow_dist_m: float = 0.55,
    reacquire_deadline_s: float = 3.0,
) -> RunMetrics:
    """한 시행의 타임스텝 레코드 목록에서 §6 지표를 모두 계산한다.

    각 레코드 dict 필드:
      t: float [s]
      gt_range_m: float (로봇-사용자 참 수평거리)
      gt_bearing_rad: float (로봇-사용자 참 방위각)
      est_range_m: float | None (추정 수평거리, LOST면 None)
      est_bearing_rad: float | None
      state: str ('TRACKING' | 'TRACKING_MARKER' | 'TRACKING_FUSED' | 'HOLDING' | 'SEARCHING' | 'LOST')
      phase: str ('walking' | 'occluded' | 'reappeared' | ...)
      target_visible: bool
      tracked_is_distractor: bool (방해자 위치에 락된 경우 True)
    """
    if not samples:
        return RunMetrics(run_id, scenario, method, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0.0, 0.0, 0, 0, [], 0.0, 0)

    t0 = float(samples[0]['t'])
    t1 = float(samples[-1]['t'])
    duration_s = max(1e-3, t1 - t0)

    est_errs: list[float] = []
    follow_errs: list[float] = []
    brg_errs_deg: list[float] = []

    tracking_states = {'TRACKING', 'TRACKING_MARKER', 'TRACKING_FUSED'}
    lost_entries = 0
    prev_state = ''
    visible_frames = 0
    false_loss_frames = 0

    wrong_frames = 0
    wrong_events = 0
    prev_wrong = False

    # 가림 -> 재출현 재획득 추적
    in_occlusion = False
    awaiting_reacq = False
    reappear_t = 0.0
    occ_events = 0
    reacq_3s = 0
    reacq_times: list[float] = []

    for s in samples:
        t = float(s['t'])
        st = str(s['state'])
        phase = str(s.get('phase', 'walking'))
        gt_r = float(s['gt_range_m'])
        gt_b = float(s['gt_bearing_rad'])
        est_r = s.get('est_range_m')
        est_b = s.get('est_bearing_rad')
        is_tracking = st in tracking_states
        is_wrong = bool(s.get('tracked_is_distractor', False)) and is_tracking

        if phase not in ('warmup', 'occluded'):
            follow_errs.append(gt_r - target_range_m)

        if is_tracking and est_r is not None and math.isfinite(float(est_r)) and not is_wrong:
            est_errs.append(abs(float(est_r) - gt_r))
        if is_tracking and est_b is not None and math.isfinite(float(est_b)) and not is_wrong:
            diff = math.atan2(math.sin(float(est_b) - gt_b), math.cos(float(est_b) - gt_b))
            brg_errs_deg.append(abs(math.degrees(diff)))

        if st == 'LOST' and prev_state != 'LOST' and prev_state != '':
            lost_entries += 1
        prev_state = st

        if bool(s.get('target_visible', True)) and phase != 'warmup':
            visible_frames += 1
            if not is_tracking:
                false_loss_frames += 1

        if is_wrong:
            wrong_frames += 1
            if not prev_wrong:
                wrong_events += 1
        prev_wrong = is_wrong

        # 가림/시야이탈 이벤트 상태기계
        if phase == 'occluded' and not in_occlusion:
            in_occlusion = True
            awaiting_reacq = False
        elif in_occlusion and phase != 'occluded':
            in_occlusion = False
            occ_events += 1
            reappear_t = t
            awaiting_reacq = True

        if awaiting_reacq and is_tracking and not is_wrong:
            dt_re = max(0.0, t - reappear_t)
            reacq_times.append(dt_re)
            if dt_re <= reacquire_deadline_s:
                reacq_3s += 1
            awaiting_reacq = False

    def _rms(vals: list[float]) -> float:
        return float(np.sqrt(np.mean(np.square(vals)))) if vals else float('nan')

    return RunMetrics(
        run_id=run_id,
        scenario=scenario,
        method=method,
        duration_s=duration_s,
        est_range_rms_m=_rms(est_errs),
        est_range_p95_m=float(np.percentile(est_errs, 95)) if est_errs else float('nan'),
        est_range_max_m=float(np.max(est_errs)) if est_errs else float('nan'),
        follow_err_rms_m=_rms(follow_errs),
        follow_err_mean_m=float(np.mean(follow_errs)) if follow_errs else float('nan'),
        follow_err_p95_m=float(np.percentile(np.abs(follow_errs), 95)) if follow_errs else float('nan'),
        bearing_rms_deg=_rms(brg_errs_deg),
        lost_entries=lost_entries,
        lost_per_min=lost_entries / (duration_s / 60.0),
        false_loss_rate=(false_loss_frames / visible_frames) if visible_frames > 0 else 0.0,
        occlusion_events=occ_events,
        reacquired_within_3s=reacq_3s,
        reacquire_times_s=reacq_times,
        wrong_follow_time_ratio=wrong_frames / len(samples),
        wrong_follow_events=wrong_events,
    )


def aggregate_runs(runs: Sequence[RunMetrics]) -> dict:
    """동일 (scenario, method)의 여러 시행(예: 30회)을 집계해 보고용 딕셔너리를 만든다."""
    if not runs:
        return {}
    total_occ = sum(r.occlusion_events for r in runs)
    total_reacq_3s = sum(r.reacquired_within_3s for r in runs)
    reacq_rate, ci_lo, ci_hi = wilson_ci(total_reacq_3s, total_occ)
    all_re_t = [t for r in runs for t in r.reacquire_times_s]

    def _nanmean(vals: Iterable[float]) -> float:
        arr = [v for v in vals if math.isfinite(v)]
        return float(np.mean(arr)) if arr else float('nan')

    return {
        'scenario': runs[0].scenario,
        'method': runs[0].method,
        'n_runs': len(runs),
        'est_range_rms_m': _nanmean(r.est_range_rms_m for r in runs),
        'est_range_p95_m': _nanmean(r.est_range_p95_m for r in runs),
        'follow_err_rms_m': _nanmean(r.follow_err_rms_m for r in runs),
        'follow_err_bias_m': _nanmean(r.follow_err_mean_m for r in runs),
        'bearing_rms_deg': _nanmean(r.bearing_rms_deg for r in runs),
        'lost_per_min': _nanmean(r.lost_per_min for r in runs),
        'false_loss_rate': _nanmean(r.false_loss_rate for r in runs),
        'occlusion_events': total_occ,
        'reacquired_within_3s': total_reacq_3s,
        'reacquire_rate': reacq_rate,
        'reacquire_ci95_low': ci_lo,
        'reacquire_ci95_high': ci_hi,
        'reacquire_time_median_s': float(np.median(all_re_t)) if all_re_t else float('nan'),
        'reacquire_time_p90_s': float(np.percentile(all_re_t, 90)) if all_re_t else float('nan'),
        'wrong_follow_events_total': sum(r.wrong_follow_events for r in runs),
        'wrong_follow_time_ratio': _nanmean(r.wrong_follow_time_ratio for r in runs),
    }
