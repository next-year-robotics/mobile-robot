"""tracking_eval 지표·통계·플롯 단위 테스트."""
from pathlib import Path
import numpy as np

from tracking_eval.eval_stage_a import run_closed_loop_episode
from tracking_eval.metrics import compute_pr_metrics, run_level_bootstrap_roc, wilson_ci
from tracking_eval.plots import plot_p0_fov_map


def test_wilson_ci_matches_experiment_design_numbers():
    # 설계서 §6: 9/10 -> 0.60~0.98, 27/30 -> 0.74~0.97
    r1, lo1, hi1 = wilson_ci(9, 10)
    assert abs(r1 - 0.9) < 1e-6
    assert 0.58 <= lo1 <= 0.62 and 0.96 <= hi1 <= 0.99
    r2, lo2, hi2 = wilson_ci(27, 30)
    assert 0.73 <= lo2 <= 0.76 and 0.96 <= hi2 <= 0.98


def test_run_level_bootstrap_roc_and_pr():
    rng = np.random.default_rng(1)
    y_true = np.array([1] * 100 + [0] * 100)
    y_score = np.concatenate([rng.normal(0.85, 0.1, 100), rng.normal(0.25, 0.1, 100)])
    run_ids = [f'r{i % 10}' for i in range(200)]
    res = run_level_bootstrap_roc(y_true, y_score, run_ids, n_boot=200)
    assert res.auc > 0.95
    assert res.ci_low <= res.auc <= res.ci_high

    pr = compute_pr_metrics(y_true, y_score)
    assert pr['pr_auc'] > 0.95


def test_stage_a_fusion_beats_baseline_on_turn_and_occlusion():
    b_s4 = run_closed_loop_episode('S4', 'baseline', seed=0)
    f_s4 = run_closed_loop_episode('S4', 'fusion', seed=0)
    assert f_s4.false_loss_rate < b_s4.false_loss_rate

    b_s7 = run_closed_loop_episode('S7', 'baseline', seed=1, occ_duration_s=3.0)
    f_s7 = run_closed_loop_episode('S7', 'fusion', seed=1, occ_duration_s=3.0)
    assert f_s7.reacquired_within_3s >= b_s7.reacquired_within_3s
    assert f_s7.wrong_follow_events == 0


def test_p0_fov_plot_generates_png(tmp_path: Path):
    out = plot_p0_fov_map(tmp_path / 'fov.png', cam_z_m=0.435, cam_pitch_deg=0.0)
    assert out.exists() and out.stat().st_size > 10_000
