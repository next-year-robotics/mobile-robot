"""마커 마스킹, 장·단기 갤러리, 로지스틱 신원 분류기 및 비용 기반 ROC 동작점 단위 테스트."""
import numpy as np

from mr_person.identity_classifier import (
    CandidateFeatures,
    IdentityClassifier,
    select_cost_optimal_threshold,
    sensitivity_operating_points,
)
from mr_person.reid_gallery import (
    compute_lower_body_hsv_hist,
    histogram_similarity,
    mask_aruco_regions,
    TargetAppearanceGallery,
)


def test_marker_masking_removes_black_white_pattern():
    # 균일한 파란 셔츠 배경 위에 흑백 ArUco 패턴 그리기
    img = np.full((200, 200, 3), (180, 100, 40), dtype=np.uint8)
    img[70:130, 70:130] = 0
    img[80:100, 80:100] = 255
    quad = np.array([[70, 70], [130, 70], [130, 130], [70, 130]], dtype=np.float32)

    masked, did_mask = mask_aruco_regions(img, [quad], pad_ratio=0.15)
    assert did_mask is True
    # 마커 중심부 픽셀이 흑/백(0/255)이 아니라 주변 평균색(180, 100, 40) 근처여야 함
    patch = masked[75:125, 75:125]
    assert np.all(np.abs(patch.astype(float) - np.array([180, 100, 40])) < 5.0)


def test_gallery_short_long_and_color_similarity():
    gal = TargetAppearanceGallery()
    rng = np.random.default_rng(42)
    e_user = rng.normal(size=64).astype(np.float32)
    e_user /= np.linalg.norm(e_user)
    e_other = -e_user

    crop_blue = np.full((120, 60, 3), (200, 60, 30), dtype=np.uint8)
    crop_red = np.full((120, 60, 3), (30, 40, 220), dtype=np.uint8)
    h_blue = compute_lower_body_hsv_hist(crop_blue)
    h_red = compute_lower_body_hsv_hist(crop_red)
    assert histogram_similarity(h_blue, h_blue) > 0.99
    assert histogram_similarity(h_blue, h_red) < 0.25

    gal.add_confirmed(e_user, h_blue, timestamp_s=1.0)
    f1_pos, f6_pos = gal.query(e_user, h_blue, now_s=1.5)
    f1_neg, f6_neg = gal.query(e_other, h_red, now_s=1.5)
    assert f1_pos > 0.98 and f6_pos > 0.98
    assert f1_neg < -0.9 and f6_neg < 0.25


def test_cost_optimal_threshold_respects_fp_penalty():
    rng = np.random.default_rng(7)
    # 양성 300개(높은 유사도, 낮은 마할라노비스), 음성 300개(낮은 유사도, 높은 마할라노비스)
    X_pos = np.column_stack([
        rng.normal(0.82, 0.08, 300),
        rng.uniform(0.1, 3.0, 300),
        rng.uniform(0.0, 0.12, 300),
        rng.uniform(0.0, 3.0, 300),
        rng.uniform(0.0, 0.5, 300),
        rng.normal(0.85, 0.07, 300),
    ])
    X_neg = np.column_stack([
        rng.normal(0.35, 0.12, 300),
        rng.uniform(2.5, 15.0, 300),
        rng.uniform(0.15, 0.8, 300),
        rng.uniform(0.0, 10.0, 300),
        rng.uniform(0.0, 0.5, 300),
        rng.normal(0.40, 0.15, 300),
    ])
    X = np.vstack([X_pos, X_neg])
    y = np.array([1] * 300 + [0] * 300)

    clf = IdentityClassifier.fit(X[:400], y[:400], X[400:], y[400:], c_fp=10.0, c_fn=1.0)
    probs = clf.predict_proba_batch(X[400:])
    ops = sensitivity_operating_points(y[400:], probs, ratios=(3.0, 10.0, 30.0))
    # 비용비가 커질수록 문턱이 올라가거나 FPR이 낮아져야 함
    assert ops[2].fpr <= ops[0].fpr + 1e-6
    assert ops[1].fpr <= 0.05

    # 아루코 확인 시 p=1.0 고정
    p_anchor = clf.predict_proba(CandidateFeatures(0.0, 20.0, 1.0, 10.0, 1.0, 0.0, aruco_confirmed=True))
    assert p_anchor == 1.0
