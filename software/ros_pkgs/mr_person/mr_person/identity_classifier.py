"""신원 판정 이진 분류기 (experiment_design 4.3, 6절, E3).

후보 하나마다 6개 특징(f1~f6)으로 "이 후보가 사용자일 확률 p"를 낸다.
1차 분류기는 해석 가능한 로지스틱 회귀이며, 동작점 τ는 검증셋에서
비용비 C_FP = 10·C_FN을 최소화하도록 정한다(3배·30배 민감도 분석 포함).
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np

FEATURE_NAMES = (
    'f1_reid_sim',
    'f2_mahalanobis2',
    'f3_cam_lidar_bearing_diff',
    'f4_time_since_aruco_s',
    'f5_truncation_ratio',
    'f6_lower_color_sim',
)


@dataclass(frozen=True)
class CandidateFeatures:
    f1_reid_sim: float                # 코사인 유사도 [-1..1]
    f2_mahalanobis2: float            # 칼만 예측 대비 마할라노비스 거리^2 (상한 25)
    f3_cam_lidar_diff_rad: float      # 카메라-라이다 방위차 [rad] (상한 1.0)
    f4_time_since_aruco_s: float      # 아루코 마지막 확인 경과 [s] (상한 30)
    f5_truncation_ratio: float        # 화면 잘림 비율 [0..1]
    f6_lower_color_sim: float         # 하의 색 히스토그램 유사도 [0..1]
    aruco_confirmed: bool = False     # 아루코 ID 0 일치 시 p = 1.0 고정

    def to_vector(self) -> np.ndarray:
        return np.array([
            float(np.clip(self.f1_reid_sim, -1.0, 1.0)),
            float(np.clip(self.f2_mahalanobis2, 0.0, 25.0)),
            float(np.clip(self.f3_cam_lidar_diff_rad, 0.0, 1.0)),
            float(np.clip(self.f4_time_since_aruco_s, 0.0, 30.0)),
            float(np.clip(self.f5_truncation_ratio, 0.0, 1.0)),
            float(np.clip(self.f6_lower_color_sim, 0.0, 1.0)),
        ], dtype=np.float64)


@dataclass
class IdentityClassifierParams:
    """표준화 + 로지스틱 회귀 파라미터. JSON 직렬화로 ROS 노드와 오프라인 학습을 연결한다."""

    # 초기 보수적 기본값 (실물 E3 세션 학습 전 사전 가중치)
    mean: tuple[float, ...] = (0.55, 3.0, 0.15, 2.0, 0.35, 0.65)
    scale: tuple[float, ...] = (0.20, 4.0, 0.20, 4.0, 0.30, 0.20)
    weights: tuple[float, ...] = (2.20, -1.35, -0.75, -0.30, -0.20, 0.85)
    bias: float = -0.35
    tau_track: float = 0.65     # TRACKING_FUSED 유지 문턱 (FPR<=1% 목표)
    tau_reacquire: float = 0.80 # LOST/SEARCHING 재획득 문턱 (5프레임 연속)

    def save(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps({
            'feature_names': list(FEATURE_NAMES),
            'mean': list(self.mean),
            'scale': list(self.scale),
            'weights': list(self.weights),
            'bias': self.bias,
            'tau_track': self.tau_track,
            'tau_reacquire': self.tau_reacquire,
        }, indent=2, ensure_ascii=False))

    @classmethod
    def load(cls, path: str | Path) -> 'IdentityClassifierParams':
        data = json.loads(Path(path).read_text())
        return cls(
            mean=tuple(float(v) for v in data['mean']),
            scale=tuple(float(v) for v in data['scale']),
            weights=tuple(float(v) for v in data['weights']),
            bias=float(data['bias']),
            tau_track=float(data['tau_track']),
            tau_reacquire=float(data['tau_reacquire']),
        )


def _sigmoid(z: float) -> float:
    if z >= 0.0:
        ez = math.exp(-z)
        return 1.0 / (1.0 + ez)
    ez = math.exp(z)
    return ez / (1.0 + ez)


class IdentityClassifier:
    """6특징 로지스틱 회귀 신원 판정기 (아루코 확인 시 p=1.0 고정)."""

    def __init__(self, params: IdentityClassifierParams | None = None) -> None:
        self.params = params or IdentityClassifierParams()

    def predict_proba(self, features: CandidateFeatures) -> float:
        if features.aruco_confirmed:
            return 1.0
        x = features.to_vector()
        mean = np.asarray(self.params.mean, dtype=np.float64)
        scale = np.maximum(np.asarray(self.params.scale, dtype=np.float64), 1e-6)
        w = np.asarray(self.params.weights, dtype=np.float64)
        z = float(np.dot((x - mean) / scale, w) + self.params.bias)
        return _sigmoid(z)

    def predict_proba_batch(self, X: np.ndarray) -> np.ndarray:
        X = np.asarray(X, dtype=np.float64)
        mean = np.asarray(self.params.mean, dtype=np.float64)
        scale = np.maximum(np.asarray(self.params.scale, dtype=np.float64), 1e-6)
        w = np.asarray(self.params.weights, dtype=np.float64)
        z = ((X - mean) / scale) @ w + self.params.bias
        z = np.clip(z, -60.0, 60.0)
        return 1.0 / (1.0 + np.exp(-z))

    @classmethod
    def fit(
        cls,
        X_train: np.ndarray,
        y_train: np.ndarray,
        X_val: np.ndarray | None = None,
        y_val: np.ndarray | None = None,
        c_fp: float = 10.0,
        c_fn: float = 1.0,
        reg_c: float = 1.0,
    ) -> 'IdentityClassifier':
        """로지스틱 회귀를 학습하고 검증셋에서 비용 최소 동작점 τ를 선택한다."""
        from sklearn.linear_model import LogisticRegression
        from sklearn.preprocessing import StandardScaler

        X_tr = np.asarray(X_train, dtype=np.float64)
        y_tr = np.asarray(y_train, dtype=np.int32)
        scaler = StandardScaler()
        Xs = scaler.fit_transform(X_tr)
        model = LogisticRegression(C=reg_c, max_iter=1000, class_weight='balanced')
        model.fit(Xs, y_tr)

        params = IdentityClassifierParams(
            mean=tuple(float(v) for v in scaler.mean_),
            scale=tuple(float(v) for v in np.where(scaler.scale_ > 1e-6, scaler.scale_, 1.0)),
            weights=tuple(float(v) for v in model.coef_[0]),
            bias=float(model.intercept_[0]),
        )
        clf = cls(params)
        if X_val is not None and y_val is not None and len(y_val) > 0:
            probs = clf.predict_proba_batch(X_val)
            op = select_cost_optimal_threshold(y_val, probs, c_fp=c_fp, c_fn=c_fn)
            op_strict = select_cost_optimal_threshold(y_val, probs, c_fp=c_fp * 3.0, c_fn=c_fn)
            clf.params.tau_track = op.threshold
            clf.params.tau_reacquire = max(op.threshold, op_strict.threshold)
        return clf


@dataclass(frozen=True)
class OperatingPoint:
    threshold: float
    tpr: float
    fpr: float
    expected_cost: float
    c_fp: float
    c_fn: float


def select_cost_optimal_threshold(
    y_true: Sequence[int] | np.ndarray,
    y_prob: Sequence[float] | np.ndarray,
    c_fp: float = 10.0,
    c_fn: float = 1.0,
) -> OperatingPoint:
    """기대 비용 C_FP·FPR·N_neg + C_FN·(1-TPR)·N_pos 를 최소화하는 τ를 고른다 (설계서 6절)."""
    yt = np.asarray(y_true, dtype=np.int32)
    yp = np.asarray(y_prob, dtype=np.float64)
    n_pos = int(np.sum(yt == 1))
    n_neg = int(np.sum(yt == 0))
    if n_pos == 0 or n_neg == 0:
        return OperatingPoint(0.5, 0.0, 0.0, 0.0, c_fp, c_fn)

    candidates = np.unique(np.concatenate(([0.0, 1.0], np.linspace(0.01, 0.99, 199), yp)))
    best: OperatingPoint | None = None
    for tau in candidates:
        pred = yp >= tau
        tp = int(np.sum(pred & (yt == 1)))
        fp = int(np.sum(pred & (yt == 0)))
        tpr = tp / n_pos
        fpr = fp / n_neg
        cost = c_fp * fpr * n_neg + c_fn * (1.0 - tpr) * n_pos
        if best is None or cost < best.expected_cost - 1e-12 or (
            abs(cost - best.expected_cost) <= 1e-12 and tau > best.threshold
        ):
            best = OperatingPoint(
                threshold=float(tau),
                tpr=float(tpr),
                fpr=float(fpr),
                expected_cost=float(cost),
                c_fp=c_fp,
                c_fn=c_fn,
            )
    assert best is not None
    return best


def sensitivity_operating_points(
    y_true: Sequence[int] | np.ndarray,
    y_prob: Sequence[float] | np.ndarray,
    ratios: Iterable[float] = (3.0, 10.0, 30.0),
) -> list[OperatingPoint]:
    """비용비 3배·10배·30배에 따른 동작점 민감도 분석 (설계서 6절)."""
    return [select_cost_optimal_threshold(y_true, y_prob, c_fp=r, c_fn=1.0) for r in ratios]
