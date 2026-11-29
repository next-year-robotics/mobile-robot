"""ROS 비의존 2D 라이다 다리 검출기 (Arras 기하 특징 + 두 다리 쌍 매칭).

RPLIDAR C1 스캔 평면(바닥 위 0.25 m, 정강이 높이)에서 사람 다리 군집과
두 다리 쌍을 검출한다. 또한 넘어짐 보조 점수(experiment_design 4.6)를 위해
폭 0.35 m 이상의 넓은 저높이 군집(누운 몸) 검출도 제공한다.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Sequence

import numpy as np


@dataclass
class LegDetectorConfig:
    # 스캔 유효 범위 [m]
    min_range_m: float = 0.35
    max_range_m: float = 4.50
    # 차체 자체 반사 제거 박스 (base_footprint 기준)
    robot_exclude_half_x_m: float = 0.28
    robot_exclude_half_y_m: float = 0.25
    # 거리 적응형 점프 분할 문턱: jump_base + jump_range_coeff * r
    jump_base_m: float = 0.08
    jump_range_coeff: float = 0.03
    jump_max_m: float = 0.20
    # 단일 다리 군집 기하 기준 (experiment_design E2)
    min_cluster_points: int = 3
    max_cluster_points: int = 45
    min_leg_width_m: float = 0.045
    max_leg_width_m: float = 0.26
    # 선형도/원형도 제한 (긴 벽 모서리나 얇은 의자 다리 기각)
    max_std_from_centroid_m: float = 0.14
    max_linearity_ratio: float = 6.0
    # 전경 고립 판정: 양쪽 인접 광선보다 이만큼 가까워야 독립 물체로 인정
    foreground_jump_m: float = 0.12
    require_foreground_isolation: bool = True
    # 두 다리 쌍 간격 [m]
    min_pair_spacing_m: float = 0.10
    max_pair_spacing_m: float = 0.52
    # 단일 다리 후보 허용 여부 (측면 보행 시 한 다리 가림 대응)
    emit_single_legs: bool = True
    single_leg_min_width_m: float = 0.06
    single_leg_max_width_m: float = 0.22
    # 넘어짐 보조용: 넓은 군집 최소 폭 [m]
    fallen_cluster_min_width_m: float = 0.35
    fallen_cluster_max_width_m: float = 1.60


@dataclass(frozen=True)
class ClusterFeatures:
    x: float
    y: float
    range_m: float
    bearing_rad: float
    width_m: float
    std_m: float
    linearity_rms_m: float
    circularity_score: float
    point_count: int
    left_isolated: bool
    right_isolated: bool
    leg_score: float


@dataclass(frozen=True)
class LegCandidateResult:
    x: float
    y: float
    range_m: float
    bearing_rad: float
    cluster_width_m: float
    leg_spacing_m: float
    point_count: int
    is_pair: bool
    confidence: float


def scan_to_base_points(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    laser_x: float = 0.018,
    laser_y: float = -0.004,
    laser_yaw: float = 3.097959422,
    min_range_m: float = 0.05,
    max_range_m: float = 12.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """LaserScan 배열을 base_footprint (x, y)와 유효 마스크로 변환한다.

    Returns:
        (xy, r_raw, valid_mask):
            xy: shape (N, 2) base_footprint 좌표 (무효점은 NaN)
            r_raw: shape (N,) 원시 거리
            valid_mask: shape (N,) bool
    """
    r = np.asarray(ranges, dtype=np.float64)
    n = r.shape[0]
    angles = angle_min + np.arange(n, dtype=np.float64) * angle_increment
    valid = np.isfinite(r) & (r >= min_range_m) & (r <= max_range_m)

    r_safe = np.where(valid, r, 0.0)
    lx = np.where(valid, r_safe * np.cos(angles), np.nan)
    ly = np.where(valid, r_safe * np.sin(angles), np.nan)

    c = math.cos(laser_yaw)
    s = math.sin(laser_yaw)
    bx = laser_x + c * lx - s * ly
    by = laser_y + s * lx + c * ly
    return np.column_stack((bx, by)), r, valid


def segment_scan_clusters(
    xy: np.ndarray,
    ranges: np.ndarray,
    valid: np.ndarray,
    cfg: LegDetectorConfig,
) -> list[list[int]]:
    """연속된 유효 광선을 거리 적응형 점프 문턱으로 군집 분할한다."""
    n = xy.shape[0]
    if n == 0:
        return []

    clusters: list[list[int]] = []
    current: list[int] = []

    for i in range(n):
        if not valid[i]:
            if current:
                clusters.append(current)
                current = []
            continue

        x, y = float(xy[i, 0]), float(xy[i, 1])
        r_bf = math.hypot(x, y)
        if r_bf < cfg.min_range_m or r_bf > cfg.max_range_m:
            if current:
                clusters.append(current)
                current = []
            continue
        if abs(x) < cfg.robot_exclude_half_x_m and abs(y) < cfg.robot_exclude_half_y_m:
            if current:
                clusters.append(current)
                current = []
            continue

        if not current:
            current = [i]
            continue

        prev_idx = current[-1]
        # 중간에 무효 광선이 2개 이상 끼었으면 분리
        if i - prev_idx > 2:
            clusters.append(current)
            current = [i]
            continue

        dist = math.hypot(x - float(xy[prev_idx, 0]), y - float(xy[prev_idx, 1]))
        thresh = min(cfg.jump_max_m, cfg.jump_base_m + cfg.jump_range_coeff * float(ranges[i]))
        if dist <= thresh:
            current.append(i)
        else:
            clusters.append(current)
            current = [i]

    if current:
        clusters.append(current)

    # 360도 스캔 래핑 병합: 마지막 군집 끝과 첫 군집 시작이 이어지면 합친다
    if len(clusters) >= 2:
        first_idx = clusters[0][0]
        last_idx = clusters[-1][-1]
        if first_idx == 0 and last_idx == n - 1:
            dist = math.hypot(
                float(xy[first_idx, 0] - xy[last_idx, 0]),
                float(xy[first_idx, 1] - xy[last_idx, 1]),
            )
            thresh = min(
                cfg.jump_max_m,
                cfg.jump_base_m + cfg.jump_range_coeff * float(ranges[first_idx]),
            )
            if dist <= thresh:
                clusters[0] = clusters[-1] + clusters[0]
                clusters.pop()

    return clusters


def _neighbor_is_background(
    edge_idx: int,
    step: int,
    ranges: np.ndarray,
    valid: np.ndarray,
    jump_m: float,
) -> bool:
    """군집 바깥쪽 인접 광선이 배경(더 멀거나 무효)인지 판정한다."""
    n = ranges.shape[0]
    edge_r = float(ranges[edge_idx])
    for k in (1, 2):
        ni = (edge_idx + step * k) % n
        if not valid[ni]:
            return True
        if float(ranges[ni]) - edge_r >= jump_m:
            return True
        if edge_r - float(ranges[ni]) >= jump_m:
            # 바로 앞에 다른 물체가 가리고 있는 경우(부분 가림)
            return False
    return False


def extract_cluster_features(
    indices: Sequence[int],
    xy: np.ndarray,
    ranges: np.ndarray,
    valid: np.ndarray,
    cfg: LegDetectorConfig,
) -> ClusterFeatures:
    """Arras et al. (ICRA 2007) 영감 기하 특징을 계산한다."""
    pts = xy[list(indices)]
    n = pts.shape[0]
    centroid = pts.mean(axis=0)
    cx, cy = float(centroid[0]), float(centroid[1])
    range_m = math.hypot(cx, cy)
    bearing_rad = math.atan2(cy, cx)

    # 끝점 간 폭과 최대 폭
    width_end = float(np.linalg.norm(pts[-1] - pts[0]))
    centered = pts - centroid
    std_m = float(np.sqrt(np.mean(np.sum(centered * centered, axis=1))))

    # PCA 기반 선형도 및 주축 폭
    if n >= 3:
        cov = np.cov(centered.T)
        evals = np.linalg.eigvalsh(cov)
        l_small = max(0.0, float(evals[0]))
        l_large = max(1e-9, float(evals[1]))
        linearity_rms = math.sqrt(l_small)
        aspect = math.sqrt(l_large / max(l_small, 1e-6))
    else:
        linearity_rms = 0.0
        aspect = 1.0

    # 원형도 근사: 중간점이 끝점 직선에서 센서 쪽으로 볼록하게 튀어나왔는지
    if n >= 3 and width_end > 1e-4:
        p0, p1 = pts[0], pts[-1]
        v = p1 - p0
        v_norm = float(np.linalg.norm(v))
        mid = pts[n // 2]
        # 직선까지 수직 거리 (사지타)
        sagitta = abs(float((v[0] * (mid[1] - p0[1]) - v[1] * (mid[0] - p0[0])) / v_norm))
        # 이상적인 반원/원호의 사지타/현 비율은 ~0.15~0.50
        ratio = sagitta / v_norm
        circularity = max(0.0, 1.0 - abs(ratio - 0.25) / 0.35)
    else:
        circularity = 0.5

    left_iso = _neighbor_is_background(indices[0], -1, ranges, valid, cfg.foreground_jump_m)
    right_iso = _neighbor_is_background(indices[-1], +1, ranges, valid, cfg.foreground_jump_m)

    # 다리 유사도 점수 [0..1]
    width_ideal = 0.12
    width_score = max(0.0, 1.0 - abs(width_end - width_ideal) / 0.14)
    iso_score = 1.0 if (left_iso and right_iso) else (0.5 if (left_iso or right_iso) else 0.0)
    lin_penalty = 1.0 if aspect <= cfg.max_linearity_ratio else max(0.0, 1.0 - (aspect - cfg.max_linearity_ratio) / 6.0)
    leg_score = float(np.clip(0.45 * width_score + 0.30 * iso_score + 0.25 * (0.5 * circularity + 0.5 * lin_penalty), 0.0, 1.0))

    return ClusterFeatures(
        x=cx,
        y=cy,
        range_m=range_m,
        bearing_rad=bearing_rad,
        width_m=width_end,
        std_m=std_m,
        linearity_rms_m=linearity_rms,
        circularity_score=circularity,
        point_count=n,
        left_isolated=left_iso,
        right_isolated=right_iso,
        leg_score=leg_score,
    )


class LegDetector:
    """규칙 + 기하 특징 기반 2D 라이다 다리 검출기."""

    def __init__(self, config: LegDetectorConfig | None = None) -> None:
        self.config = config or LegDetectorConfig()

    def detect_from_scan(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        laser_x: float = 0.018,
        laser_y: float = -0.004,
        laser_yaw: float = 3.097959422,
    ) -> list[LegCandidateResult]:
        xy, r_raw, valid = scan_to_base_points(
            ranges, angle_min, angle_increment,
            laser_x=laser_x, laser_y=laser_y, laser_yaw=laser_yaw,
        )
        return self.detect_from_points(xy, r_raw, valid)

    def detect_from_points(
        self,
        xy: np.ndarray,
        ranges: np.ndarray,
        valid: np.ndarray,
    ) -> list[LegCandidateResult]:
        cfg = self.config
        raw_clusters = segment_scan_clusters(xy, ranges, valid, cfg)
        leg_clusters: list[ClusterFeatures] = []

        for idxs in raw_clusters:
            n = len(idxs)
            if n < cfg.min_cluster_points or n > cfg.max_cluster_points:
                continue
            feat = extract_cluster_features(idxs, xy, ranges, valid, cfg)
            if feat.width_m < cfg.min_leg_width_m or feat.width_m > cfg.max_leg_width_m:
                continue
            if feat.std_m > cfg.max_std_from_centroid_m:
                continue
            if cfg.require_foreground_isolation and not (feat.left_isolated or feat.right_isolated):
                continue
            leg_clusters.append(feat)

        return self._pair_legs(leg_clusters)

    def detect_wide_clusters(
        self,
        xy: np.ndarray,
        ranges: np.ndarray,
        valid: np.ndarray,
    ) -> list[ClusterFeatures]:
        """넘어짐 보조 지표용: 폭 0.35 m 이상의 전경 고립 군집을 반환한다."""
        cfg = self.config
        raw_clusters = segment_scan_clusters(xy, ranges, valid, cfg)
        wide: list[ClusterFeatures] = []
        for idxs in raw_clusters:
            if len(idxs) < 5:
                continue
            feat = extract_cluster_features(idxs, xy, ranges, valid, cfg)
            if cfg.fallen_cluster_min_width_m <= feat.width_m <= cfg.fallen_cluster_max_width_m:
                if feat.left_isolated or feat.right_isolated:
                    wide.append(feat)
        return wide

    def _pair_legs(self, clusters: list[ClusterFeatures]) -> list[LegCandidateResult]:
        cfg = self.config
        m = len(clusters)
        pair_edges: list[tuple[float, int, int]] = []
        for i in range(m):
            for j in range(i + 1, m):
                d = math.hypot(clusters[i].x - clusters[j].x, clusters[i].y - clusters[j].y)
                if cfg.min_pair_spacing_m <= d <= cfg.max_pair_spacing_m:
                    pair_edges.append((d, i, j))
        pair_edges.sort(key=lambda item: item[0])

        used: set[int] = set()
        results: list[LegCandidateResult] = []
        for d, i, j in pair_edges:
            if i in used or j in used:
                continue
            used.add(i)
            used.add(j)
            a, b = clusters[i], clusters[j]
            mx = 0.5 * (a.x + b.x)
            my = 0.5 * (a.y + b.y)
            spacing_score = max(0.0, 1.0 - abs(d - 0.24) / 0.30)
            conf = float(np.clip(0.5 * (a.leg_score + b.leg_score) * 0.75 + 0.25 * spacing_score, 0.0, 1.0))
            results.append(LegCandidateResult(
                x=mx,
                y=my,
                range_m=math.hypot(mx, my),
                bearing_rad=math.atan2(my, mx),
                cluster_width_m=0.5 * (a.width_m + b.width_m),
                leg_spacing_m=d,
                point_count=a.point_count + b.point_count,
                is_pair=True,
                confidence=conf,
            ))

        if cfg.emit_single_legs:
            for i, c in enumerate(clusters):
                if i in used:
                    continue
                if not (cfg.single_leg_min_width_m <= c.width_m <= cfg.single_leg_max_width_m):
                    continue
                if not (c.left_isolated and c.right_isolated):
                    continue
                results.append(LegCandidateResult(
                    x=c.x,
                    y=c.y,
                    range_m=c.range_m,
                    bearing_rad=c.bearing_rad,
                    cluster_width_m=c.width_m,
                    leg_spacing_m=0.0,
                    point_count=c.point_count,
                    is_pair=False,
                    confidence=float(np.clip(0.65 * c.leg_score, 0.0, 1.0)),
                ))

        results.sort(key=lambda r: (not r.is_pair, -r.confidence, r.range_m))
        return results
