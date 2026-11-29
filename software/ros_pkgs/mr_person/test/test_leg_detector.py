"""2D 라이다 다리 검출기 단위 테스트."""
import math
import numpy as np

from mr_person.leg_detector import LegDetector, LegDetectorConfig


def _simulate_scan(circles, wall_x=5.0, n_rays=480):
    """2D 원형 물체(x, y, radius)와 뒤쪽 벽에 대한 이상적인 360도 스캔 생성 (base_footprint 기준)."""
    angle_min = -math.pi
    angle_inc = 2.0 * math.pi / n_rays
    ranges = np.full(n_rays, 8.0, dtype=np.float64)

    for i in range(n_rays):
        ang = angle_min + i * angle_inc
        dx, dy = math.cos(ang), math.sin(ang)
        best = 8.0
        if dx > 1e-4:
            t_wall = wall_x / dx
            if 0.1 < t_wall < best:
                best = t_wall
        for cx, cy, rad in circles:
            # ray-circle intersection: ||t*d - c||^2 = rad^2
            b = -(dx * cx + dy * cy)
            c = cx * cx + cy * cy - rad * rad
            disc = b * b - c
            if disc >= 0.0:
                t = -b - math.sqrt(disc)
                if 0.1 < t < best:
                    best = t
        ranges[i] = best
    return ranges, angle_min, angle_inc


def test_detects_human_leg_pair_at_target_distances():
    det = LegDetector(LegDetectorConfig())
    for dist in (0.8, 1.1, 1.8, 2.5):
        # 두 다리: 반지름 0.06 m (폭 0.12 m), 간격 0.24 m
        ranges, amin, ainc = _simulate_scan([
            (dist, -0.12, 0.06),
            (dist, +0.12, 0.06),
        ])
        cands = det.detect_from_scan(ranges, amin, ainc, laser_x=0.0, laser_y=0.0, laser_yaw=0.0)
        pairs = [c for c in cands if c.is_pair]
        assert len(pairs) == 1, f'dist={dist}m pairs={pairs}'
        assert abs(pairs[0].x - dist) < 0.08
        assert abs(pairs[0].y) < 0.06
        assert 0.18 <= pairs[0].leg_spacing_m <= 0.30


def test_rejects_flat_wall_and_wide_furniture():
    det = LegDetector(LegDetectorConfig())
    # 반지름 0.45 m 원기둥(폭 ~0.9 m 가구) + 뒤 벽 -> 다리 후보 없어야 함
    ranges, amin, ainc = _simulate_scan([(1.5, 0.0, 0.45)])
    cands = det.detect_from_scan(ranges, amin, ainc, laser_x=0.0, laser_y=0.0, laser_yaw=0.0)
    assert len(cands) == 0


def test_detects_wide_fallen_cluster():
    det = LegDetector(LegDetectorConfig())
    # 바닥에 누운 사람 몸통 근사 (반지름 0.30 m -> 폭 > 0.35 m)
    ranges, amin, ainc = _simulate_scan([(1.5, 0.0, 0.30)])
    from mr_person.leg_detector import scan_to_base_points
    xy, r_raw, valid = scan_to_base_points(ranges, amin, ainc, 0.0, 0.0, 0.0)
    wide = det.detect_wide_clusters(xy, r_raw, valid)
    assert len(wide) == 1
    assert wide[0].width_m >= 0.35
