"""카메라 시야 기하, 넘어짐 보조 감지기, E4b 앞먹임 제어기 단위 테스트."""
import math
import numpy as np

from mr_aruco.tracking import PlanarPose
from mr_person.ekf_fusion import STATE_HOLDING, STATE_TRACKING_MARKER
from mr_person.fall_detector import FallConfig, FallDetector, FallInputs
from mr_person.follow_control_ff import FeedforwardFollowConfig, FeedforwardFollowController
from mr_person.person_geometry import CameraGeometry, RANGE_FOOT, RANGE_WIDTH


def test_camera_geometry_matches_p0_equations():
    # 설계서 3절 수치(cam_z=0.410, pitch=0) 검증: 바닥 최소 거리 약 1.23 m, 1.1 m 상단 약 0.87 m
    g_design = CameraGeometry(cam_z_m=0.410, cam_pitch_rad=0.0)
    assert abs(g_design.floor_visible_min_distance_m() - 1.23) < 0.03
    _, z_top = g_design.vertical_band_at_distance(1.1)
    assert abs(z_top - 0.874) < 0.02

    # 발 투영 vs 근거리 폭 추정 분기 확인
    r_far, b_far, src_far = g_design.bbox_to_range_bearing(560, 120, 760, 620)
    assert src_far == RANGE_FOOT and r_far > 1.2
    r_near, b_near, src_near = g_design.bbox_to_range_bearing(420, 0, 860, 718)
    assert src_near == RANGE_WIDTH and 0.6 < r_near < 2.0


def test_fall_detector_triggers_on_persistent_fall_and_ignores_brief_bend():
    fd = FallDetector(FallConfig(score_threshold=0.55, persist_s=1.0))

    # 1) 정상 서 있음: pose 트리거 꺼짐
    out = fd.update(FallInputs(timestamp_s=0.0, fusion_state=STATE_TRACKING_MARKER, bbox_xyxy=(500, 100, 700, 680)))
    assert not out.pose_trigger
    assert not out.fall_suspected

    # 2) 짧은 숙이기(0.4 s) -> fall_suspected 안 떠야 함
    for k in range(4):
        out = fd.update(FallInputs(timestamp_s=1.0 + k * 0.1, fusion_state=STATE_TRACKING_MARKER, bbox_xyxy=(450, 420, 750, 680)))
    assert not out.fall_suspected

    # 회복
    for k in range(25):
        fd.update(FallInputs(timestamp_s=1.5 + k * 0.1, fusion_state=STATE_TRACKING_MARKER, bbox_xyxy=(500, 100, 700, 680)))

    # 3) 실제 넘어짐: 가로세로비 역전 + 라이다 넓은 군집 1.5초 유지 -> fall_suspected True
    for k in range(16):
        out = fd.update(FallInputs(
            timestamp_s=5.0 + k * 0.1,
            fusion_state=STATE_HOLDING,
            bbox_xyxy=(350, 500, 850, 700),
            legs_present_near_target=False,
            wide_cluster_width_m=0.65,
        ))
    assert out.pose_trigger
    assert out.fall_suspected


def test_feedforward_eliminates_steady_state_lag():
    ctrl = FeedforwardFollowController(FeedforwardFollowConfig(target_range_m=1.1, k_range=0.6, k_ff=1.0))
    # 사람이 정확히 목표 거리(1.1 m)에서 0.20 m/s로 전진 중일 때:
    # 일반 P 제어는 v=0이지만, 앞먹임 제어기는 v=0.20 m/s를 내어 지연을 없앤다!
    pose = PlanarPose(x=1.1, y=0.0, yaw=math.pi)
    for k in range(30):
        t = k * 0.05
        cmd = ctrl.step_with_velocity(pose, t, t, target_vx_bf=0.20)
    assert abs(cmd.v - 0.20) < 0.01
