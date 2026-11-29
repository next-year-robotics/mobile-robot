"""EKF 다중센서 퓨전, 5상태 머신, 5프레임 재획득 및 오추종 거부 단위 테스트."""
import math
import numpy as np

from mr_aruco.follow_control import FollowConfig, FollowController
from mr_person.ekf_fusion import (
    ArucoObs,
    EKFFusionTracker,
    FusionConfig,
    LegObs,
    PersonObs,
    RobotPose2D,
    STATE_HOLDING,
    STATE_LOST,
    STATE_SEARCHING,
    STATE_TRACKING_FUSED,
    STATE_TRACKING_MARKER,
)
from mr_person.person_geometry import RANGE_FOOT


def test_marker_to_fused_to_hold_to_search_to_reacquire_lifecycle():
    tracker = EKFFusionTracker(FusionConfig(reacquire_consecutive_frames=5))
    robot = RobotPose2D(0.0, 0.0, 0.0)
    follow = FollowController(FollowConfig(target_range_m=1.1))

    # 1) 아루코로 초기 락 -> TRACKING_MARKER
    for i in range(10):
        t = i * 0.05
        out = tracker.step(t, robot, aruco=ArucoObs(x=1.5, y=0.0, yaw=math.pi))
    assert out.state == STATE_TRACKING_MARKER
    assert abs(out.est_x_odom - 1.5) < 0.05

    # 2) 사용자가 돌아서서 마커 사라짐, 사람+라이다는 보임 -> TRACKING_FUSED 유지
    for i in range(10, 30):
        t = i * 0.05
        p_obs = PersonObs(
            bearing_rad=0.05, range_m=1.6, range_source=RANGE_FOOT,
            reid_sim_override=0.88, lower_color_sim_override=0.90,
        )
        l_obs = LegObs(x=1.6, y=0.08, is_pair=True)
        out = tracker.step(t, robot, aruco=None, persons=[p_obs], legs=[l_obs])
    assert out.state == STATE_TRACKING_FUSED
    assert out.used_person and out.used_lidar

    # 3) 문 뒤로 완전 사라짐: 0.5 s 뒤 HOLDING, 1.3 s 뒤 SEARCHING
    out_hold = tracker.step(t + 0.6, robot)
    assert out_hold.state == STATE_HOLDING
    assert out_hold.compat_status == 'HOLDING'

    out_search = tracker.step(t + 1.5, robot)
    assert out_search.state == STATE_SEARCHING
    # SEARCHING 중 follow 제어기에 넣으면 전진 속도 v는 정확히 0이어야 함(제자리 회전 전용!)
    cmd = follow.step(out_search.track_pose_bf, out_search.compat_stamp_s, t + 1.5)
    assert cmd.v == 0.0

    # 4) 방해자(낮은 ReID 유사도)는 5프레임 연속 나와도 절대 재획득 금지 (오추종 0!)
    t_base = t + 2.0
    for k in range(10):
        tk = t_base + k * 0.05
        impostor = PersonObs(
            bearing_rad=0.4, range_m=1.5, range_source=RANGE_FOOT,
            reid_sim_override=0.20, lower_color_sim_override=0.25,
        )
        out_imp = tracker.step(tk, robot, persons=[impostor])
        assert out_imp.state == STATE_SEARCHING
        assert out_imp.reacquire_streak == 0

    # 5) 실제 사용자(높은 ReID 유사도) 4프레임까지는 아직 SEARCHING, 5프레임째 복귀!
    t_re = tk + 0.05
    for k in range(5):
        tk = t_re + k * 0.05
        user_obs = PersonObs(
            bearing_rad=0.06, range_m=1.6, range_source=RANGE_FOOT,
            reid_sim_override=0.92, lower_color_sim_override=0.92,
        )
        out_re = tracker.step(tk, robot, persons=[user_obs])
        if k < 4:
            assert out_re.state == STATE_SEARCHING
        else:
            assert out_re.state == STATE_TRACKING_FUSED

    # 6) 12초 완전 소실 -> LOST
    out_lost = tracker.step(tk + 12.0, robot)
    assert out_lost.state == STATE_LOST
    assert out_lost.track_pose_bf is None


def test_lidar_never_reacquires_from_searching_without_camera():
    tracker = EKFFusionTracker()
    robot = RobotPose2D(0.0, 0.0, 0.0)
    tracker.step(0.0, robot, aruco=ArucoObs(x=1.5, y=0.0, yaw=math.pi))
    out = tracker.step(1.5, robot)
    assert out.state == STATE_SEARCHING
    # 라이다 다리만 계속 들어와도 신원 없이 SEARCHING에서 복귀하면 안 됨
    for k in range(10):
        out = tracker.step(1.6 + k * 0.05, robot, legs=[LegObs(x=1.5, y=0.0, is_pair=True)])
        assert out.state == STATE_SEARCHING


def test_rejected_camera_distractor_blocks_its_lidar_legs():
    tracker = EKFFusionTracker()
    robot = RobotPose2D(0.0, 0.0, 0.0)
    # 사용자 초기 락 (1.5, 0.0)
    for k in range(5):
        tracker.step(k * 0.05, robot, aruco=ArucoObs(x=1.5, y=0.0, yaw=math.pi))
    # 방해자가 앞을 가로지름: 카메라는 낮은 ReID로 기각, 같은 방위에 방해자 라이다 다리가 들어옴
    distractor_p = PersonObs(
        bearing_rad=0.02, range_m=1.1, range_source=RANGE_FOOT,
        reid_sim_override=0.18, lower_color_sim_override=0.20,
    )
    distractor_leg = LegObs(x=1.1, y=0.02, is_pair=True)
    out = tracker.step(0.30, robot, aruco=None, persons=[distractor_p], legs=[distractor_leg])
    # 방해자 다리가 EKF를 오염시키지 않아야 함
    assert not out.used_lidar
    assert not out.used_person
    assert abs(out.est_x_odom - 1.5) < 0.08

