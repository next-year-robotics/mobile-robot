"""다중센서 칼만 퓨전 ROS 2 노드 (`/target_track` MarkerTrack 호환 + `/target_fusion/debug`)."""
from __future__ import annotations

import math
from pathlib import Path
from typing import Optional

from aruco_opencv_msgs.msg import ArucoDetection
from mr_aruco.tracking import marker_normal_yaw, scale_point_from_origin
from mr_aruco_msgs.msg import MarkerTrack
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
from mr_person.fall_detector import FallConfig, FallDetector, FallInputs
from mr_person.identity_classifier import IdentityClassifier, IdentityClassifierParams
from mr_person_msgs.msg import LegCandidateArray, PersonCandidateArray, TargetFusionDebug
from nav_msgs.msg import Odometry
from builtin_interfaces.msg import Time as TimeMsg
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

STATE_TO_DEBUG = {
    STATE_TRACKING_MARKER: TargetFusionDebug.STATE_TRACKING_MARKER,
    STATE_TRACKING_FUSED: TargetFusionDebug.STATE_TRACKING_FUSED,
    STATE_HOLDING: TargetFusionDebug.STATE_HOLDING,
    STATE_SEARCHING: TargetFusionDebug.STATE_SEARCHING,
    STATE_LOST: TargetFusionDebug.STATE_LOST,
}

COMPAT_TO_MARKER_STATUS = {
    'LOST': MarkerTrack.STATUS_LOST,
    'TRACKING': MarkerTrack.STATUS_TRACKING,
    'HOLDING': MarkerTrack.STATUS_HOLDING,
}


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _sec_to_stamp(t_s: float) -> TimeMsg:
    msg = TimeMsg()
    sec = int(math.floor(max(0.0, t_s)))
    nsec = int(round((max(0.0, t_s) - sec) * 1e9))
    if nsec >= 1_000_000_000:
        sec += 1
        nsec -= 1_000_000_000
    msg.sec = sec
    msg.nanosec = nsec
    return msg


def _odom_to_robot_pose(msg: Odometry) -> RobotPose2D:
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return RobotPose2D(x=float(p.x), y=float(p.y), yaw=yaw)


class TargetFusionNode(Node):
    def __init__(self) -> None:
        super().__init__('target_fusion')

        self.declare_parameter('target_marker_id', 0)
        self.declare_parameter('output_frame', 'base_footprint')
        self.declare_parameter('pnp_translation_scale', 0.960729786)
        self.declare_parameter('camera_origin_xyz_m', [0.250, 0.000, 0.435])
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('classifier_params_path', '')
        self.declare_parameter('use_person', True)
        self.declare_parameter('use_lidar', True)
        self.declare_parameter('search_virtual_range_m', 1.1)
        self.declare_parameter('max_search_s', 10.0)
        self.declare_parameter('reacquire_consecutive_frames', 5)

        self.target_id = int(self.get_parameter('target_marker_id').value)
        self.output_frame = str(self.get_parameter('output_frame').value)
        self.pnp_scale = float(self.get_parameter('pnp_translation_scale').value)
        cam_orig = self.get_parameter('camera_origin_xyz_m').value
        self.camera_origin = (float(cam_orig[0]), float(cam_orig[1]), float(cam_orig[2]))

        clf_path = str(self.get_parameter('classifier_params_path').value)
        if clf_path and Path(clf_path).exists():
            clf = IdentityClassifier(IdentityClassifierParams.load(clf_path))
            self.get_logger().info(f'신원 분류기 파라미터 로드: {clf_path}')
        else:
            clf = IdentityClassifier()

        self.tracker = EKFFusionTracker(
            config=FusionConfig(
                target_marker_id=self.target_id,
                use_person=bool(self.get_parameter('use_person').value),
                use_lidar=bool(self.get_parameter('use_lidar').value),
                search_virtual_range_m=float(self.get_parameter('search_virtual_range_m').value),
                max_search_s=float(self.get_parameter('max_search_s').value),
                reacquire_consecutive_frames=int(self.get_parameter('reacquire_consecutive_frames').value),
            ),
            classifier=clf,
        )
        self.fall_detector = FallDetector(FallConfig())

        self._robot_pose = RobotPose2D(0.0, 0.0, 0.0)
        self._pending_aruco: Optional[ArucoObs] = None
        self._pending_persons: list[PersonObs] = []
        self._pending_legs: list[LegObs] = []
        self._latest_keypoints: Optional[np.ndarray] = None
        self._latest_bbox: Optional[tuple[float, float, float, float]] = None

        self.track_pub = self.create_publisher(MarkerTrack, 'target_track', 10)
        self.debug_pub = self.create_publisher(TargetFusionDebug, 'target_fusion/debug', 10)

        self.create_subscription(Odometry, 'odometry/filtered', self.on_odom, 10)
        self.create_subscription(ArucoDetection, 'aruco_detections', self.on_aruco, 10)
        self.create_subscription(PersonCandidateArray, 'person_candidates', self.on_persons, 10)
        self.create_subscription(LegCandidateArray, 'leg_candidates', self.on_legs, 10)

        rate = float(self.get_parameter('rate_hz').value)
        self.create_timer(1.0 / max(1.0, rate), self.on_timer)
        self.get_logger().info(f'target_fusion 시작: id={self.target_id} rate={rate:.0f} Hz')

    def on_odom(self, msg: Odometry) -> None:
        self._robot_pose = _odom_to_robot_pose(msg)

    def on_aruco(self, msg: ArucoDetection) -> None:
        for m in msg.markers:
            if m.marker_id != self.target_id:
                continue
            p = m.pose.position
            cx, cy, cz = scale_point_from_origin(
                (float(p.x), float(p.y), float(p.z)), self.camera_origin, self.pnp_scale
            )
            q = m.pose.orientation
            yaw, _ = marker_normal_yaw(q.x, q.y, q.z, q.w)
            self._pending_aruco = ArucoObs(x=cx, y=cy, yaw=float(yaw), marker_id=int(m.marker_id), z=cz)
            return

    def on_persons(self, msg: PersonCandidateArray) -> None:
        obs: list[PersonObs] = []
        self._latest_keypoints = None
        self._latest_bbox = None
        for c in msg.candidates:
            emb = np.asarray(c.reid_embedding, dtype=np.float32) if len(c.reid_embedding) > 0 else None
            hist = np.asarray(c.lower_color_hist, dtype=np.float32) if len(c.lower_color_hist) > 0 else None
            bbox = (float(c.x1), float(c.y1), float(c.x2), float(c.y2))
            obs.append(PersonObs(
                bearing_rad=float(c.bearing_rad),
                range_m=float(c.range_m),
                range_source=int(c.range_source),
                truncation_ratio=float(c.truncation_ratio),
                det_confidence=float(c.det_confidence),
                reid_embedding=emb,
                lower_color_hist=hist,
                bbox_xyxy=bbox,
            ))
            if self._latest_bbox is None:
                self._latest_bbox = bbox
            if c.has_keypoints and len(c.keypoints_xyc) >= 51:
                self._latest_keypoints = np.asarray(c.keypoints_xyc, dtype=np.float32).reshape(17, 3)
        self._pending_persons = obs

    def on_legs(self, msg: LegCandidateArray) -> None:
        self._pending_legs = [
            LegObs(
                x=float(c.x),
                y=float(c.y),
                is_pair=bool(c.is_pair),
                confidence=float(c.confidence),
                cluster_width_m=float(c.cluster_width_m),
            )
            for c in msg.candidates
        ]

    def on_timer(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        aruco = self._pending_aruco
        persons = self._pending_persons
        legs = self._pending_legs
        self._pending_aruco = None
        self._pending_persons = []
        self._pending_legs = []

        out = self.tracker.step(now, self._robot_pose, aruco=aruco, persons=persons, legs=legs)

        # 넘어짐 보조 점수 갱신
        wide_w = max((lg.cluster_width_m for lg in legs), default=0.0)
        fall_out = self.fall_detector.update(FallInputs(
            timestamp_s=now,
            fusion_state=out.state,
            bbox_xyxy=self._latest_bbox if persons else None,
            keypoints_xyc=self._latest_keypoints if persons else None,
            legs_present_near_target=out.used_lidar or len(legs) > 0,
            wide_cluster_width_m=wide_w if wide_w >= 0.35 else 0.0,
            aruco_z_m=aruco.z if aruco is not None else float('nan'),
        ))

        # 1) MarkerTrack 호환 메시지 발행 (follow 노드 무수정 연동)
        mt = MarkerTrack()
        mt.header.stamp = _sec_to_stamp(out.compat_stamp_s)
        mt.header.frame_id = self.output_frame
        mt.status = COMPAT_TO_MARKER_STATUS[out.compat_status]
        mt.locked = bool(out.locked)
        mt.marker_id = self.target_id
        mt.hold_duration = float(out.hold_duration_s)
        mt.rejected_jump = False
        if out.track_pose_bf is not None:
            mt.x = float(out.track_pose_bf.x)
            mt.y = float(out.track_pose_bf.y)
            mt.yaw = float(out.track_pose_bf.yaw)
            mt.yaw_valid = False
        self.track_pub.publish(mt)

        # 2) 상세 진단 메시지 발행
        dbg = TargetFusionDebug()
        dbg.header.stamp = self.get_clock().now().to_msg()
        dbg.header.frame_id = 'odom'
        dbg.state = STATE_TO_DEBUG[out.state]
        dbg.est_x = out.est_x_odom
        dbg.est_y = out.est_y_odom
        dbg.est_vx = out.est_vx_odom
        dbg.est_vy = out.est_vy_odom
        dbg.cov_xx = out.cov_xx
        dbg.cov_yy = out.cov_yy
        dbg.best_identity_prob = out.best_identity_prob
        dbg.best_mahalanobis2 = out.best_mahalanobis2
        dbg.time_since_aruco_s = out.time_since_aruco_s
        dbg.reacquire_streak = out.reacquire_streak
        dbg.used_aruco = out.used_aruco
        dbg.used_person = out.used_person
        dbg.used_lidar = out.used_lidar
        dbg.fall_score = float(fall_out.instant_score)
        dbg.fall_suspected = bool(fall_out.fall_suspected)
        dbg.search_target_yaw = float(out.search_target_yaw_bf)
        self.debug_pub.publish(dbg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TargetFusionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
