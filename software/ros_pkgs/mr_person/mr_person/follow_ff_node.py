"""E4b 속도 앞먹임 추종 노드 (`/target_track` + `/target_fusion/debug` -> `/cmd_vel_follow`)."""
from __future__ import annotations

import math

from geometry_msgs.msg import TwistStamped
from mr_aruco.tracking import PlanarPose
from mr_aruco_msgs.msg import MarkerTrack
from mr_person.ekf_fusion import odom_vel_to_base, RobotPose2D
from mr_person.follow_control_ff import FeedforwardFollowConfig, FeedforwardFollowController
from mr_person_msgs.msg import TargetFusionDebug
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import SetBool


class FollowFeedforwardNode(Node):
    def __init__(self) -> None:
        super().__init__('follow_ff')
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('enabled_on_start', False)
        self.declare_parameter('cmd_frame_id', 'base_footprint')
        self.declare_parameter('target_range_m', 1.1)
        self.declare_parameter('k_range', 0.6)
        self.declare_parameter('k_ff', 1.0)
        self.declare_parameter('max_linear_mps', 0.25)
        self.declare_parameter('max_angular_rps', 0.7)

        self.controller = FeedforwardFollowController(FeedforwardFollowConfig(
            target_range_m=float(self.get_parameter('target_range_m').value),
            k_range=float(self.get_parameter('k_range').value),
            k_ff=float(self.get_parameter('k_ff').value),
            max_linear_mps=float(self.get_parameter('max_linear_mps').value),
            max_angular_rps=float(self.get_parameter('max_angular_rps').value),
        ))
        self.cmd_frame_id = str(self.get_parameter('cmd_frame_id').value)
        self.enabled = bool(self.get_parameter('enabled_on_start').value)

        self._track: MarkerTrack | None = None
        self._debug: TargetFusionDebug | None = None
        self._robot_pose = RobotPose2D(0.0, 0.0, 0.0)
        self._idle = True

        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_follow', 10)
        self.create_subscription(MarkerTrack, 'target_track', self._on_track, 10)
        self.create_subscription(TargetFusionDebug, 'target_fusion/debug', self._on_debug, 10)
        self.create_subscription(Odometry, 'odometry/filtered', self._on_odom, 10)
        self.create_service(SetBool, '~/enable', self._on_enable)
        rate = float(self.get_parameter('control_rate_hz').value)
        self.create_timer(1.0 / rate, self._on_control)

    def _on_track(self, msg: MarkerTrack) -> None:
        self._track = msg

    def _on_debug(self, msg: TargetFusionDebug) -> None:
        self._debug = msg

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._robot_pose = RobotPose2D(
            float(msg.pose.pose.position.x), float(msg.pose.pose.position.y), yaw
        )

    def _on_enable(self, req, res):
        self.enabled = bool(req.data)
        if self.enabled:
            self.controller.reset()
            self._idle = True
        else:
            self._publish(0.0, 0.0)
        res.success = True
        res.message = '활성' if self.enabled else '비활성'
        return res

    def _on_control(self) -> None:
        if not self.enabled:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        msg = self._track
        if msg is None or msg.status == MarkerTrack.STATUS_LOST:
            pose, stamp = None, None
        else:
            pose = PlanarPose(x=msg.x, y=msg.y, yaw=msg.yaw)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        vx_bf = 0.0
        if self._debug is not None and self._debug.state in (
            TargetFusionDebug.STATE_TRACKING_MARKER, TargetFusionDebug.STATE_TRACKING_FUSED
        ):
            vx_bf, _ = odom_vel_to_base(self._debug.est_vx, self._debug.est_vy, self._robot_pose)

        cmd = self.controller.step_with_velocity(pose, stamp, now, target_vx_bf=vx_bf)
        idle = cmd.stale and cmd.v == 0.0 and cmd.w == 0.0
        if idle and self._idle:
            return
        self._idle = idle
        self._publish(cmd.v, cmd.w)

    def _publish(self, v: float, w: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.cmd_frame_id
        msg.twist.linear.x = v
        msg.twist.angular.z = w
        self.cmd_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FollowFeedforwardNode()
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
