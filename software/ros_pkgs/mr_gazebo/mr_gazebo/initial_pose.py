"""AMCL에 처음 자리를 알려 준다. /amcl_pose가 나올 때까지 /initialpose를 1초마다 낸다."""
from __future__ import annotations

import math
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class InitialPose(Node):

    def __init__(self):
        super().__init__('initial_pose')
        self.x = float(self.declare_parameter('x', 0.0).value)
        self.y = float(self.declare_parameter('y', 0.0).value)
        self.yaw = float(self.declare_parameter('yaw', 0.0).value)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, qos)
        self.done = False
        self.sent = 0
        self.create_timer(1.0, self.tick)

    def tick(self):
        if self.done:
            return
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = self.x, self.y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.02
        cov[35] = 0.02
        m.pose.covariance = cov
        self.pub.publish(m)
        self.sent += 1

    def on_amcl(self, msg):
        # AMCL은 설정 파일의 initial_pose(0, 0)로 먼저 한 번 낸다(TRANSIENT_LOCAL로 남아 있다).
        # 보낸 자리 근처가 올 때만 끝낸다. 아니면 다음 타이머에 다시 보낸다
        p = msg.pose.pose.position
        if self.sent and not self.done and math.hypot(p.x - self.x, p.y - self.y) < 0.3:
            self.get_logger().info(f'AMCL 처음 자리 ({p.x:.2f}, {p.y:.2f})')
            self.done = True
            raise SystemExit


def main():
    rclpy.init(args=sys.argv)
    node = InitialPose()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
