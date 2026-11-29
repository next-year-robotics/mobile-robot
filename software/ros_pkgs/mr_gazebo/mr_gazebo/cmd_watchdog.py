"""실물 바퀴 제어기(MCU)의 지령 워치독 자리.

Gazebo DiffDrive는 마지막 속도 지령을 끝없이 붙든다. 실물 MCU는 지령이 끊기면 바퀴를 세운다.
twist_mux 출력(/cmd_vel)을 받아 50 Hz로 Gazebo에 넘기고, 0.3 s 동안 새 지령이 없으면 0을 낸다.
"""
from __future__ import annotations

import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node


class CmdWatchdog(Node):

    def __init__(self):
        super().__init__('cmd_watchdog')
        self.timeout = float(self.declare_parameter('timeout_s', 0.3).value)
        self.last = TwistStamped()
        self.t = 0.0
        self.pub = self.create_publisher(TwistStamped, '/sim/cmd_vel', 10)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(0.02, self.tick)

    def on_cmd(self, m: TwistStamped):
        self.last, self.t = m, time.monotonic()

    def tick(self):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_footprint'
        if time.monotonic() - self.t < self.timeout:
            out.twist = self.last.twist
        self.pub.publish(out)


def main():
    rclpy.init(args=sys.argv)
    n = CmdWatchdog()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
