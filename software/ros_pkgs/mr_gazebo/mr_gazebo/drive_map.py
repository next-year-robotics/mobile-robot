"""지도 만들기용 순회. slam:=true로 띄운 뒤 실행하면 Nav2로 집 안을 한 바퀴 돈다.

slam_toolbox의 map 프레임은 로봇이 처음 선 자리다. 월드 좌표의 웨이포인트에서 그 자리를 빼서 보낸다.
    ros2 run mr_gazebo drive_map --ros-args -p origin_x:=1.95 -p origin_y:=3.6
끝나면 저장:  ros2 run nav2_map_server map_saver_cli -f house_map --ros-args -p use_sim_time:=true
"""
from __future__ import annotations

import math
import sys
import time

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

# 월드 좌표(x, y, yaw)
WAYPOINTS = [   # 충돌 감시 정지 구역(앞 0.25~0.55 m)에 장애물이 들어오지 않는 자리와 방향만 고른다
    (3.0, 3.75, 0.0), (4.0, 3.75, 0.0), (4.9, 3.9, 0.0), (5.7, 3.45, math.pi / 2), (5.9, 3.2, math.pi),
    (5.1, 3.1, -math.pi / 2), (5.1, 1.7, -math.pi / 2), (4.6, 1.2, math.pi), (5.9, 1.3, 0.0),
    (5.1, 2.0, math.pi / 2), (5.3, 3.5, math.pi), (3.6, 3.75, math.pi), (2.6, 3.2, math.pi), (2.15, 3.6, math.pi),
]


class DriveMap(Node):

    def __init__(self):
        super().__init__('drive_map')
        self.ox = float(self.declare_parameter('origin_x', 1.95).value)
        self.oy = float(self.declare_parameter('origin_y', 3.6).value)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def go(self, x, y, yaw) -> bool:
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = x - self.ox, y - self.oy
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        fut = self.client.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut)
        h = fut.result()
        if h is None or not h.accepted:
            self.get_logger().warning(f'거절 ({x}, {y})')
            return False
        res = h.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=120)
        ok = res.done() and res.result().status == 4
        self.get_logger().info(f'({x:.2f}, {y:.2f}) {"도착" if ok else "실패"}')
        return ok


def main():
    rclpy.init(args=sys.argv)
    n = DriveMap()
    n.client.wait_for_server()
    for wp in WAYPOINTS:
        n.go(*wp)
        time.sleep(0.5)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
