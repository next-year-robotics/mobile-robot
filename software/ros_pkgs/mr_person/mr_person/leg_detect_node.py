"""`/scan` -> 2D 라이다 다리 검출 노드 (`/leg_candidates`)."""
from __future__ import annotations

import math

from mr_person.leg_detector import LegDetector, LegDetectorConfig, scan_to_base_points
from mr_person_msgs.msg import LegCandidate, LegCandidateArray
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


class LegDetectNode(Node):
    def __init__(self) -> None:
        super().__init__('leg_detect')

        self.declare_parameter('output_frame', 'base_footprint')
        self.declare_parameter('laser_x_m', 0.018)
        self.declare_parameter('laser_y_m', -0.004)
        self.declare_parameter('laser_yaw_rad', 3.097959422)
        self.declare_parameter('use_tf', True)
        self.declare_parameter('min_range_m', 0.35)
        self.declare_parameter('max_range_m', 4.50)
        self.declare_parameter('min_leg_width_m', 0.045)
        self.declare_parameter('max_leg_width_m', 0.26)
        self.declare_parameter('min_pair_spacing_m', 0.10)
        self.declare_parameter('max_pair_spacing_m', 0.52)
        self.declare_parameter('emit_single_legs', True)

        self.output_frame = str(self.get_parameter('output_frame').value)
        self.laser_x = float(self.get_parameter('laser_x_m').value)
        self.laser_y = float(self.get_parameter('laser_y_m').value)
        self.laser_yaw = float(self.get_parameter('laser_yaw_rad').value)
        self.use_tf = bool(self.get_parameter('use_tf').value)

        self.detector = LegDetector(LegDetectorConfig(
            min_range_m=float(self.get_parameter('min_range_m').value),
            max_range_m=float(self.get_parameter('max_range_m').value),
            min_leg_width_m=float(self.get_parameter('min_leg_width_m').value),
            max_leg_width_m=float(self.get_parameter('max_leg_width_m').value),
            min_pair_spacing_m=float(self.get_parameter('min_pair_spacing_m').value),
            max_pair_spacing_m=float(self.get_parameter('max_pair_spacing_m').value),
            emit_single_legs=bool(self.get_parameter('emit_single_legs').value),
        ))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(LegCandidateArray, 'leg_candidates', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f'leg_detect 시작: output_frame={self.output_frame}')

    def _lookup_laser_2d(self, scan_frame: str) -> tuple[float, float, float]:
        if self.use_tf and scan_frame and scan_frame != self.output_frame:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.output_frame, scan_frame, rclpy.time.Time()
                )
                t = tf.transform.translation
                q = tf.transform.rotation
                return float(t.x), float(t.y), _quat_to_yaw(q.x, q.y, q.z, q.w)
            except TransformException:
                pass
        return self.laser_x, self.laser_y, self.laser_yaw

    def on_scan(self, msg: LaserScan) -> None:
        lx, ly, lyaw = self._lookup_laser_2d(msg.header.frame_id)
        xy, r_raw, valid = scan_to_base_points(
            msg.ranges, msg.angle_min, msg.angle_increment,
            laser_x=lx, laser_y=ly, laser_yaw=lyaw,
        )
        cands = self.detector.detect_from_points(xy, r_raw, valid)

        out = LegCandidateArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.output_frame
        for c in cands:
            item = LegCandidate()
            item.x = c.x
            item.y = c.y
            item.range_m = c.range_m
            item.bearing_rad = c.bearing_rad
            item.cluster_width_m = c.cluster_width_m
            item.leg_spacing_m = c.leg_spacing_m
            item.point_count = int(c.point_count)
            item.is_pair = bool(c.is_pair)
            item.confidence = float(c.confidence)
            out.candidates.append(item)
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LegDetectNode()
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
