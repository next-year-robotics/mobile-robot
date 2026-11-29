"""`/camera/image_raw` -> 적응형 사람 검출 + 마커 마스킹 ReID + 이벤트 트리거 포즈 노드 (`/person_candidates`).

E5 핵심 가설("아루코가 보이면 가볍게, 끊기면 무거운 것까지")을 런타임 스케줄러로 직접 구현한다:
  - schedule_mode='always': 매 프레임(또는 target_hz) 검출 + ReID
  - schedule_mode='adaptive': 아루코가 보이면 저주파(gallery_refresh_hz=2 Hz)만 돌려 갤러리 갱신,
    아루코가 끊기면 최대 속도(active_hz)로 검출 + ReID 실행.
  - pose 모델은 추적이 HOLDING/SEARCHING/LOST이거나 박스 급락 시에만 실행.
"""
from __future__ import annotations

import math
from pathlib import Path
import time
from typing import Optional

from aruco_opencv_msgs.msg import ArucoDetection
import cv2
from cv_bridge import CvBridge
from mr_person.person_geometry import CameraGeometry
from mr_person.reid_gallery import (
    compute_lower_body_hsv_hist,
    mask_aruco_regions,
    OnnxReIDEmbedder,
)
from mr_person.yolo_detector import YoloPersonDetector
from mr_person_msgs.msg import PersonCandidate, PersonCandidateArray, TargetFusionDebug
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class PersonDetectNode(Node):
    def __init__(self) -> None:
        super().__init__('person_detect')

        self.declare_parameter('det_model_path', '')
        self.declare_parameter('reid_model_path', '')
        self.declare_parameter('pose_model_path', '')
        self.declare_parameter('imgsz', 320)
        self.declare_parameter('conf_thresh', 0.35)
        self.declare_parameter('num_threads', 4)
        self.declare_parameter('schedule_mode', 'adaptive')  # 'always' | 'adaptive' | 'lost_only'
        self.declare_parameter('active_hz', 10.0)
        self.declare_parameter('gallery_refresh_hz', 2.0)
        self.declare_parameter('aruco_fresh_s', 0.4)
        self.declare_parameter('mask_aruco', True)
        self.declare_parameter('aruco_dict', 'DICT_4X4_50')
        self.declare_parameter('cam_z_m', 0.435)
        self.declare_parameter('cam_pitch_rad', 0.0)

        self.schedule_mode = str(self.get_parameter('schedule_mode').value)
        self.active_period = 1.0 / max(0.5, float(self.get_parameter('active_hz').value))
        self.gallery_period = 1.0 / max(0.2, float(self.get_parameter('gallery_refresh_hz').value))
        self.aruco_fresh_s = float(self.get_parameter('aruco_fresh_s').value)
        self.mask_aruco_enabled = bool(self.get_parameter('mask_aruco').value)

        self.geom = CameraGeometry(
            cam_z_m=float(self.get_parameter('cam_z_m').value),
            cam_pitch_rad=float(self.get_parameter('cam_pitch_rad').value),
        )
        self.bridge = CvBridge()

        det_path = str(self.get_parameter('det_model_path').value)
        reid_path = str(self.get_parameter('reid_model_path').value)
        pose_path = str(self.get_parameter('pose_model_path').value)
        imgsz = int(self.get_parameter('imgsz').value)
        conf = float(self.get_parameter('conf_thresh').value)
        threads = int(self.get_parameter('num_threads').value)

        self.detector: Optional[YoloPersonDetector] = None
        if det_path and Path(det_path).exists():
            self.detector = YoloPersonDetector(det_path, imgsz=imgsz, conf_thresh=conf, is_pose=False, num_threads=threads)
            self.get_logger().info(f'사람 검출기 로드: {det_path} ({self.detector.backend}, imgsz={self.detector.imgsz})')
        else:
            self.get_logger().warn(f'det_model_path 없음({det_path}) — 검출 비활성 대기')

        self.reid: Optional[OnnxReIDEmbedder] = None
        if reid_path and Path(reid_path).exists():
            self.reid = OnnxReIDEmbedder(reid_path, num_threads=max(1, threads // 2))
            self.get_logger().info(f'ReID 임베더 로드: {reid_path}')

        self.pose_det: Optional[YoloPersonDetector] = None
        if pose_path and Path(pose_path).exists():
            self.pose_det = YoloPersonDetector(pose_path, imgsz=imgsz, conf_thresh=conf, is_pose=True, num_threads=threads)
            self.get_logger().info(f'이벤트 포즈 모델 로드: {pose_path}')

        # 마커 4꼭짓점 마스킹용 경량 OpenCV ArUco 검출기
        self._aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self._aruco_params = (
            cv2.aruco.DetectorParameters_create()
            if hasattr(cv2.aruco, 'DetectorParameters_create')
            else cv2.aruco.DetectorParameters()
        )

        self._last_run_t = 0.0
        self._last_aruco_seen_t = -1e9
        self._fusion_state = TargetFusionDebug.STATE_LOST

        self.pub = self.create_publisher(PersonCandidateArray, 'person_candidates', 10)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_camera_info, 10)
        self.create_subscription(ArucoDetection, 'aruco_detections', self.on_aruco, 10)
        self.create_subscription(TargetFusionDebug, 'target_fusion/debug', self.on_fusion_debug, 10)

    def on_camera_info(self, msg: CameraInfo) -> None:
        if msg.width > 0 and msg.height > 0 and msg.k[0] > 0:
            self.geom = CameraGeometry(
                width=int(msg.width),
                height=int(msg.height),
                fx=float(msg.k[0]),
                fy=float(msg.k[4]),
                cx=float(msg.k[2]),
                cy=float(msg.k[5]),
                cam_x_m=self.geom.cam_x_m,
                cam_y_m=self.geom.cam_y_m,
                cam_z_m=self.geom.cam_z_m,
                cam_pitch_rad=self.geom.cam_pitch_rad,
            )

    def on_aruco(self, msg: ArucoDetection) -> None:
        if msg.markers:
            self._last_aruco_seen_t = self._now()

    def on_fusion_debug(self, msg: TargetFusionDebug) -> None:
        self._fusion_state = int(msg.state)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, msg: Image) -> None:
        if self.detector is None:
            return
        now = self._now()
        aruco_alive = (now - self._last_aruco_seen_t) <= self.aruco_fresh_s

        if self.schedule_mode == 'lost_only' and aruco_alive:
            return
        period = self.gallery_period if (self.schedule_mode == 'adaptive' and aruco_alive) else self.active_period
        if (now - self._last_run_t) < period:
            return
        self._last_run_t = now

        t0 = time.perf_counter()
        img_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 4.4 마커 영역 마스킹 (아루코가 보일 때 또는 매 프레임 안전 마스킹)
        masked_img = img_bgr
        did_mask = False
        if self.mask_aruco_enabled:
            if hasattr(cv2.aruco, 'ArucoDetector'):
                corners, ids, _ = cv2.aruco.ArucoDetector(self._aruco_dict, self._aruco_params).detectMarkers(img_bgr)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(img_bgr, self._aruco_dict, parameters=self._aruco_params)
            if ids is not None and len(corners) > 0:
                quads = [c[0] for c in corners]
                masked_img, did_mask = mask_aruco_regions(img_bgr, quads)

        # 이벤트 트리거 포즈 여부 (HOLDING/SEARCHING/LOST)
        run_pose = (
            self.pose_det is not None
            and self._fusion_state in (
                TargetFusionDebug.STATE_HOLDING,
                TargetFusionDebug.STATE_SEARCHING,
                TargetFusionDebug.STATE_LOST,
            )
        )
        dets = self.pose_det.detect(img_bgr) if run_pose else self.detector.detect(img_bgr)

        # ReID 실행 판단: 아루코가 없거나(판정 필요) 갤러리 갱신 주기일 때
        run_reid = self.reid is not None and len(dets) > 0

        out = PersonCandidateArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_footprint'
        out.reid_ran = bool(run_reid)
        out.pose_ran = bool(run_pose)

        h, w = masked_img.shape[:2]
        for idx, d in enumerate(dets):
            cand = PersonCandidate()
            cand.track_hint_id = idx + 1
            cand.x1, cand.y1, cand.x2, cand.y2 = float(d.x1), float(d.y1), float(d.x2), float(d.y2)
            cand.det_confidence = float(d.confidence)
            rng, brg, rsrc = self.geom.bbox_to_range_bearing(d.x1, d.y1, d.x2, d.y2)
            cand.range_m = float(rng)
            cand.bearing_rad = float(brg)
            cand.range_source = int(rsrc)
            cand.truncation_ratio = self.geom.truncation_ratio(d.x1, d.y1, d.x2, d.y2)
            cand.marker_masked = bool(did_mask)

            ix1, iy1 = max(0, int(d.x1)), max(0, int(d.y1))
            ix2, iy2 = min(w, int(d.x2)), min(h, int(d.y2))
            crop = masked_img[iy1:iy2, ix1:ix2]
            if crop.size > 0:
                hist = compute_lower_body_hsv_hist(crop)
                cand.lower_color_hist = hist.tolist()
                if run_reid and self.reid is not None:
                    emb = self.reid.embed(crop)
                    cand.reid_embedding = emb.tolist()

            if d.keypoints_xyc is not None:
                cand.has_keypoints = True
                cand.keypoints_xyc = d.keypoints_xyc.reshape(-1).astype(np.float32).tolist()
            out.candidates.append(cand)

        out.inference_ms = float((time.perf_counter() - t0) * 1000.0)
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PersonDetectNode()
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
