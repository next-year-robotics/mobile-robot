"""YOLO ONNX / NCNN 경량 사람 검출기 및 포즈 추정기 래퍼 (Pi 5 온보드 공용).

ultralytics 패키지를 런타임에 의존하지 않고 onnxruntime / ncnn으로 직접 추론한다.
YOLOv8 / YOLO11 / YOLO26(end-to-end NMS-free 또는 84×N 출력) 형식을 모두 자동 판별한다.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import cv2
import numpy as np


@dataclass(frozen=True)
class PersonDet:
    x1: float
    y1: float
    x2: float
    y2: float
    confidence: float
    keypoints_xyc: Optional[np.ndarray] = None  # (17, 3) in original image pixels


def letterbox(
    img_bgr: np.ndarray,
    new_size: int,
    color: tuple[int, int, int] = (114, 114, 114),
) -> tuple[np.ndarray, float, tuple[float, float]]:
    h, w = img_bgr.shape[:2]
    scale = min(new_size / h, new_size / w)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    dw = (new_size - nw) / 2.0
    dh = (new_size - nh) / 2.0
    if (w, h) != (nw, nh):
        resized = cv2.resize(img_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    else:
        resized = img_bgr
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    out = cv2.copyMakeBorder(resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return out, scale, (left, top)


def _nms(boxes: np.ndarray, scores: np.ndarray, iou_thresh: float) -> list[int]:
    if boxes.shape[0] == 0:
        return []
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]
    keep: list[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        iou = inter / (areas[i] + areas[order[1:]] - inter + 1e-6)
        order = order[1:][iou <= iou_thresh]
    return keep


def decode_yolo_person_output(
    raw: np.ndarray,
    orig_hw: tuple[int, int],
    scale: float,
    pad_xy: tuple[float, float],
    conf_thresh: float = 0.35,
    iou_thresh: float = 0.45,
    is_pose: bool = False,
) -> list[PersonDet]:
    """YOLO26 (N,6), YOLO11/v8 detect (1,84,N), YOLO11-pose (1,56,N) 출력을 사람 검출로 디코드한다."""
    arr = np.asarray(raw, dtype=np.float32)
    if arr.ndim == 3:
        arr = arr[0]
    img_h, img_w = orig_hw
    pad_x, pad_y = pad_xy

    # 형식 1: YOLO26 end-to-end NMS-free 출력 (N, 6) = [x1, y1, x2, y2, conf, cls]
    if not is_pose and arr.ndim == 2 and arr.shape[1] == 6:
        mask = (arr[:, 4] >= conf_thresh) & (np.round(arr[:, 5]) == 0)
        sel = arr[mask]
        dets: list[PersonDet] = []
        for row in sel:
            x1 = float(np.clip((row[0] - pad_x) / scale, 0.0, img_w))
            y1 = float(np.clip((row[1] - pad_y) / scale, 0.0, img_h))
            x2 = float(np.clip((row[2] - pad_x) / scale, 0.0, img_w))
            y2 = float(np.clip((row[3] - pad_y) / scale, 0.0, img_h))
            if x2 > x1 + 4 and y2 > y1 + 4:
                dets.append(PersonDet(x1=x1, y1=y1, x2=x2, y2=y2, confidence=float(row[4])))
        return dets

    # 형식 2: (C, N) -> (N, C) 전치 (C=84 detect, C=56 pose)
    if arr.ndim == 2 and arr.shape[0] in (56, 84) and arr.shape[1] > arr.shape[0]:
        arr = arr.T

    if is_pose:
        # [cx, cy, w, h, conf, 17*3 keypoints]
        scores = arr[:, 4]
        mask = scores >= conf_thresh
        sel = arr[mask]
        if sel.shape[0] == 0:
            return []
        cx, cy, w, h = sel[:, 0], sel[:, 1], sel[:, 2], sel[:, 3]
        boxes = np.stack([cx - 0.5 * w, cy - 0.5 * h, cx + 0.5 * w, cy + 0.5 * h], axis=1)
        keep = _nms(boxes, sel[:, 4], iou_thresh)
        dets = []
        for i in keep:
            b = boxes[i]
            x1 = float(np.clip((b[0] - pad_x) / scale, 0.0, img_w))
            y1 = float(np.clip((b[1] - pad_y) / scale, 0.0, img_h))
            x2 = float(np.clip((b[2] - pad_x) / scale, 0.0, img_w))
            y2 = float(np.clip((b[3] - pad_y) / scale, 0.0, img_h))
            kp = sel[i, 5:56].reshape(17, 3).copy()
            kp[:, 0] = np.clip((kp[:, 0] - pad_x) / scale, 0.0, img_w)
            kp[:, 1] = np.clip((kp[:, 1] - pad_y) / scale, 0.0, img_h)
            dets.append(PersonDet(x1=x1, y1=y1, x2=x2, y2=y2, confidence=float(sel[i, 4]), keypoints_xyc=kp))
        return dets

    # 일반 COCO 80-class detect: class 0 = person
    person_scores = arr[:, 4]  # col 4 is class 0 (person)
    mask = person_scores >= conf_thresh
    sel = arr[mask]
    if sel.shape[0] == 0:
        return []
    cx, cy, w, h = sel[:, 0], sel[:, 1], sel[:, 2], sel[:, 3]
    boxes = np.stack([cx - 0.5 * w, cy - 0.5 * h, cx + 0.5 * w, cy + 0.5 * h], axis=1)
    scores = sel[:, 4]
    keep = _nms(boxes, scores, iou_thresh)
    dets = []
    for i in keep:
        b = boxes[i]
        x1 = float(np.clip((b[0] - pad_x) / scale, 0.0, img_w))
        y1 = float(np.clip((b[1] - pad_y) / scale, 0.0, img_h))
        x2 = float(np.clip((b[2] - pad_x) / scale, 0.0, img_w))
        y2 = float(np.clip((b[3] - pad_y) / scale, 0.0, img_h))
        if x2 > x1 + 4 and y2 > y1 + 4:
            dets.append(PersonDet(x1=x1, y1=y1, x2=x2, y2=y2, confidence=float(scores[i])))
    return dets


class YoloPersonDetector:
    """ONNX Runtime 또는 NCNN 기반 사람 검출/포즈 추론기."""

    def __init__(
        self,
        model_path: str | Path,
        imgsz: int = 320,
        conf_thresh: float = 0.35,
        iou_thresh: float = 0.45,
        is_pose: bool = False,
        num_threads: int = 4,
    ) -> None:
        self.model_path = Path(model_path)
        self.imgsz = int(imgsz)
        self.conf_thresh = float(conf_thresh)
        self.iou_thresh = float(iou_thresh)
        self.is_pose = bool(is_pose)
        self.backend = 'ncnn' if self.model_path.is_dir() else 'onnx'

        if self.backend == 'onnx':
            import onnxruntime as ort

            opts = ort.SessionOptions()
            opts.intra_op_num_threads = num_threads
            opts.inter_op_num_threads = 1
            opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            self._sess = ort.InferenceSession(
                str(self.model_path), sess_options=opts, providers=['CPUExecutionProvider']
            )
            inp = self._sess.get_inputs()[0]
            self._inp_name = inp.name
            if isinstance(inp.shape[2], int):
                self.imgsz = int(inp.shape[2])
        else:
            import ncnn

            self._ncnn = ncnn
            self._net = ncnn.Net()
            self._net.opt.use_vulkan_compute = False
            self._net.opt.num_threads = num_threads
            param_file = self.model_path / 'model.ncnn.param'
            bin_file = self.model_path / 'model.ncnn.bin'
            self._net.load_param(str(param_file))
            self._net.load_model(str(bin_file))
            self._ncnn_in = self._net.input_names()[0]
            self._ncnn_out = self._net.output_names()[0]

    def detect(self, img_bgr: np.ndarray) -> list[PersonDet]:
        orig_hw = img_bgr.shape[:2]
        padded, scale, pad_xy = letterbox(img_bgr, self.imgsz)

        if self.backend == 'onnx':
            rgb = cv2.cvtColor(padded, cv2.COLOR_BGR2RGB)
            blob = np.transpose(rgb.astype(np.float32) / 255.0, (2, 0, 1))[None, ...]
            raw = self._sess.run(None, {self._inp_name: blob})[0]
        else:
            mat_in = self._ncnn.Mat.from_pixels(
                padded, self._ncnn.Mat.PixelType.PIXEL_BGR2RGB, self.imgsz, self.imgsz
            )
            mat_in.substract_mean_normalize([], [1.0 / 255.0, 1.0 / 255.0, 1.0 / 255.0])
            ex = self._net.create_extractor()
            ex.input(self._ncnn_in, mat_in)
            _, mat_out = ex.extract(self._ncnn_out)
            raw = np.array(mat_out)

        return decode_yolo_person_output(
            raw, orig_hw=orig_hw, scale=scale, pad_xy=pad_xy,
            conf_thresh=self.conf_thresh, iou_thresh=self.iou_thresh,
            is_pose=self.is_pose,
        )
