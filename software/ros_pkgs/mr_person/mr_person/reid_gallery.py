"""재식별 특징 추출, 마커 영역 마스킹(4.4), 장·단기 아루코 닻 갤러리."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional, Sequence

import cv2
import numpy as np


def mask_aruco_regions(
    image_bgr: np.ndarray,
    marker_quads: Sequence[np.ndarray],
    pad_ratio: float = 0.18,
) -> tuple[np.ndarray, bool]:
    """크롭/임베딩 전 아루코 마커 영역(+여백)을 주변 평균색으로 칠해 마커 누출을 막는다.

    Args:
        image_bgr: H×W×3 BGR 영상.
        marker_quads: 각 요소가 shape (4, 2)인 마커 꼭짓점 배열 목록.
        pad_ratio: 중심 기준 바깥 확장 비율.
    Returns:
        (masked_image, did_mask)
    """
    if not marker_quads:
        return image_bgr, False

    out = image_bgr.copy()
    h, w = out.shape[:2]
    did_mask = False

    for quad in marker_quads:
        pts = np.asarray(quad, dtype=np.float32).reshape(-1, 2)
        if pts.shape[0] < 3:
            continue
        center = pts.mean(axis=0)
        expanded = center + (pts - center) * (1.0 + pad_ratio)
        outer = center + (pts - center) * (1.0 + pad_ratio + 0.30)

        x_min = max(0, int(np.floor(outer[:, 0].min())))
        y_min = max(0, int(np.floor(outer[:, 1].min())))
        x_max = min(w, int(np.ceil(outer[:, 0].max())))
        y_max = min(h, int(np.ceil(outer[:, 1].max())))
        if x_max <= x_min or y_max <= y_min:
            continue

        roi_h = y_max - y_min
        roi_w = x_max - x_min
        inner_mask = np.zeros((roi_h, roi_w), dtype=np.uint8)
        outer_mask = np.zeros((roi_h, roi_w), dtype=np.uint8)
        cv2.fillConvexPoly(inner_mask, np.round(expanded - [x_min, y_min]).astype(np.int32), 255)
        cv2.fillConvexPoly(outer_mask, np.round(outer - [x_min, y_min]).astype(np.int32), 255)
        ring = cv2.subtract(outer_mask, inner_mask)

        roi = out[y_min:y_max, x_min:x_max]
        ring_pixels = roi[ring > 0]
        if ring_pixels.size > 0:
            fill_bgr = tuple(int(round(v)) for v in ring_pixels.mean(axis=0))
        else:
            fill_bgr = (128, 128, 128)
        cv2.fillConvexPoly(out, np.round(expanded).astype(np.int32), fill_bgr)
        did_mask = True

    return out, did_mask


def compute_lower_body_hsv_hist(crop_bgr: np.ndarray) -> np.ndarray:
    """f6: 하반신(하단 55%, 중앙 가로 60%) HSV 정규화 히스토그램 (136차원)."""
    if crop_bgr is None or crop_bgr.size == 0:
        return np.zeros(136, dtype=np.float32)
    h, w = crop_bgr.shape[:2]
    y0 = int(h * 0.45)
    x0 = int(w * 0.20)
    x1 = max(x0 + 1, int(w * 0.80))
    sub = crop_bgr[y0:h, x0:x1]
    if sub.size == 0:
        sub = crop_bgr
    hsv = cv2.cvtColor(sub, cv2.COLOR_BGR2HSV)
    hs = cv2.calcHist([hsv], [0, 1], None, [16, 8], [0, 180, 0, 256]).flatten()
    v = cv2.calcHist([hsv], [2], None, [8], [0, 256]).flatten()
    hs = hs / (float(hs.sum()) + 1e-6)
    v = v / (float(v.sum()) + 1e-6)
    # 색상·채도(HS) 85%, 명도(V) 15% 가중 -> 조명 변화에 강하면서도 색 차이를 선명하게 분리
    feat = np.concatenate([0.85 * hs, 0.15 * v]).astype(np.float32)
    return feat


def histogram_similarity(a: np.ndarray, b: np.ndarray) -> float:
    """두 정규화 히스토그램의 Bhattacharyya/코사인 유사도 [0..1]."""
    if a.size == 0 or b.size == 0 or a.shape != b.shape:
        return 0.0
    a_pos = np.maximum(a, 0.0)
    b_pos = np.maximum(b, 0.0)
    sa = float(a_pos.sum())
    sb = float(b_pos.sum())
    if sa <= 1e-9 or sb <= 1e-9:
        return 0.0
    # Bhattacharyya coefficient: sum(sqrt(p_i * q_i)) in [0, 1]
    return float(np.clip(np.sum(np.sqrt((a_pos / sa) * (b_pos / sb))), 0.0, 1.0))


def cosine_similarity(a: np.ndarray, b: np.ndarray) -> float:
    if a.size == 0 or b.size == 0 or a.shape != b.shape:
        return 0.0
    na = float(np.linalg.norm(a))
    nb = float(np.linalg.norm(b))
    if na <= 1e-9 or nb <= 1e-9:
        return 0.0
    return float(np.dot(a, b) / (na * nb))


@dataclass
class GallerySample:
    timestamp_s: float
    embedding: np.ndarray
    lower_hist: np.ndarray


@dataclass
class GalleryConfig:
    short_term_window_s: float = 2.0
    max_short_term: int = 30
    max_long_term: int = 20
    # 새 표본이 기존 장기 기억과 이 유사도보다 다를 때만 장기 기억에 넣는다
    long_term_diversity_max_sim: float = 0.92
    top_k: int = 3


class TargetAppearanceGallery:
    """아루코로 확인된 사용자 표본만 받아들이는 장·단기 외형 갤러리 (experiment_design 4.4)."""

    def __init__(self, config: GalleryConfig | None = None) -> None:
        self.config = config or GalleryConfig()
        self.short_term: deque[GallerySample] = deque(maxlen=self.config.max_short_term)
        self.long_term: list[GallerySample] = []

    def reset(self) -> None:
        self.short_term.clear()
        self.long_term.clear()

    @property
    def size(self) -> int:
        return len(self.short_term) + len(self.long_term)

    def _prune_short_term(self, now_s: float) -> None:
        cutoff = now_s - self.config.short_term_window_s
        while self.short_term and self.short_term[0].timestamp_s < cutoff:
            self.short_term.popleft()

    def add_confirmed(
        self,
        embedding: Optional[np.ndarray],
        lower_hist: Optional[np.ndarray],
        timestamp_s: float,
    ) -> bool:
        """아루코 ID 0으로 신원이 확정된 표본을 갤러리에 반영한다."""
        self._prune_short_term(timestamp_s)
        emb = np.asarray(embedding, dtype=np.float32) if embedding is not None else np.zeros(0, dtype=np.float32)
        if emb.size > 0:
            n = float(np.linalg.norm(emb))
            if n > 1e-9:
                emb = emb / n
        hist = np.asarray(lower_hist, dtype=np.float32) if lower_hist is not None else np.zeros(0, dtype=np.float32)
        if emb.size == 0 and hist.size == 0:
            return False

        sample = GallerySample(timestamp_s=timestamp_s, embedding=emb, lower_hist=hist)
        self.short_term.append(sample)

        # 장기 기억 다양성 관리
        if not self.long_term:
            self.long_term.append(sample)
            return True

        sims = [self._sample_sim(sample, old) for old in self.long_term]
        max_sim = max(sims)
        if max_sim < self.config.long_term_diversity_max_sim:
            if len(self.long_term) < self.config.max_long_term:
                self.long_term.append(sample)
            else:
                # 가장 유사한(중복이 큰) 기존 표본 또는 가장 오래된 표본 교체
                replace_idx = int(np.argmax(sims))
                self.long_term[replace_idx] = sample
            return True
        return False

    def query(
        self,
        embedding: Optional[np.ndarray],
        lower_hist: Optional[np.ndarray],
        now_s: float,
    ) -> tuple[float, float]:
        """후보의 (f1 재식별 유사도, f6 하의 색 유사도)를 반환한다."""
        self._prune_short_term(now_s)
        all_samples = list(self.short_term) + self.long_term
        if not all_samples:
            return 0.0, 0.0

        k = max(1, self.config.top_k)

        reid_sim = 0.0
        if embedding is not None and len(embedding) > 0:
            emb = np.asarray(embedding, dtype=np.float32)
            sims = [cosine_similarity(emb, s.embedding) for s in all_samples if s.embedding.size == emb.size]
            if sims:
                sims.sort(reverse=True)
                reid_sim = float(np.mean(sims[:k]))

        color_sim = 0.0
        if lower_hist is not None and len(lower_hist) > 0:
            h = np.asarray(lower_hist, dtype=np.float32)
            csims = [histogram_similarity(h, s.lower_hist) for s in all_samples if s.lower_hist.size == h.size]
            if csims:
                csims.sort(reverse=True)
                color_sim = float(np.mean(csims[:k]))

        return reid_sim, color_sim

    @staticmethod
    def _sample_sim(a: GallerySample, b: GallerySample) -> float:
        if a.embedding.size > 0 and a.embedding.size == b.embedding.size:
            return cosine_similarity(a.embedding, b.embedding)
        if a.lower_hist.size > 0 and a.lower_hist.size == b.lower_hist.size:
            return histogram_similarity(a.lower_hist, b.lower_hist)
        return 0.0


class OnnxReIDEmbedder:
    """OSNet / MobileNetV3 ONNX 기반 사람 크롭 임베딩 추출기 (256×128, ImageNet 정규화)."""

    MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32).reshape(1, 1, 3)
    STD = np.array([0.229, 0.224, 0.225], dtype=np.float32).reshape(1, 1, 3)

    def __init__(self, model_path: str | Path, num_threads: int = 2) -> None:
        import onnxruntime as ort

        opts = ort.SessionOptions()
        opts.intra_op_num_threads = num_threads
        opts.inter_op_num_threads = 1
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self.session = ort.InferenceSession(str(model_path), sess_options=opts, providers=['CPUExecutionProvider'])
        inp = self.session.get_inputs()[0]
        self.input_name = inp.name
        shape = inp.shape
        self.input_h = int(shape[2]) if isinstance(shape[2], int) else 256
        self.input_w = int(shape[3]) if isinstance(shape[3], int) else 128

    def embed(self, crop_bgr: np.ndarray) -> np.ndarray:
        if crop_bgr is None or crop_bgr.size == 0:
            return np.zeros(0, dtype=np.float32)
        rgb = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2RGB)
        resized = cv2.resize(rgb, (self.input_w, self.input_h), interpolation=cv2.INTER_LINEAR)
        x = (resized.astype(np.float32) / 255.0 - self.MEAN) / self.STD
        blob = np.transpose(x, (2, 0, 1))[None, ...].astype(np.float32)
        out = self.session.run(None, {self.input_name: blob})[0].reshape(-1).astype(np.float32)
        norm = float(np.linalg.norm(out))
        return out / (norm + 1e-6) if norm > 0 else out
