#!/usr/bin/env python3
"""발표용 영상(media/*.mp4) 핵심 구간 절단 + 2-Pass 양방향 얼굴 자동 모자이크 생성기.

특징:
  - 가로(1280x720) / 세로(720x1280) 회전 메타데이터를 자동 보존·정규화
  - 3중 고재현율 검출기:
      1) YOLO11n-pose (640px): 머리 키포인트(0~4) + 어깨(5~6) 기반 머리 영역 추정
      2) YOLO11s (640px): 전신/부분 가림 사람 박스 상단 26% 안전 보호 (측면·뒷모습·원거리 누락 방지)
      3) OpenCV Haar 정면/측면 얼굴 검출기 (사람 박스 상단 45% 내부 보조)
  - 2-Pass 양방향 시간 패딩 (±10프레임 ≈ ±0.33초 전후 합집합):
      프레임 진입·이탈·급회전 순간에도 1프레임 얼굴 노출 없이 완전 보호
  - H.264(yuv420p, +faststart, 음소거) 발표 슬라이드 범용 호환 MP4 출력
  - 전 클립 검수용 연락 시트(privacy_audit_grid.png) 자동 생성
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros_pkgs/mr_person'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros_pkgs/mr_aruco'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from mr_person.yolo_detector import YoloPersonDetector
from tracking_eval.plots import _setup_korean_font

_setup_korean_font()

ROOT = Path(os.environ.get('TRACKING_ROOT', str(Path(__file__).resolve().parents[2] / '0_tmp/adocs/tracking')))
MEDIA_DIR = ROOT / 'media'
MODELS = ROOT / 'models'
OUT_DIR = ROOT / 'media_blurred'
MAP_JSON = ROOT / 'runs/real_analysis/media_timestamp_map.json'


def _pixelate_oval_or_rect(img: np.ndarray, x1: int, y1: int, x2: int, y2: int, blocks: int = 7) -> None:
    h, w = img.shape[:2]
    x1, y1 = max(0, x1), max(0, y1)
    x2, y2 = min(w, x2), min(h, y2)
    if x2 - x1 < 8 or y2 - y1 < 8:
        return
    roi = img[y1:y2, x1:x2]
    small = cv2.resize(roi, (max(4, blocks), max(4, blocks)), interpolation=cv2.INTER_LINEAR)
    mosaic = cv2.resize(small, (x2 - x1, y2 - y1), interpolation=cv2.INTER_NEAREST)
    mosaic = cv2.GaussianBlur(mosaic, (15, 15), 0)
    img[y1:y2, x1:x2] = mosaic


def _detect_head_boxes(
    frame: np.ndarray,
    pose_det: YoloPersonDetector,
    pers_det: YoloPersonDetector,
    haar_front: cv2.CascadeClassifier,
    haar_prof: cv2.CascadeClassifier,
) -> list[tuple[int, int, int, int]]:
    h, w = frame.shape[:2]
    boxes: list[tuple[int, int, int, int]] = []
    person_boxes: list[tuple[float, float, float, float]] = []

    # 1) YOLO11n-pose (640): accurate head keypoints + shoulder-based head box
    for pd in pose_det.detect(frame):
        bw = pd.x2 - pd.x1
        bh = pd.y2 - pd.y1
        person_boxes.append((pd.x1, pd.y1, pd.x2, pd.y2))
        has_head_kp = False
        if pd.keypoints_xyc is not None:
            head_pts = [(float(x), float(y)) for x, y, c in pd.keypoints_xyc[:5] if c > 0.18]
            sh_pts = [(float(x), float(y)) for x, y, c in pd.keypoints_xyc[5:7] if c > 0.20]
            if head_pts:
                has_head_kp = True
                xs = [p[0] for p in head_pts]
                ys = [p[1] for p in head_pts]
                cx, cy = float(np.mean(xs)), float(np.mean(ys))
                # Generous head radius from either keypoint spread, shoulder width, or bbox width
                sh_w = abs(sh_pts[0][0] - sh_pts[1][0]) if len(sh_pts) == 2 else 0.0
                r = max(36.0, max(max(xs) - min(xs), max(ys) - min(ys)) * 1.35, sh_w * 0.58, bw * 0.28)
                boxes.append((int(cx - r), int(cy - 1.15 * r), int(cx + r), int(cy + 1.05 * r)))
            elif sh_pts:
                # Head directly above shoulders if face is turned away
                cx = float(np.mean([p[0] for p in sh_pts]))
                sy = float(np.mean([p[1] for p in sh_pts]))
                r = max(38.0, bw * 0.30)
                boxes.append((int(cx - r), int(sy - 2.2 * r), int(cx + r), int(sy + 0.2 * r)))
                has_head_kp = True
        if not has_head_kp:
            # Fallback to upper 26% of pose bbox
            boxes.append((
                int(pd.x1 + 0.05 * bw),
                int(pd.y1 - 0.04 * bh),
                int(pd.x2 - 0.05 * bw),
                int(pd.y1 + 0.26 * bh),
            ))

    # 2) YOLO11s (640) high-recall person detector fallback (covers any person pose missed)
    for d in pers_det.detect(frame):
        bw = d.x2 - d.x1
        bh = d.y2 - d.y1
        person_boxes.append((d.x1, d.y1, d.x2, d.y2))
        # Check if an existing head box already overlaps upper region of d
        ux1, uy1, ux2, uy2 = d.x1, d.y1, d.x2, d.y1 + 0.26 * bh
        covered = False
        for (bx1, by1, bx2, by2) in boxes:
            iw = max(0.0, min(ux2, bx2) - max(ux1, bx1))
            ih = max(0.0, min(uy2, by2) - max(uy1, by1))
            if iw * ih > 0.20 * max(1.0, (ux2 - ux1) * (uy2 - uy1)):
                covered = True
                break
        if not covered:
            boxes.append((
                int(d.x1 + 0.05 * bw),
                int(d.y1 - 0.04 * bh),
                int(d.x2 - 0.05 * bw),
                int(d.y1 + 0.26 * bh),
            ))

    # 3) Haar frontal/profile restricted to upper 45% of detected person bboxes
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    for (px1, py1, px2, py2) in person_boxes:
        rx1 = max(0, int(px1 - 20))
        ry1 = max(0, int(py1 - 30))
        rx2 = min(w, int(px2 + 20))
        ry2 = min(h, int(py1 + 0.45 * (py2 - py1)))
        if rx2 - rx1 < 30 or ry2 - ry1 < 30:
            continue
        roi_g = gray[ry1:ry2, rx1:rx2]
        for cas in (haar_front, haar_prof):
            for (fx, fy, fw, fh) in cas.detectMultiScale(roi_g, 1.12, 3, minSize=(20, 20)):
                pad = int(0.35 * max(fw, fh))
                boxes.append((rx1 + fx - pad, ry1 + fy - pad, rx1 + fx + fw + pad, ry1 + fy + fh + pad))

    return boxes


def blur_clip_two_pass(
    src_video: Path,
    dst_video: Path,
    start_s: float,
    end_s: float,
    pose_det: YoloPersonDetector,
    pers_det: YoloPersonDetector,
    haar_front: cv2.CascadeClassifier,
    haar_prof: cv2.CascadeClassifier,
    max_side: int = 1280,
    detect_stride: int = 3,
    temporal_pad_frames: int = 10,
    no_autorotate: bool = False,
    static_norm_boxes: list[tuple[float, float, float, float]] | None = None,
) -> list[np.ndarray]:
    """2-Pass 양방향 얼굴 모자이크. 검수용 샘플 프레임 3장(RGB)을 반환한다."""
    dst_video.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as td:
        td_p = Path(td)
        cut_raw = td_p / 'cut.mp4'
        blur_raw = td_p / 'blur_raw.mp4'

        dur = max(1.0, end_s - start_s)
        vf = f"scale='if(gt(iw,ih),min({max_side},iw),-2)':'if(gt(iw,ih),-2,min({max_side},ih))'"
        cmd_cut = ['ffmpeg', '-y']
        if no_autorotate:
            cmd_cut.append('-noautorotate')
        cmd_cut += [
            '-ss', f'{start_s:.2f}', '-i', str(src_video), '-t', f'{dur:.2f}',
            '-vf', vf, '-metadata:s:v', 'rotate=0',
            '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '18', '-an', str(cut_raw),
        ]
        subprocess.run(cmd_cut, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

        # Pass 1: Detect head boxes every `detect_stride` frames
        cap = cv2.VideoCapture(str(cut_raw))
        fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        n_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))

        detected_by_idx: dict[int, list[tuple[int, int, int, int]]] = {}
        fidx = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            if fidx % detect_stride == 0 or fidx == n_frames - 1:
                detected_by_idx[fidx] = _detect_head_boxes(frame, pose_det, pers_det, haar_front, haar_prof)
            fidx += 1
        cap.release()
        total_f = fidx

        # Pass 2: Render with bidirectional temporal union [f - pad, f + pad] + optional static safety zones
        cap = cv2.VideoCapture(str(cut_raw))
        writer = cv2.VideoWriter(str(blur_raw), cv2.VideoWriter_fourcc(*'mp4v'), fps, (w, h))
        sample_indices = {int(total_f * 0.25), int(total_f * 0.50), int(total_f * 0.75)}
        audit_frames: list[np.ndarray] = []

        det_keys = sorted(detected_by_idx.keys())
        static_px = [
            (int(nx1 * w), int(ny1 * h), int(nx2 * w), int(ny2 * h))
            for (nx1, ny1, nx2, ny2) in (static_norm_boxes or [])
        ]
        for i in range(total_f):
            ok, frame = cap.read()
            if not ok:
                break
            lo, hi = i - temporal_pad_frames, i + temporal_pad_frames
            active_boxes: list[tuple[int, int, int, int]] = list(static_px)
            for k in det_keys:
                if lo <= k <= hi:
                    active_boxes.extend(detected_by_idx[k])
                elif k > hi:
                    break
            for (x1, y1, x2, y2) in active_boxes:
                _pixelate_oval_or_rect(frame, x1, y1, x2, y2, blocks=7)
            writer.write(frame)
            if i in sample_indices:
                audit_frames.append(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        cap.release()
        writer.release()

        # Final H.264 encode (PowerPoint / Keynote / Browser universal)
        cmd_enc = [
            'ffmpeg', '-y', '-i', str(blur_raw),
            '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-preset', 'medium', '-crf', '22',
            '-movflags', '+faststart', '-an', str(dst_video),
        ]
        subprocess.run(cmd_enc, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return audit_frames


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        '--runs', nargs='+',
        default=[
            'baseline_S5_01', 'fusion_S5_01',
            'baseline_S6_01', 'fusion_S6_02',
            'fusion_S4_01',
            'baseline_S7_01', 'fusion_S7_01',
            'fusion_ff_S1S2_01',
        ],
    )
    ap.add_argument('--pad-s', type=float, default=2.5)
    ap.add_argument('--max-side', type=int, default=1280)
    args = ap.parse_args()

    pose_det = YoloPersonDetector(str(MODELS / 'yolo11n-pose_640.onnx'), imgsz=640, conf_thresh=0.22, is_pose=True, num_threads=6)
    pers_det = YoloPersonDetector(str(MODELS / 'yolo11s_640.onnx'), imgsz=640, conf_thresh=0.28, is_pose=False, num_threads=6)
    haar_front = cv2.CascadeClassifier(str(Path(cv2.data.haarcascades) / 'haarcascade_frontalface_default.xml'))
    haar_prof = cv2.CascadeClassifier(str(Path(cv2.data.haarcascades) / 'haarcascade_profileface.xml'))

    # Samsung landscape videos that had bogus rotation=-90 metadata + roommate resting on left bed
    no_autorotate_files = {'20261129_202814.mp4', '20261129_205643.mp4', '20261129_200145.mp4'}
    bed_safety_boxes = {
        '20261129_202814.mp4': [(0.02, 0.16, 0.22, 0.45)],
        '20261129_205643.mp4': [(0.02, 0.18, 0.22, 0.46)],
    }

    mp = json.loads(MAP_JSON.read_text())
    wanted = set(args.runs)
    audit_rows: list[tuple[str, list[np.ndarray]]] = []

    for item in mp:
        vfile = MEDIA_DIR / item['video']['file']
        vdur = float(item['video']['dur_s'])
        for mr in item['matched_runs']:
            if mr['name'] not in wanted and 'ALL' not in wanted:
                continue
            s0 = max(0.0, float(mr['vid_start_s']) - args.pad_s)
            s1 = min(vdur, float(mr['vid_end_s']) + args.pad_s)
            out_f = OUT_DIR / f"{mr['id']}_{mr['name']}_blurred.mp4"
            print(f"[{len(audit_rows)+1}] {out_f.name} ({vfile.name} {s0:.1f}s..{s1:.1f}s, dur={s1-s0:.1f}s)...", flush=True)
            samples = blur_clip_two_pass(
                vfile, out_f, s0, s1,
                pose_det, pers_det, haar_front, haar_prof,
                max_side=args.max_side,
                no_autorotate=(vfile.name in no_autorotate_files),
                static_norm_boxes=bed_safety_boxes.get(vfile.name),
            )
            mb = out_f.stat().st_size / 1e6
            print(f"    -> Done ({mb:.1f} MB)", flush=True)
            audit_rows.append((f"{mr['id']} {mr['name']}", samples))

    # Build visual privacy audit contact sheet (N clips x 3 frames)
    if audit_rows:
        nrows = len(audit_rows)
        fig, axes = plt.subplots(nrows, 3, figsize=(12.6, 2.7 * nrows))
        if nrows == 1:
            axes = np.array([axes])
        for r, (label, imgs) in enumerate(audit_rows):
            for c in range(3):
                ax = axes[r, c]
                if c < len(imgs):
                    ax.imshow(imgs[c])
                ax.axis('off')
                if c == 0:
                    ax.set_title(f'{label} (25%)', fontsize=9.2, fontweight='bold')
                elif c == 1:
                    ax.set_title('50%', fontsize=9.0)
                else:
                    ax.set_title('75%', fontsize=9.0)
        fig.suptitle('발표용 영상 얼굴 모자이크 개인정보 검수 시트 (전 클립 25% / 50% / 75% 지점)', fontsize=12.0, fontweight='bold')
        fig.tight_layout(rect=[0, 0, 1, 0.985])
        grid_p = OUT_DIR / 'privacy_audit_grid.png'
        fig.savefig(grid_p, dpi=140)
        plt.close(fig)
        print(f'Saved privacy audit grid: {grid_p}', flush=True)


if __name__ == '__main__':
    main()
