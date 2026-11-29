#!/usr/bin/env python3
"""Export YOLO (ONNX + NCNN) and lightweight ReID (OSNet x0.25 / MobileNetV3-Small) models for Pi 5."""
from __future__ import annotations

import os
import shutil
import traceback
from pathlib import Path

import numpy as np
import onnxruntime as ort
import torch
from ultralytics import YOLO

REPO_ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = Path(os.environ.get("TRACKING_MODELS_DIR", str(REPO_ROOT / "0_tmp/adocs/tracking/models")))
OUT_DIR.mkdir(parents=True, exist_ok=True)

# 1. Export YOLO detection & pose models
TARGETS = [
    ("yolo26n.pt", [320, 416, 640], ["onnx", "ncnn"]),
    ("yolo11n.pt", [320, 416, 640], ["onnx", "ncnn"]),
    ("yolo11s.pt", [320, 416, 640], ["onnx", "ncnn"]),
    ("yolo11n-pose.pt", [320, 640], ["onnx", "ncnn"]),
]

os.chdir(OUT_DIR)
exported = []

for weights, sizes, formats in TARGETS:
    stem = Path(weights).stem
    try:
        model = YOLO(weights)
    except Exception as exc:
        print(f"[SKIP] {weights} failed to load: {exc}")
        continue

    for sz in sizes:
        for fmt in formats:
            tag = f"{stem}_{sz}"
            dst = OUT_DIR / (f"{tag}.onnx" if fmt == "onnx" else f"{tag}_ncnn_model")
            if dst.exists():
                print(f"[EXIST] {dst.name}")
                exported.append(str(dst))
                continue
            try:
                print(f"[EXPORT] {weights} imgsz={sz} format={fmt} ...")
                export_kwargs = {"format": fmt, "imgsz": sz}
                if fmt == "onnx":
                    export_kwargs.update({"opset": 17, "simplify": False})
                res = Path(model.export(**export_kwargs))
                if dst.exists():
                    if dst.is_dir():
                        shutil.rmtree(dst)
                    else:
                        dst.unlink()
                shutil.move(str(res), str(dst))
                print(f"[OK] -> {dst.name}")
                exported.append(str(dst))
            except Exception as exc:
                print(f"[FAIL] {weights} {sz} {fmt}: {exc}")
                traceback.print_exc()

# 2. Export ReID embedding model: try OSNet x0.25 pretrained (Market-1501 / MSMT17 / ImageNet) or torchvision MobileNetV3-Small
def export_reid():
    reid_onnx = OUT_DIR / "reid_osnet_x0_25_256x128.onnx"
    mobilenet_onnx = OUT_DIR / "reid_mobilenet_v3_small_256x128.onnx"

    # Try downloading official OSNet x0.25 weights (MSMT17 or Market1501 or ImageNet) via lightweight PyTorch def or huggingface
    # Also ALWAYS export MobileNetV3-Small feature extractor (576-dim L2-norm) as a guaranteed, fast, zero-dependency baseline!
    import torchvision.models as tvm
    import torch.nn as nn
    import torch.nn.functional as F

    class MobileNetReID(nn.Module):
        def __init__(self):
            super().__init__()
            m = tvm.mobilenet_v3_small(weights=tvm.MobileNet_V3_Small_Weights.DEFAULT)
            self.features = m.features
            self.avgpool = m.avgpool

        def forward(self, x):
            x = self.features(x)
            x = self.avgpool(x).flatten(1)
            return F.normalize(x, p=2, dim=1)

    if not mobilenet_onnx.exists():
        print("[EXPORT] MobileNetV3-Small ReID (256x128 -> 576-d L2)...")
        net = MobileNetReID().eval()
        dummy = torch.randn(1, 3, 256, 128)
        torch.onnx.export(
            net, dummy, str(mobilenet_onnx),
            input_names=["input"], output_names=["embedding"],
            opset_version=17, dynamo=False,
        )
        sess = ort.InferenceSession(str(mobilenet_onnx), providers=["CPUExecutionProvider"])
        out = sess.run(None, {"input": np.random.randn(1, 3, 256, 128).astype(np.float32)})[0]
        print(f"[OK] {mobilenet_onnx.name}: out shape={out.shape}, norm={np.linalg.norm(out):.4f}")
        exported.append(str(mobilenet_onnx))

    # Download pretrained OSNet-x0.25 ONNX (FP32 MSMT17 + Arm official INT8 MLAS RPi5!)
    import urllib.request
    osnet_targets = [
        ("reid_osnet_x0_25_msmt17.onnx", [
            "https://huggingface.co/kornia/osnet/resolve/main/osnet_x0_25_msmt17.onnx",
            "https://huggingface.co/anriha/osnet_x0_25_msmt17/resolve/main/osnet_x0_25_msmt17.onnx",
        ]),
        ("reid_osnet_x0_25_int8_rpi5.onnx", [
            "https://huggingface.co/Arm/osnet-x0-25-int8-mlas-onnx-raspberrypi5/resolve/main/osnet_x0_25_raspberry_onnx_optimized.onnx",
        ]),
    ]
    for fname, urls in osnet_targets:
        dst = OUT_DIR / fname
        if dst.exists():
            print(f"[EXIST] {dst.name}")
            continue
        for url in urls:
            try:
                print(f"[TRY] Downloading {fname} from {url} ...")
                req = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
                with urllib.request.urlopen(req, timeout=30) as resp:
                    data = resp.read()
                if len(data) > 200_000:
                    dst.write_bytes(data)
                    sess = ort.InferenceSession(str(dst), providers=["CPUExecutionProvider"])
                    inp = sess.get_inputs()[0]
                    shape = [1 if not isinstance(d, int) else d for d in inp.shape]
                    out = sess.run(None, {inp.name: np.random.randn(*shape).astype(np.float32)})[0]
                    print(f"[OK] {dst.name} ({len(data)/1e6:.2f} MB): in={shape} out={out.shape}")
                    exported.append(str(dst))
                    break
            except Exception as exc:
                print(f"  [skip] {exc}")
                if dst.exists():
                    dst.unlink()

export_reid()
print("\n=== EXPORT SUMMARY ===")
for p in sorted(OUT_DIR.iterdir()):
    if p.name.endswith(".pt"):
        continue
    sz_mb = (sum(f.stat().st_size for f in p.rglob("*") if f.is_file()) if p.is_dir() else p.stat().st_size) / 1e6
    print(f"  {p.name:40s} {sz_mb:6.2f} MB")
