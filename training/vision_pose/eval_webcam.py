#!/usr/bin/env python3
"""Evaluate Rocky Mk1 YOLO11n-Pose (.onnx or .pt) on an image or live /dev/video3 frame.

Usage:
  python3 eval_webcam.py --weights rocky_pose.onnx --image sample.png --out eval_out.png
  python3 eval_webcam.py --weights rocky_pose.onnx --device /dev/video3 --out eval_out.png
"""

from __future__ import annotations

import argparse
import json
import subprocess
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_KEYPOINTS = SCRIPT_DIR / "keypoints.json"


def capture_v4l2_frame(device: str, out_path: Path, rotate: bool = True):
    cmd = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-f", "v4l2", "-i", device,
        "-frames:v", "1",
    ]
    if rotate:
        cmd.extend(["-vf", "transpose=2"])
    cmd.append(str(out_path))
    subprocess.run(cmd, check=True)


def letterbox(img: Image.Image, size: int) -> tuple[np.ndarray, float, tuple[int, int]]:
    w, h = img.size
    scale = min(size / w, size / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = img.resize((nw, nh), Image.BILINEAR)
    canvas = Image.new("RGB", (size, size), (114, 114, 114))
    pad_x = (size - nw) // 2
    pad_y = (size - nh) // 2
    canvas.paste(resized, (pad_x, pad_y))
    arr = np.asarray(canvas, dtype=np.float32) / 255.0
    chw = np.transpose(arr, (2, 0, 1))[None, ...]
    return chw, scale, (pad_x, pad_y)


def run_onnx(weights: Path, img: Image.Image, imgsz: int, conf_thresh: float, num_kpts: int):
    import onnxruntime as ort  # noqa: PLC0415

    sess = ort.InferenceSession(str(weights), providers=["CUDAExecutionProvider", "CPUExecutionProvider"])
    inp_name = sess.get_inputs()[0].name
    blob, scale, (pad_x, pad_y) = letterbox(img, imgsz)

    t0 = time.perf_counter()
    preds = sess.run(None, {inp_name: blob})[0]
    dt_ms = (time.perf_counter() - t0) * 1000.0

    # Ultralytics pose output: [1, 4 + 1 + 3*K, N]
    pred = preds[0].T
    scores = pred[:, 4]
    best = int(np.argmax(scores))
    best_conf = float(scores[best])
    if best_conf < conf_thresh:
        return None, best_conf, dt_ms

    row = pred[best]
    cx, cy, bw, bh = row[0:4]
    x0 = (cx - bw * 0.5 - pad_x) / scale
    y0 = (cy - bh * 0.5 - pad_y) / scale
    x1 = (cx + bw * 0.5 - pad_x) / scale
    y1 = (cy + bh * 0.5 - pad_y) / scale

    kpts = []
    for i in range(num_kpts):
        kx = (float(row[5 + i * 3 + 0]) - pad_x) / scale
        ky = (float(row[5 + i * 3 + 1]) - pad_y) / scale
        kc = float(row[5 + i * 3 + 2])
        kpts.append((kx, ky, kc))
    return ((x0, y0, x1, y1), kpts), best_conf, dt_ms


def draw_prediction(img: Image.Image, pred, schema: dict, conf: float, dt_ms: float) -> Image.Image:
    out = img.copy()
    draw = ImageDraw.Draw(out)
    if pred is None:
        draw.text((8, 8), f"No detection (max conf={conf:.2f}, {dt_ms:.1f} ms)", fill=(255, 80, 80))
        return out

    (x0, y0, x1, y1), kpts = pred
    draw.rectangle([x0, y0, x1, y1], outline=(0, 255, 180), width=2)
    group_colors = schema["group_colors_rgb"]
    kp_meta = schema["keypoints"]

    for a, b in schema["skeleton"]:
        xa, ya, ca = kpts[a]
        xb, yb, cb = kpts[b]
        if ca > 0.35 and cb > 0.35:
            col = tuple(group_colors[kp_meta[b]["group"]])
            draw.line([(xa, ya), (xb, yb)], fill=col, width=3)

    for i, (x, y, c) in enumerate(kpts):
        if c < 0.25:
            continue
        col = tuple(group_colors[kp_meta[i]["group"]])
        r = 4 if c > 0.5 else 3
        draw.ellipse([x - r, y - r, x + r, y + r], fill=col, outline=(0, 0, 0), width=1)
        draw.text((x + 5, y - 6), kp_meta[i]["name"], fill=col)

    draw.rectangle([0, 0, out.width, 20], fill=(0, 0, 0))
    draw.text((6, 4), f"rocky conf={conf:.2f} | {dt_ms:.1f} ms | {len(kpts)} kpts", fill=(0, 255, 180))
    return out


def main():
    parser = argparse.ArgumentParser(description="Run YOLO11n-Pose inference on Rocky image/webcam.")
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--keypoints", type=Path, default=DEFAULT_KEYPOINTS)
    parser.add_argument("--image", type=Path, default=None)
    parser.add_argument("--device", type=str, default="/dev/video3")
    parser.add_argument("--imgsz", type=int, default=480)
    parser.add_argument("--conf", type=float, default=0.35)
    parser.add_argument("--no-rotate", action="store_true")
    parser.add_argument("--out", type=Path, default=SCRIPT_DIR / "eval_out.png")
    args = parser.parse_args()

    schema = json.loads(args.keypoints.read_text(encoding="utf-8"))
    if args.image is not None:
        img = Image.open(args.image).convert("RGB")
    else:
        tmp = SCRIPT_DIR / "_tmp_webcam.png"
        capture_v4l2_frame(args.device, tmp, rotate=not args.no_rotate)
        img = Image.open(tmp).convert("RGB")

    pred, conf, dt_ms = run_onnx(args.weights, img, args.imgsz, args.conf, schema["num_keypoints"])
    annotated = draw_prediction(img, pred, schema, conf, dt_ms)
    annotated.save(args.out)
    print(f"Saved {args.out} (conf={conf:.3f}, latency={dt_ms:.1f} ms)")


if __name__ == "__main__":
    main()
