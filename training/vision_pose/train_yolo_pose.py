#!/usr/bin/env python3
"""Train YOLO11n-Pose on Rocky Mk1 synthetic dataset and export ONNX (+ optional TFLite).

Usage:
  python3 train_yolo_pose.py --data dataset/dataset.yaml --epochs 80 --imgsz 480 --batch 16
  python3 train_yolo_pose.py --data dataset/dataset.yaml --epochs 120 --imgsz 640 --batch 32 --export-tflite
"""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description="Train YOLO11n-Pose for Rocky Mk1.")
    parser.add_argument("--data", type=Path, default=SCRIPT_DIR / "dataset" / "dataset.yaml")
    parser.add_argument("--model", type=str, default="yolo11n-pose.pt")
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--imgsz", type=int, default=480)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--device", type=str, default="0")
    parser.add_argument("--project", type=Path, default=SCRIPT_DIR / "runs")
    parser.add_argument("--name", type=str, default="rocky_pose_v1")
    parser.add_argument("--export-half", action="store_true", help="Export FP16 ONNX (GPU/NPU).")
    parser.add_argument("--export-tflite", action="store_true", help="Also export TFLite for Android.")
    args = parser.parse_args()

    from ultralytics import YOLO  # noqa: PLC0415

    model = YOLO(args.model)
    results = model.train(
        data=str(args.data),
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=args.device,
        project=str(args.project),
        name=args.name,
        pose=12.0,
        kobj=2.0,
        fliplr=0.5,
        mosaic=0.7,
        mixup=0.0,
        hsv_h=0.015,
        hsv_s=0.35,
        hsv_v=0.35,
        degrees=12.0,
        translate=0.12,
        scale=0.35,
        patience=20,
    )

    best_pt = Path(results.save_dir) / "weights" / "best.pt"
    print(f"Best weights: {best_pt}")

    best_model = YOLO(str(best_pt))
    onnx_path = best_model.export(
        format="onnx",
        imgsz=args.imgsz,
        simplify=True,
        half=args.export_half,
        opset=17,
    )
    out_onnx = SCRIPT_DIR / "rocky_pose.onnx"
    shutil.copy2(onnx_path, out_onnx)
    print(f"Exported ONNX: {out_onnx}")

    if args.export_tflite:
        tflite_path = best_model.export(format="tflite", imgsz=args.imgsz, int8=False)
        print(f"Exported TFLite: {tflite_path}")


if __name__ == "__main__":
    main()
