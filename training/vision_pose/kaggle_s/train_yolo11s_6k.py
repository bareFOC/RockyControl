#!/usr/bin/env python3
"""Zero-render Kaggle T4 trainer for Rocky Mk1 YOLO11s-Pose (6k train / 600 val)."""

import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

WORK = Path("/kaggle/working")
IN_DIR = Path("/kaggle/input/rocky-pose-6k-synthetic")
DS_DIR = Path("/tmp/rocky_ds")


def run(cmd, cwd=None):
    print(f"\n>>> {' '.join(str(c) for c in cmd)}", flush=True)
    subprocess.run(cmd, cwd=cwd, check=True)


def main():
    run([sys.executable, "-m", "pip", "install", "-q", "ultralytics", "onnxruntime", "onnx", "onnxslim"])

    DS_DIR.mkdir(parents=True, exist_ok=True)
    input_root = Path("/kaggle/input")
    print("Scanning /kaggle/input:", [str(p) for p in sorted(input_root.glob("*"))], flush=True)
    matches = list(input_root.rglob("dataset.yaml"))
    if matches:
        yaml_src = matches[0]
        root = yaml_src.parent
    else:
        zips = list(input_root.rglob("*.zip"))
        if not zips:
            raise FileNotFoundError(f"Could not find dataset.yaml or .zip under {input_root}")
        print(f"Extracting {zips[0]}...", flush=True)
        with zipfile.ZipFile(zips[0], "r") as zf:
            zf.extractall(DS_DIR)
        matches = list(DS_DIR.rglob("dataset.yaml"))
        if not matches:
            raise FileNotFoundError(f"Extracted {zips[0]} but dataset.yaml not found under {DS_DIR}")
        yaml_src = matches[0]
        root = yaml_src.parent

    # Rewrite dataset.yaml path cleanly for Kaggle filesystem
    yaml_dst = Path("/tmp/dataset.yaml")
    text = yaml_src.read_text(encoding="utf-8")
    lines = [f"path: {root}" if ln.startswith("path:") else ln for ln in text.splitlines()]
    yaml_dst.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"Dataset root: {root}", flush=True)
    print(f"Train images: {len(list((root / 'images' / 'train').glob('*.jpg')))}", flush=True)
    print(f"Val images:   {len(list((root / 'images' / 'val').glob('*.jpg')))}", flush=True)

    import torch  # noqa: PLC0415
    print(f"CUDA: {torch.cuda.is_available()}, GPU: {torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'none'}", flush=True)

    from ultralytics import YOLO  # noqa: PLC0415
    model = YOLO("yolo11s-pose.pt")
    results = model.train(
        data=str(yaml_dst),
        epochs=100,
        imgsz=640,
        batch=32,
        device=0,
        project=str(WORK / "runs"),
        name="rocky_pose_s_6k",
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
    best_model = YOLO(str(best_pt))
    onnx_path = best_model.export(format="onnx", imgsz=640, simplify=True, opset=17)

    for src, dst in [
        (Path(onnx_path), WORK / "rocky_pose_s.onnx"),
        (best_pt, WORK / "best_s.pt"),
        (Path(results.save_dir) / "results.png", WORK / "results_s.png"),
        (Path(results.save_dir) / "results.csv", WORK / "results_s.csv"),
        (Path(results.save_dir) / "val_batch0_pred.jpg", WORK / "val_batch0_pred_s.jpg"),
    ]:
        if src.exists():
            shutil.copy2(src, dst)
            print(f"Saved: {dst} ({dst.stat().st_size / 1e6:.2f} MB)", flush=True)

    print("KAGGLE_S_DONE!", flush=True)


if __name__ == "__main__":
    main()
