#!/usr/bin/env python3
"""Kaggle GPU end-to-end runner for Rocky Mk1 YOLO11n-Pose (20 keypoints).

1. Installs mujoco, ultralytics, onnxruntime, onnx, onnxslim.
2. Clones bareFOC/RockyControl at main.
3. Generates 12,000 train + 1,200 val synthetic renders (640x480) via MuJoCo EGL/OSMesa.
4. Trains yolo11n-pose (imgsz=640, batch=32, epochs=100) on Kaggle T4 GPU.
5. Copies rocky_pose.onnx, best.pt, sanity_grid.png, and results.png/csv to /kaggle/working/.
"""

import os
import shutil
import subprocess
import sys
from pathlib import Path

WORK = Path("/kaggle/working")
REPO = Path("/tmp/RockyControl")
VP_DIR = REPO / "training" / "vision_pose"
DATASET_DIR = Path("/tmp/rocky_pose_dataset")


def run(cmd, cwd=None, env=None):
    print(f"\n>>> {' '.join(str(c) for c in cmd)}", flush=True)
    subprocess.run(cmd, cwd=cwd, env=env, check=True)


def main():
    # 1) Install dependencies
    run([
        sys.executable, "-m", "pip", "install", "-q",
        "mujoco", "ultralytics", "onnxruntime", "onnx", "onnxslim",
    ])

    # 2) Clone repository
    if REPO.exists():
        shutil.rmtree(REPO)
    run(["git", "clone", "--depth", "1", "https://github.com/bareFOC/RockyControl.git", str(REPO)])

    # Check CUDA
    import torch  # noqa: PLC0415
    print(f"CUDA available: {torch.cuda.is_available()}, device_count: {torch.cuda.device_count()}", flush=True)
    if torch.cuda.is_available():
        print(f"GPU 0: {torch.cuda.get_device_name(0)}", flush=True)

    # Probe MuJoCo GL backend (prefer EGL on GPU node, fall back to OSMesa)
    gl_backend = None
    for cand in ("egl", "osmesa"):
        test_env = os.environ.copy()
        test_env["MUJOCO_GL"] = cand
        probe = subprocess.run(
            [
                sys.executable, "-c",
                "import mujoco; s=mujoco.MjSpec(); s.worldbody.add_geom(size=[0.1,0,0]); "
                "m=s.compile(); r=mujoco.Renderer(m, 64, 64); r.update_scene(mujoco.MjData(m)); "
                "img=r.render(); r.close(); print('OK', img.shape)",
            ],
            env=test_env,
            capture_output=True,
            text=True,
        )
        if probe.returncode == 0:
            gl_backend = cand
            print(f"MuJoCo GL backend verified: {cand} ({probe.stdout.strip()})", flush=True)
            break
        print(f"MuJoCo GL backend '{cand}' failed: {probe.stderr.strip()[:240]}", flush=True)

    if gl_backend is None:
        raise RuntimeError("No working headless MuJoCo GL backend (tried egl, osmesa).")

    # 3) Generate synthetic dataset into /tmp (keeps /kaggle/working clean & small!)
    gen_env = os.environ.copy()
    gen_env["MUJOCO_GL"] = gl_backend
    run(
        [
            sys.executable, "generate_dataset.py",
            "--num-train", "12000",
            "--num-val", "1200",
            "--width", "640",
            "--height", "480",
            "--out", str(DATASET_DIR),
        ],
        cwd=VP_DIR,
        env=gen_env,
    )
    shutil.copy2(DATASET_DIR / "sanity_grid.png", WORK / "sanity_grid.png")

    # 4) Train YOLO11n-Pose on GPU
    run(
        [
            sys.executable, "train_yolo_pose.py",
            "--data", str(DATASET_DIR / "dataset.yaml"),
            "--epochs", "100",
            "--imgsz", "640",
            "--batch", "32",
            "--device", "0",
            "--project", str(WORK / "runs"),
            "--name", "rocky_pose_v1",
        ],
        cwd=VP_DIR,
    )

    # 5) Collect outputs cleanly in /kaggle/working/
    for src, dst in [
        (VP_DIR / "rocky_pose.onnx", WORK / "rocky_pose.onnx"),
        (WORK / "runs" / "rocky_pose_v1" / "weights" / "best.pt", WORK / "best.pt"),
        (WORK / "runs" / "rocky_pose_v1" / "results.png", WORK / "results.png"),
        (WORK / "runs" / "rocky_pose_v1" / "results.csv", WORK / "results.csv"),
        (WORK / "runs" / "rocky_pose_v1" / "val_batch0_pred.jpg", WORK / "val_batch0_pred.jpg"),
    ]:
        if src.exists():
            shutil.copy2(src, dst)
            print(f"Saved output: {dst} ({dst.stat().st_size / 1e6:.2f} MB)", flush=True)

    print("DONE!", flush=True)


if __name__ == "__main__":
    main()
