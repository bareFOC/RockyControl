#!/usr/bin/env python3
"""Colab T4 GPU runner for Rocky Mk1 YOLO11s-Pose (20 keypoints) — comparison vs Kaggle YOLO11n-Pose."""

import os
import shutil
import subprocess
import sys
from pathlib import Path

WORK = Path("/content/out")
REPO = Path("/content/RockyControl")
VP_DIR = REPO / "training" / "vision_pose"
DATASET_DIR = Path("/content/rocky_pose_dataset")


def run(cmd, cwd=None, env=None):
    print(f"\n>>> {' '.join(str(c) for c in cmd)}", flush=True)
    subprocess.run(cmd, cwd=cwd, env=env, check=True)


def main():
    WORK.mkdir(parents=True, exist_ok=True)
    run([
        sys.executable, "-m", "pip", "install", "-q",
        "mujoco", "ultralytics", "onnxruntime", "onnx", "onnxslim",
    ])

    if REPO.exists():
        shutil.rmtree(REPO)
    run(["git", "clone", "--depth", "1", "https://github.com/bareFOC/RockyControl.git", str(REPO)])

    import torch  # noqa: PLC0415
    print(f"CUDA available: {torch.cuda.is_available()}", flush=True)
    if torch.cuda.is_available():
        print(f"GPU 0: {torch.cuda.get_device_name(0)}", flush=True)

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
        raise RuntimeError("No working headless MuJoCo GL backend.")

    gen_env = os.environ.copy()
    gen_env["MUJOCO_GL"] = gl_backend
    run(
        [
            sys.executable, "generate_dataset.py",
            "--num-train", "12000",
            "--num-val", "1200",
            "--width", "640",
            "--height", "480",
            "--seed", "101",
            "--out", str(DATASET_DIR),
        ],
        cwd=VP_DIR,
        env=gen_env,
    )
    shutil.copy2(DATASET_DIR / "sanity_grid.png", WORK / "sanity_grid.png")

    run(
        [
            sys.executable, "train_yolo_pose.py",
            "--model", "yolo11s-pose.pt",
            "--data", str(DATASET_DIR / "dataset.yaml"),
            "--epochs", "100",
            "--imgsz", "640",
            "--batch", "32",
            "--device", "0",
            "--project", str(WORK / "runs"),
            "--name", "rocky_pose_s_v1",
        ],
        cwd=VP_DIR,
    )

    for src, dst in [
        (VP_DIR / "rocky_pose.onnx", WORK / "rocky_pose_s.onnx"),
        (WORK / "runs" / "rocky_pose_s_v1" / "weights" / "best.pt", WORK / "best_s.pt"),
        (WORK / "runs" / "rocky_pose_s_v1" / "results.png", WORK / "results_s.png"),
        (WORK / "runs" / "rocky_pose_s_v1" / "results.csv", WORK / "results_s.csv"),
        (WORK / "runs" / "rocky_pose_s_v1" / "val_batch0_pred.jpg", WORK / "val_batch0_pred_s.jpg"),
    ]:
        if src.exists():
            shutil.copy2(src, dst)
            print(f"Saved output: {dst} ({dst.stat().st_size / 1e6:.2f} MB)", flush=True)
    print("COLAB_DONE!", flush=True)


if __name__ == "__main__":
    main()
