# Rocky Mk1 — Synthetic YOLO11n-Pose Pipeline (20 Keypoints)

Trains a lightweight `yolo11n-pose` detector+keypoint estimator directly on domain-randomized MuJoCo renders of Rocky Mk1's 28-DoF CAD model (`training/mujoco/humanoid.xml`).

## Keypoints (20)
Defined in `keypoints.json` (single source of truth for generation, training, eval, and future Rust `ort` inference):
- Head (3): `head_crown`, `head_front`, `neck`
- Torso (3): `chest`, `waist`, `pelvis`
- Right Arm (3): `r_shoulder`, `r_elbow`, `r_wrist`
- Left Arm (3): `l_shoulder`, `l_elbow`, `l_wrist`
- Right Leg (4): `r_hip`, `r_knee`, `r_ankle`, `r_toe`
- Left Leg (4): `l_hip`, `l_knee`, `l_ankle`, `l_toe`

## Quick Start

### 1. Create isolated venv (using `uv`)
```bash
cd training/vision_pose
uv venv .venv
uv pip install --python .venv/bin/python mujoco numpy pillow
```

### 2. Render sanity-check grid (no dataset written)
```bash
MUJOCO_GL=egl .venv/bin/python generate_dataset.py --num-train 16 --num-val 0 --out dataset_sanity --grid-only
```
Open `dataset_sanity/sanity_grid.png` and verify all 20 keypoints land accurately on Rocky's joints.

### 3. Generate full dataset
- Fast local v1 (RTX 3050 4 GB):
  ```bash
  MUJOCO_GL=egl .venv/bin/python generate_dataset.py --num-train 3000 --num-val 300 --width 640 --height 480 --out dataset
  ```
- Production (Colab T4/L4 — use `colab_train_rocky_pose.ipynb`): 12,000 train / 1,200 val.

### 4. Train & export ONNX
```bash
uv pip install --python .venv/bin/python ultralytics onnxruntime onnx onnxslim
.venv/bin/python train_yolo_pose.py --data dataset/dataset.yaml --epochs 80 --imgsz 480 --batch 16 --device 0
```
Outputs `rocky_pose.onnx`.

### 5. Evaluate on live webcam (`/dev/video3`)
```bash
.venv/bin/python eval_webcam.py --weights rocky_pose.onnx --device /dev/video3 --imgsz 480 --out eval_out.png
```
