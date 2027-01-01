#!/usr/bin/env python3
"""Headless MuJoCo synthetic dataset generator for Rocky Mk1 YOLO11n-Pose (20 keypoints).

Renders domain-randomized RGB frames directly from training/mujoco/humanoid.xml
(no duplicated meshes), computes exact pinhole projections + depth-buffer occlusion
visibility flags, and writes Ultralytics YOLO-Pose labels, dataset.yaml, and an
annotated sanity_grid.png contact sheet.

Usage:
  MUJOCO_GL=egl python3 generate_dataset.py --num-train 32 --num-val 0 --out dataset_sanity --grid-only
  MUJOCO_GL=egl python3 generate_dataset.py --num-train 3000 --num-val 300 --out dataset
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent.parent
DEFAULT_MJCF = REPO_ROOT / "training" / "mujoco" / "humanoid.xml"
DEFAULT_KEYPOINTS = SCRIPT_DIR / "keypoints.json"


def _ensure_mujoco():
    # Auto-pick EGL on Linux if MUJOCO_GL is unset and NVIDIA/EGL is present.
    if "MUJOCO_GL" not in os.environ:
        os.environ["MUJOCO_GL"] = "egl"
    import mujoco  # noqa: PLC0415

    return mujoco


def load_schema(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def compute_camera_xyaxes(
    cam_pos: np.ndarray,
    target: np.ndarray,
    roll_rad: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return MuJoCo camera rotation matrix R_wc = [right, up, back] looking at target."""
    forward = target - cam_pos
    norm = np.linalg.norm(forward)
    if norm < 1e-6:
        forward = np.array([0.0, 1.0, 0.0])
    else:
        forward = forward / norm
    world_up = np.array([0.0, 0.0, 1.0])
    if abs(float(np.dot(forward, world_up))) > 0.97:
        world_up = np.array([1.0, 0.0, 0.0])
    right = np.cross(forward, world_up)
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    up /= np.linalg.norm(up)

    if abs(roll_rad) > 1e-5:
        c, s = math.cos(roll_rad), math.sin(roll_rad)
        right_r = c * right + s * up
        up_r = -s * right + c * up
        right, up = right_r, up_r

    back = -forward
    r_wc = np.column_stack([right, up, back])
    return r_wc, forward


def set_free_camera(model, data, cam_id: int, cam_pos: np.ndarray, target: np.ndarray, roll_rad: float, fovy_deg: float):
    r_wc, _ = compute_camera_xyaxes(cam_pos, target, roll_rad)
    # Convert right/up/back to MuJoCo camera quat (w, x, y, z)
    import mujoco  # noqa: PLC0415

    quat = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(quat, r_wc.reshape(-1))
    model.cam_pos[cam_id] = cam_pos
    model.cam_quat[cam_id] = quat
    model.cam_fovy[cam_id] = fovy_deg


def quat_from_euler_xyz(rx: float, ry: float, rz: float) -> np.ndarray:
    cx, sx = math.cos(rx * 0.5), math.sin(rx * 0.5)
    cy, sy = math.cos(ry * 0.5), math.sin(ry * 0.5)
    cz, sz = math.cos(rz * 0.5), math.sin(rz * 0.5)
    return np.array(
        [
            cx * cy * cz + sx * sy * sz,
            sx * cy * cz - cx * sy * sz,
            cx * sy * cz + sx * cy * sz,
            cx * cy * sz - sx * sy * cz,
        ],
        dtype=np.float64,
    )


def build_joint_table(model, mujoco, coupled_map: Dict[str, List]) -> List[dict]:
    joints = []
    for jid in range(model.njnt):
        jtype = model.jnt_type[jid]
        if jtype != mujoco.mjtJoint.mjJNT_HINGE:
            continue
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jid)
        if not name or name in coupled_map:
            continue
        qadr = int(model.jnt_qposadr[jid])
        lo, hi = float(model.jnt_range[jid, 0]), float(model.jnt_range[jid, 1])
        joints.append({"name": name, "qadr": qadr, "lo": lo, "hi": hi})
    return joints


def sample_pose(
    rng: random.Random,
    model,
    data,
    mujoco,
    joints: List[dict],
    coupled_map: Dict[str, List],
    regime: str,
):
    """Populate data.qpos with a valid pose and enforced coupled knee/elbow ratios."""
    data.qpos[:] = 0.0
    # Slight random root orientation (world tilt / yaw jitter; camera also orbits).
    yaw = rng.uniform(-math.pi, math.pi)
    if regime == "standing":
        rx, ry = rng.uniform(-0.06, 0.06), rng.uniform(-0.06, 0.06)
    elif regime == "sweep":
        rx, ry = rng.uniform(-0.10, 0.10), rng.uniform(-0.10, 0.10)
    else:
        rx, ry = rng.uniform(-0.22, 0.22), rng.uniform(-0.22, 0.22)

    data.qpos[0:3] = [0.0, 0.0, 0.0]
    data.qpos[3:7] = quat_from_euler_xyz(rx, ry, yaw)

    values: Dict[str, float] = {}
    if regime == "standing":
        for j in joints:
            span = j["hi"] - j["lo"]
            val = rng.gauss(0.0, 0.09 * span)
            val = max(j["lo"], min(j["hi"], val))
            data.qpos[j["qadr"]] = val
            values[j["name"]] = val
    elif regime == "sweep":
        # Near-standing with 1-3 joints driven boldly across full range (matches auto-map sweeps!)
        active = set(rng.sample([j["name"] for j in joints], k=rng.randint(1, 3)))
        for j in joints:
            span = j["hi"] - j["lo"]
            if j["name"] in active:
                val = rng.uniform(j["lo"], j["hi"])
            else:
                val = max(j["lo"], min(j["hi"], rng.gauss(0.0, 0.06 * span)))
            data.qpos[j["qadr"]] = val
            values[j["name"]] = val
    else:
        for j in joints:
            val = rng.uniform(j["lo"], j["hi"])
            data.qpos[j["qadr"]] = val
            values[j["name"]] = val

    # Enforce coupled knee & elbow mimic joints.
    for child_name, (parent_name, coef) in coupled_map.items():
        cjid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, child_name)
        if cjid >= 0 and parent_name in values:
            qadr = int(model.jnt_qposadr[cjid])
            data.qpos[qadr] = values[parent_name] * float(coef)

    mujoco.mj_forward(model, data)

    # Seat lowest foot/toe/body slightly near z=0 so contact-like grounding looks natural.
    min_z = float("inf")
    for body_name in ("Foot_Right_1", "Foot_Left_1", "Toe_1", "Toe_Left_1"):
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        if bid >= 0:
            min_z = min(min_z, float(data.xpos[bid, 2]))
    if math.isfinite(min_z):
        data.qpos[2] -= min_z - 0.015
        mujoco.mj_forward(model, data)


def randomize_appearance(rng: random.Random, model, mat_ids: Dict[str, int], floor_geom_id: int, hide_floor: bool):
    # Lighting jitter
    for lid in range(model.nlight):
        az = rng.uniform(0.0, 2.0 * math.pi)
        dist = rng.uniform(0.7, 2.2)
        z = rng.uniform(0.6, 2.4)
        pos = np.array([dist * math.cos(az), dist * math.sin(az), z])
        model.light_pos[lid] = pos
        d = -pos / max(np.linalg.norm(pos), 1e-5)
        model.light_dir[lid] = d
        bright = rng.uniform(0.55, 1.15) if lid == 0 else rng.uniform(0.20, 0.70)
        tint = np.array([rng.uniform(0.88, 1.08), rng.uniform(0.88, 1.08), rng.uniform(0.85, 1.10)])
        model.light_diffuse[lid] = np.clip(bright * tint, 0.05, 1.0)
        model.light_specular[lid] = np.clip(rng.uniform(0.05, 0.45) * tint, 0.0, 1.0)

    # Robot material albedo jitter (keeps semantic orange vs white contrast)
    if "plastic_matte_white" in mat_ids:
        w = rng.uniform(0.76, 0.99)
        model.mat_rgba[mat_ids["plastic_matte_white"]] = [
            np.clip(w + rng.uniform(-0.04, 0.03), 0.60, 1.0),
            np.clip(w + rng.uniform(-0.04, 0.03), 0.60, 1.0),
            np.clip(w + rng.uniform(-0.06, 0.04), 0.58, 1.0),
            1.0,
        ]
    if "rambros_orange" in mat_ids:
        model.mat_rgba[mat_ids["rambros_orange"]] = [
            np.clip(rng.uniform(0.82, 1.0), 0.0, 1.0),
            np.clip(rng.uniform(0.32, 0.60), 0.0, 1.0),
            np.clip(rng.uniform(0.01, 0.16), 0.0, 1.0),
            1.0,
        ]

    # Floor appearance or transparent-for-compositing
    if floor_geom_id >= 0:
        if hide_floor:
            model.geom_rgba[floor_geom_id, 3] = 0.0
        else:
            model.geom_rgba[floor_geom_id] = [
                rng.uniform(0.18, 0.82),
                rng.uniform(0.16, 0.80),
                rng.uniform(0.14, 0.78),
                1.0,
            ]


def generate_procedural_background(rng: random.Random, np_rng: np.random.Generator, width: int, height: int) -> np.ndarray:
    """Create diverse cluttered room/workbench backgrounds including orange & white distractors."""
    mode = rng.choice(["gradient_clutter", "workbench", "noisy_blocks", "dark_room", "bright_room"])
    if mode == "dark_room":
        c1 = np_rng.uniform(15, 70, size=(3,))
        c2 = np_rng.uniform(25, 95, size=(3,))
    elif mode == "bright_room":
        c1 = np_rng.uniform(140, 235, size=(3,))
        c2 = np_rng.uniform(120, 225, size=(3,))
    else:
        c1 = np_rng.uniform(40, 210, size=(3,))
        c2 = np_rng.uniform(40, 210, size=(3,))

    yy = np.linspace(0.0, 1.0, height, dtype=np.float32)[:, None, None]
    xx = np.linspace(0.0, 1.0, width, dtype=np.float32)[None, :, None]
    bg = c1[None, None, :] * (1.0 - yy) + c2[None, None, :] * yy
    if rng.random() < 0.5:
        bg = 0.75 * bg + 0.25 * (c1 * (1.0 - xx) + c2 * xx)

    img = Image.fromarray(np.clip(bg, 0, 255).astype(np.uint8), mode="RGB")
    draw = ImageDraw.Draw(img)

    # Workbench/tabletop horizon band
    if mode == "workbench" or rng.random() < 0.45:
        hy = rng.randint(int(height * 0.45), int(height * 0.82))
        tc = tuple(int(v) for v in np_rng.uniform(55, 195, size=(3,)))
        draw.rectangle([0, hy, width, height], fill=tc)

    # Random cluttered rectangles / cables / shelves
    num_shapes = rng.randint(6, 22)
    for _ in range(num_shapes):
        x0 = rng.randint(-40, width - 10)
        y0 = rng.randint(-40, height - 10)
        x1 = x0 + rng.randint(15, width // 2)
        y1 = y0 + rng.randint(12, height // 2)
        # Occasionally inject orange or white distractors so the net learns Rocky's geometry!
        r = rng.random()
        if r < 0.12:
            col = (rng.randint(200, 255), rng.randint(90, 155), rng.randint(10, 60))
        elif r < 0.24:
            wv = rng.randint(205, 250)
            col = (wv, wv, rng.randint(195, 250))
        else:
            col = (rng.randint(15, 230), rng.randint(15, 230), rng.randint(15, 230))
        if rng.random() < 0.75:
            draw.rectangle([x0, y0, x1, y1], fill=col)
        else:
            draw.ellipse([x0, y0, x1, y1], fill=col)

    # Random thin wires/cables in background
    for _ in range(rng.randint(0, 8)):
        pts = [(rng.randint(0, width), rng.randint(0, height)) for _ in range(rng.randint(2, 4))]
        wcol = tuple(rng.randint(10, 210) for _ in range(3))
        draw.line(pts, fill=wcol, width=rng.randint(1, 5))

    if rng.random() < 0.55:
        img = img.filter(ImageFilter.GaussianBlur(radius=rng.uniform(0.5, 2.5)))

    return np.asarray(img, dtype=np.uint8)


def project_point(
    p_world: np.ndarray,
    cam_pos: np.ndarray,
    r_wc: np.ndarray,
    fovy_deg: float,
    width: int,
    height: int,
) -> Tuple[float, float, float]:
    """Return (u, v, z_depth) in pixel coords (origin top-left) and meters in front of camera."""
    p_c = r_wc.T @ (p_world - cam_pos)
    z = float(-p_c[2])
    if z <= 1e-4:
        return -1.0, -1.0, z
    fy = (height * 0.5) / math.tan(math.radians(fovy_deg) * 0.5)
    fx = fy
    u = (width * 0.5) + fx * (float(p_c[0]) / z)
    v = (height * 0.5) - fy * (float(p_c[1]) / z)
    return u, v, z


def compute_robot_bbox(
    seg_geom: np.ndarray,
    robot_geom_mask: np.ndarray,
    kpts: List[Tuple[float, float, int]],
    width: int,
    height: int,
) -> Optional[Tuple[float, float, float, float]]:
    ys, xs = np.where(robot_geom_mask)
    if xs.size < 20:
        return None
    x0, x1 = float(xs.min()), float(xs.max())
    y0, y1 = float(ys.min()), float(ys.max())
    # Ensure bbox covers visible keypoints slightly padded
    pad = 4.0
    for u, v, vis in kpts:
        if vis > 0:
            x0 = min(x0, u)
            x1 = max(x1, u)
            y0 = min(y0, v)
            y1 = max(y1, v)
    x0 = max(0.0, x0 - pad)
    y0 = max(0.0, y0 - pad)
    x1 = min(float(width - 1), x1 + pad)
    y1 = min(float(height - 1), y1 + pad)
    bw = x1 - x0
    bh = y1 - y0
    if bw < 8.0 or bh < 8.0:
        return None
    cx = (x0 + x1) * 0.5 / width
    cy = (y0 + y1) * 0.5 / height
    return cx, cy, bw / width, bh / height


def apply_sensor_augmentations(
    rgb: np.ndarray,
    rng: random.Random,
    np_rng: np.random.Generator,
    kpts: List[Tuple[float, float, int]],
) -> Tuple[np.ndarray, List[Tuple[float, float, int]]]:
    out = rgb.astype(np.float32)

    # Exposure & white-balance jitter
    gain = rng.uniform(0.80, 1.22)
    wb = np.array([rng.uniform(0.92, 1.08), rng.uniform(0.94, 1.06), rng.uniform(0.90, 1.12)], dtype=np.float32)
    bias = rng.uniform(-10.0, 10.0)
    out = out * gain * wb[None, None, :] + bias

    # Gaussian sensor noise
    if rng.random() < 0.85:
        sigma = rng.uniform(1.5, 9.0)
        out += np_rng.normal(0.0, sigma, size=out.shape).astype(np.float32)

    out_u8 = np.clip(out, 0, 255).astype(np.uint8)

    # Slight motion/defocus blur
    if rng.random() < 0.35:
        out_u8 = np.asarray(
            Image.fromarray(out_u8).filter(ImageFilter.GaussianBlur(radius=rng.uniform(0.4, 1.2))),
            dtype=np.uint8,
        ).copy()

    # Optional random distractor occlusion patch (simulates hand/cable/stand crossing view)
    new_kpts = list(kpts)
    if rng.random() < 0.25:
        h, w, _ = out_u8.shape
        pw = rng.randint(w // 14, w // 6)
        ph = rng.randint(h // 14, h // 6)
        px0 = rng.randint(0, w - pw)
        py0 = rng.randint(0, h - ph)
        patch_col = np.array([rng.randint(20, 220), rng.randint(20, 220), rng.randint(20, 220)], dtype=np.uint8)
        out_u8[py0 : py0 + ph, px0 : px0 + pw] = patch_col
        for idx, (u, v, vis) in enumerate(new_kpts):
            if vis == 2 and px0 <= u < px0 + pw and py0 <= v < py0 + ph:
                new_kpts[idx] = (u, v, 1)

    return out_u8, new_kpts


def annotate_image(
    rgb: np.ndarray,
    bbox_norm: Tuple[float, float, float, float],
    kpts: List[Tuple[float, float, int]],
    schema: dict,
    title: Optional[str] = None,
) -> Image.Image:
    h, w, _ = rgb.shape
    img = Image.fromarray(rgb)
    draw = ImageDraw.Draw(img)

    # Bounding box
    cx, cy, bw, bh = bbox_norm
    x0 = (cx - bw * 0.5) * w
    y0 = (cy - bh * 0.5) * h
    x1 = (cx + bw * 0.5) * w
    y1 = (cy + bh * 0.5) * h
    draw.rectangle([x0, y0, x1, y1], outline=(0, 255, 180), width=2)

    group_colors = schema["group_colors_rgb"]
    kp_meta = schema["keypoints"]

    # Skeleton edges
    for a, b in schema["skeleton"]:
        ua, va, visa = kpts[a]
        ub, vb, visb = kpts[b]
        if visa > 0 and visb > 0:
            col = tuple(group_colors[kp_meta[b]["group"]])
            draw.line([(ua, va), (ub, vb)], fill=col, width=2)

    # Keypoint dots (filled = visible v=2, hollow = occluded v=1)
    for idx, (u, v, vis) in enumerate(kpts):
        if vis <= 0:
            continue
        col = tuple(group_colors[kp_meta[idx]["group"]])
        r = 3 if vis == 2 else 2
        if vis == 2:
            draw.ellipse([u - r, v - r, u + r, v + r], fill=col, outline=(0, 0, 0), width=1)
        else:
            draw.ellipse([u - r, v - r, u + r, v + r], outline=col, width=1)

    if title:
        draw.rectangle([0, 0, w, 18], fill=(0, 0, 0))
        draw.text((4, 3), title, fill=(255, 255, 255))
    return img


def make_sanity_grid(images: List[Image.Image], out_path: Path, cols: int = 4):
    if not images:
        return
    w, h = images[0].size
    rows = math.ceil(len(images) / cols)
    grid = Image.new("RGB", (cols * w, rows * h), (16, 16, 20))
    for i, im in enumerate(images):
        r, c = divmod(i, cols)
        grid.paste(im, (c * w, r * h))
    grid.save(out_path, quality=92)


def write_dataset_yaml(out_dir: Path, schema: dict):
    flip_idx = schema["flip_idx"]
    kpt_names = "\n".join(f"  # {kp['id']:2d}: {kp['name']}" for kp in schema["keypoints"])
    content = (
        f"# Auto-generated by training/vision_pose/generate_dataset.py\n"
        f"path: {out_dir.resolve()}\n"
        f"train: images/train\n"
        f"val: images/val\n"
        f"\n"
        f"kpt_shape: [{schema['num_keypoints']}, 3]\n"
        f"flip_idx: {flip_idx}\n"
        f"\n"
        f"names:\n"
        f"  0: rocky\n"
        f"\n"
        f"# Keypoint index legend:\n"
        f"{kpt_names}\n"
    )
    (out_dir / "dataset.yaml").write_text(content, encoding="utf-8")


def render_split(
    split_name: str,
    count: int,
    out_dir: Path,
    model,
    data,
    renderer,
    mujoco,
    schema: dict,
    joints: List[dict],
    kp_body_ids: List[int],
    kp_offsets: np.ndarray,
    kp_margins: List[float],
    mat_ids: Dict[str, int],
    floor_geom_id: int,
    cam_id: int,
    width: int,
    height: int,
    rng: random.Random,
    np_rng: np.random.Generator,
    grid_samples: List[Image.Image],
    max_grid: int,
    grid_only: bool,
):
    if count <= 0:
        return

    img_dir = out_dir / "images" / split_name
    lbl_dir = out_dir / "labels" / split_name
    if not grid_only:
        img_dir.mkdir(parents=True, exist_ok=True)
        lbl_dir.mkdir(parents=True, exist_ok=True)

    coupled_map = schema["coupled_joints"]
    saved = 0
    attempts = 0
    max_attempts = count * 4

    while saved < count and attempts < max_attempts:
        attempts += 1
        # Choose pose regime: 35% standing, 25% sweep, 40% wide full-body
        u_reg = rng.random()
        if u_reg < 0.35:
            regime = "standing"
        elif u_reg < 0.60:
            regime = "sweep"
        else:
            regime = "full"

        sample_pose(rng, model, data, mujoco, joints, coupled_map, regime)

        # Compute robot center from pelvis/chest average
        pelvis_id = kp_body_ids[5]
        chest_id = kp_body_ids[3]
        center = 0.5 * (data.xpos[pelvis_id] + data.xpos[chest_id])
        target = center + np.array([rng.uniform(-0.04, 0.04), rng.uniform(-0.04, 0.04), rng.uniform(-0.05, 0.05)])

        # Camera orbit/elevation/distance/roll/FOV
        az = rng.uniform(0.0, 2.0 * math.pi)
        elev_deg = rng.uniform(-18.0, 42.0)
        elev = math.radians(elev_deg)
        dist = rng.uniform(0.68, 1.55)
        fovy = rng.uniform(38.0, 62.0)
        roll = rng.uniform(-0.18, 0.18)
        cam_pos = target + np.array(
            [
                dist * math.cos(elev) * math.cos(az),
                dist * math.cos(elev) * math.sin(az),
                dist * math.sin(elev),
            ]
        )
        set_free_camera(model, data, cam_id, cam_pos, target, roll, fovy)
        mujoco.mj_forward(model, data)

        # Choose composited background (65%) vs MuJoCo floor (35%)
        hide_floor = rng.random() < 0.65
        randomize_appearance(rng, model, mat_ids, floor_geom_id, hide_floor)

        # Render RGB
        renderer.disable_depth_rendering()
        renderer.disable_segmentation_rendering()
        renderer.update_scene(data, camera=cam_id)
        rgb = renderer.render().copy()

        # Render Depth (meters along camera -Z)
        renderer.enable_depth_rendering()
        renderer.update_scene(data, camera=cam_id)
        depth = renderer.render().copy()
        renderer.disable_depth_rendering()

        # Render Segmentation (geom id in channel 0; -1 is background)
        renderer.enable_segmentation_rendering()
        renderer.update_scene(data, camera=cam_id)
        seg = renderer.render().copy()
        renderer.disable_segmentation_rendering()

        # Identify robot pixels: geom_id >= 0 and not floor geom
        seg_objtype = seg[:, :, 1]
        seg_objid = seg[:, :, 0]
        is_geom = seg_objtype == int(mujoco.mjtObj.mjOBJ_GEOM)
        robot_mask = is_geom & (seg_objid >= 0) & (seg_objid != floor_geom_id)
        if robot_mask.sum() < 400:
            continue

        # Composite procedural cluttered background when floor is hidden
        if hide_floor:
            bg = generate_procedural_background(rng, np_rng, width, height)
            rgb = np.where(robot_mask[:, :, None], rgb, bg)

        # Project all 20 keypoints & compute depth-based visibility flags
        r_wc = data.cam_xmat[cam_id].reshape(3, 3)
        cam_p = data.cam_xpos[cam_id]
        kpts: List[Tuple[float, float, int]] = []
        vis_count = 0
        for i, bid in enumerate(kp_body_ids):
            bpos = data.xpos[bid]
            bmat = data.xmat[bid].reshape(3, 3)
            p_world = bpos + bmat @ kp_offsets[i]
            u, v, z = project_point(p_world, cam_p, r_wc, fovy, width, height)
            if z <= 0.05 or u < 0.0 or u >= width or v < 0.0 or v >= height:
                kpts.append((0.0, 0.0, 0))
                continue
            iu = int(round(u))
            iv = int(round(v))
            x0, x1 = max(0, iu - 2), min(width, iu + 3)
            y0, y1 = max(0, iv - 2), min(height, iv + 3)
            z_ren = float(np.min(depth[y0:y1, x0:x1]))
            # Visible if rendered surface is not significantly closer than joint center
            vis = 2 if z_ren >= (z - kp_margins[i]) else 1
            vis_count += 1
            kpts.append((u, v, vis))

        if vis_count < 8:
            continue

        bbox = compute_robot_bbox(seg_objid, robot_mask, kpts, width, height)
        if bbox is None:
            continue

        rgb_aug, kpts = apply_sensor_augmentations(rgb, rng, np_rng, kpts)

        if len(grid_samples) < max_grid:
            grid_samples.append(annotate_image(rgb_aug, bbox, kpts, schema, title=f"{split_name} #{saved} ({regime})"))

        if not grid_only:
            stem = f"{split_name}_{saved:06d}"
            Image.fromarray(rgb_aug).save(img_dir / f"{stem}.jpg", quality=92)
            cx, cy, bw, bh = bbox
            kp_tokens = []
            for u, v, vis in kpts:
                if vis == 0:
                    kp_tokens.extend(["0.000000", "0.000000", "0"])
                else:
                    kp_tokens.extend(
                        [
                            f"{max(0.0, min(1.0, u / width)):.6f}",
                            f"{max(0.0, min(1.0, v / height)):.6f}",
                            str(vis),
                        ]
                    )
            line = f"0 {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f} " + " ".join(kp_tokens) + "\n"
            (lbl_dir / f"{stem}.txt").write_text(line, encoding="utf-8")

        saved += 1
        if saved % 250 == 0 or saved == count:
            print(f"[{split_name}] rendered {saved}/{count} frames (attempts={attempts})")


def main():
    parser = argparse.ArgumentParser(description="Generate synthetic YOLO11n-Pose dataset for Rocky Mk1.")
    parser.add_argument("--mjcf", type=Path, default=DEFAULT_MJCF)
    parser.add_argument("--keypoints", type=Path, default=DEFAULT_KEYPOINTS)
    parser.add_argument("--out", type=Path, default=SCRIPT_DIR / "dataset")
    parser.add_argument("--num-train", type=int, default=3000)
    parser.add_argument("--num-val", type=int, default=300)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--grid-count", type=int, default=16)
    parser.add_argument("--grid-only", action="store_true", help="Only write sanity_grid.png (skip full dataset).")
    args = parser.parse_args()

    mujoco = _ensure_mujoco()
    schema = load_schema(args.keypoints)
    rng = random.Random(args.seed)
    np_rng = np.random.default_rng(args.seed)

    # Load model via MjSpec so we can add a dedicated free camera & match offscreen size cleanly.
    spec = mujoco.MjSpec.from_file(str(args.mjcf))
    spec.visual.global_.offwidth = max(spec.visual.global_.offwidth, args.width)
    spec.visual.global_.offheight = max(spec.visual.global_.offheight, args.height)
    spec.worldbody.add_camera(name="synth_cam", pos=[0.0, -0.9, 0.35], quat=[1, 0, 0, 0], fovy=50)
    model = spec.compile()
    data = mujoco.MjData(model)

    cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "synth_cam")
    floor_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    mat_ids = {}
    for mname in ("plastic_matte_white", "rambros_orange"):
        mid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, mname)
        if mid >= 0:
            mat_ids[mname] = mid

    kp_body_ids = []
    kp_offsets = []
    kp_margins = []
    for kp in schema["keypoints"]:
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, kp["body"])
        if bid < 0:
            raise RuntimeError(f"Keypoint body '{kp['body']}' not found in {args.mjcf}")
        kp_body_ids.append(bid)
        kp_offsets.append(kp["offset"])
        kp_margins.append(float(kp.get("occ_margin_m", 0.04)))
    kp_offsets_arr = np.asarray(kp_offsets, dtype=np.float64)

    joints = build_joint_table(model, mujoco, schema["coupled_joints"])
    print(f"Loaded {args.mjcf.name}: {len(joints)} independent hinges, {len(kp_body_ids)} keypoints")

    args.out.mkdir(parents=True, exist_ok=True)
    renderer = mujoco.Renderer(model, height=args.height, width=args.width)
    grid_samples: List[Image.Image] = []

    try:
        render_split(
            "train", args.num_train, args.out, model, data, renderer, mujoco, schema,
            joints, kp_body_ids, kp_offsets_arr, kp_margins, mat_ids, floor_geom_id,
            cam_id, args.width, args.height, rng, np_rng, grid_samples, args.grid_count, args.grid_only,
        )
        render_split(
            "val", args.num_val, args.out, model, data, renderer, mujoco, schema,
            joints, kp_body_ids, kp_offsets_arr, kp_margins, mat_ids, floor_geom_id,
            cam_id, args.width, args.height, rng, np_rng, grid_samples, args.grid_count, args.grid_only,
        )
    finally:
        renderer.close()

    grid_path = args.out / "sanity_grid.png"
    make_sanity_grid(grid_samples, grid_path, cols=4)
    print(f"Wrote annotated sanity sheet: {grid_path}")

    if not args.grid_only:
        write_dataset_yaml(args.out, schema)
        print(f"Wrote dataset config: {args.out / 'dataset.yaml'}")


if __name__ == "__main__":
    main()
