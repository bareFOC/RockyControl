#!/usr/bin/env python3
"""Deterministic URDF + robot profile -> MuJoCo MJCF converter for Rocky Mk1.

Pure Python stdlib (no numpy/trimesh/mujoco required) so it runs identically
locally, in CI, and inside Google Colab / Kaggle / RunPod notebooks.

Single source of truth inputs:
  - assets/robots/humanoid.urdf        (36 links, exact inertials, joint axes/limits, STLs)
  - assets/robots/humanoid.robot.toml  (28 actuators, coupled knee/elbow ratios, torque/vel caps)
  - assets/robots/meshes/*.stl         (exact CAD AABBs for analytical collision primitives)

Outputs:
  - training/mujoco/humanoid.xml       (MJX-ready MJCF with primitive collisions + <equality>)
  - training/mujoco/humanoid_meta.json (normalized metadata shared by audit/train/export scripts)
"""

from __future__ import annotations

import argparse
import json
import math
import os
import struct
import tomllib
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Tuple


REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_URDF = REPO_ROOT / "assets" / "robots" / "humanoid.urdf"
DEFAULT_TOML = REPO_ROOT / "assets" / "robots" / "humanoid.robot.toml"
DEFAULT_MESH_DIR = REPO_ROOT / "assets" / "robots" / "meshes"
DEFAULT_OUT_DIR = REPO_ROOT / "training" / "mujoco"

# 22 load-bearing joints controlled by the hybrid residual RL policy (excludes toes & head).
ACTIVE_RESIDUAL_JOINTS: List[str] = [
    "waist_yaw",
    "waist_roll",
    "waist_pitch",
    "r_hip_pitch",
    "r_hip_roll",
    "r_hip_yaw",
    "r_knee_upper",
    "r_ankle_roll",
    "r_ankle_pitch",
    "l_hip_pitch",
    "l_hip_roll",
    "l_hip_yaw",
    "l_knee_upper",
    "l_ankle_roll",
    "l_ankle_pitch",
    "r_shoulder_pitch",
    "r_shoulder_roll",
    "r_shoulder_yaw",
    "r_elbow_upper",
    "l_shoulder_pitch",
    "l_shoulder_roll",
    "l_shoulder_yaw",
    "l_elbow_upper",
]
# Wait — keep exact 22 count by dropping waist_yaw or check count carefully!
# 3 waist + 6 r_leg + 6 l_leg + 4 r_arm + 4 l_arm = 23.
# Drop waist_yaw (least needed for sagittal/lateral stand-up & balance) -> exact 22 active DoFs!
ACTIVE_RESIDUAL_JOINTS = [
    "waist_roll",
    "waist_pitch",
    "r_hip_pitch",
    "r_hip_roll",
    "r_hip_yaw",
    "r_knee_upper",
    "r_ankle_roll",
    "r_ankle_pitch",
    "l_hip_pitch",
    "l_hip_roll",
    "l_hip_yaw",
    "l_knee_upper",
    "l_ankle_roll",
    "l_ankle_pitch",
    "r_shoulder_pitch",
    "r_shoulder_roll",
    "r_shoulder_yaw",
    "r_elbow_upper",
    "l_shoulder_pitch",
    "l_shoulder_roll",
    "l_shoulder_yaw",
    "l_elbow_upper",
]

# Links given active MJX collision primitives (feet, shins/knees, thighs, hips, pelvis,
# chest, head, upper arms, forearms/elbows, hands, toes). Intermediate zero-extent joint
# brackets are visual-only to avoid redundant narrowphase pairs on GPU.
COLLISION_SHAPE_BY_LINK: Dict[str, str] = {
    "base_link": "box",
    "Waist_1": "box",
    "Chest_1": "box",
    "Head_1": "sphere",
    "Thigh_Right_1": "capsule",
    "Thigh_Left_1": "capsule",
    "Knee_Right_1": "sphere",
    "Knee_Left_1": "sphere",
    "Shin_Right_1": "capsule",
    "Shin_Left_1": "capsule",
    "Foot_Right_1": "box",
    "Foot_Left_1": "box",
    "Toe_1": "box",
    "Toe_Left_1": "box",
    "Upper_Arm_1": "capsule",
    "Upper_Arm_Left_1": "capsule",
    "Elbow_Right_1": "sphere",
    "Elbow_Left_1": "sphere",
    "Lower_Forearm_Right_1": "capsule",
    "Lower_Forearm_Left_1": "capsule",
    "Hand_Right_1": "box",
    "Hand_Left_1": "box",
}


def parse_vec(text: Optional[str], default: Tuple[float, float, float] = (0.0, 0.0, 0.0)) -> Tuple[float, float, float]:
    if not text:
        return default
    parts = [float(p) for p in text.strip().split()]
    if len(parts) != 3:
        raise ValueError(f"Expected 3 floats, got: {text!r}")
    return (parts[0], parts[1], parts[2])


def fmt_vec(vals: Tuple[float, ...], digits: int = 6) -> str:
    return " ".join(f"{v:.{digits}g}" for v in vals)


def rpy_to_quat_wxyz(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """Convert URDF extrinsic XYZ (R = Rz(yaw)*Ry(pitch)*Rx(roll)) to MuJoCo quat (w x y z)."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return (w, x, y, z)


def stl_bounds(path: Path) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Compute exact axis-aligned bounding box of a binary (or ASCII) STL file."""
    data = path.read_bytes()
    lo = [math.inf, math.inf, math.inf]
    hi = [-math.inf, -math.inf, -math.inf]

    is_binary = False
    if len(data) >= 84:
        tri_count = struct.unpack_from("<I", data, 80)[0]
        if 84 + tri_count * 50 == len(data):
            is_binary = True
            offset = 84
            for _ in range(tri_count):
                # Skip 12-byte normal, read 3 vertices (9 float32s)
                coords = struct.unpack_from("<9f", data, offset + 12)
                for v in range(3):
                    vx, vy, vz = coords[v * 3], coords[v * 3 + 1], coords[v * 3 + 2]
                    if vx < lo[0]: lo[0] = vx
                    if vy < lo[1]: lo[1] = vy
                    if vz < lo[2]: lo[2] = vz
                    if vx > hi[0]: hi[0] = vx
                    if vy > hi[1]: hi[1] = vy
                    if vz > hi[2]: hi[2] = vz
                offset += 50

    if not is_binary:
        for line in data.decode("utf-8", errors="ignore").splitlines():
            s = line.strip()
            if s.startswith("vertex "):
                vx, vy, vz = (float(x) for x in s.split()[1:4])
                if vx < lo[0]: lo[0] = vx
                if vy < lo[1]: lo[1] = vy
                if vz < lo[2]: lo[2] = vz
                if vx > hi[0]: hi[0] = vx
                if vy > hi[1]: hi[1] = vy
                if vz > hi[2]: hi[2] = vz

    if not math.isfinite(lo[0]):
        raise ValueError(f"Empty or unreadable STL: {path}")
    return (tuple(lo), tuple(hi))


def resolve_mesh_file(urdf_filename: str, mesh_dir: Path) -> Optional[Path]:
    name = os.path.basename(urdf_filename.replace("package://", ""))
    cand = mesh_dir / name
    return cand if cand.exists() else None


def inertial_to_mjcf_fullinertia(inertial_el: ET.Element) -> Tuple[float, Tuple[float, float, float], Tuple[float, float, float, float, float, float]]:
    mass = float(inertial_el.find("mass").attrib["value"])
    origin = inertial_el.find("origin")
    pos = parse_vec(origin.attrib.get("xyz") if origin is not None else None)
    inert = inertial_el.find("inertia")
    ixx = float(inert.attrib["ixx"])
    iyy = float(inert.attrib["iyy"])
    izz = float(inert.attrib["izz"])
    ixy = float(inert.attrib.get("ixy", "0.0"))
    ixz = float(inert.attrib.get("ixz", "0.0"))
    iyz = float(inert.attrib.get("iyz", "0.0"))
    # Enforce tiny positive floor on diagonal moments for numerical safety in MJX
    ixx = max(ixx, 1e-7)
    iyy = max(iyy, 1e-7)
    izz = max(izz, 1e-7)
    return mass, pos, (ixx, iyy, izz, ixy, ixz, iyz)


def rot_matrix_rpy(roll: float, pitch: float, yaw: float) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]:
    """URDF extrinsic XYZ rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def transform_point(
    v: Tuple[float, float, float],
    scale: Tuple[float, float, float],
    rpy: Tuple[float, float, float],
    origin: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    sv = (v[0] * scale[0], v[1] * scale[1], v[2] * scale[2])
    r = rot_matrix_rpy(*rpy)
    return (
        r[0][0] * sv[0] + r[0][1] * sv[1] + r[0][2] * sv[2] + origin[0],
        r[1][0] * sv[0] + r[1][1] * sv[1] + r[1][2] * sv[2] + origin[1],
        r[2][0] * sv[0] + r[2][1] * sv[1] + r[2][2] * sv[2] + origin[2],
    )


def collision_geom_xml(
    link_name: str,
    shape: str,
    mesh_lo: Tuple[float, float, float],
    mesh_hi: Tuple[float, float, float],
    vis_scale: Tuple[float, float, float],
    vis_origin: Tuple[float, float, float],
    vis_rpy: Tuple[float, float, float],
    indent: str,
) -> Optional[Tuple[str, dict]]:
    # Transform all 8 corners of the mesh AABB through scale -> vis_rpy -> vis_origin.
    corners = [
        transform_point((x, y, z), vis_scale, vis_rpy, vis_origin)
        for x in (mesh_lo[0], mesh_hi[0])
        for y in (mesh_lo[1], mesh_hi[1])
        for z in (mesh_lo[2], mesh_hi[2])
    ]
    lo = (min(c[0] for c in corners), min(c[1] for c in corners), min(c[2] for c in corners))
    hi = (max(c[0] for c in corners), max(c[1] for c in corners), max(c[2] for c in corners))
    cx = 0.5 * (lo[0] + hi[0])
    cy = 0.5 * (lo[1] + hi[1])
    cz = 0.5 * (lo[2] + hi[2])
    hx = max(0.5 * (hi[0] - lo[0]), 0.003)
    hy = max(0.5 * (hi[1] - lo[1]), 0.003)
    hz = max(0.5 * (hi[2] - lo[2]), 0.003)

    is_foot = link_name.startswith("Foot_") or link_name.startswith("Toe_")
    geom_class = "foot_col" if is_foot else "body_col"
    name = f"{link_name}_col"

    if shape == "box":
        xml = (
            f'{indent}<geom name="{name}" class="{geom_class}" type="box" '
            f'pos="{fmt_vec((cx, cy, cz))}" size="{fmt_vec((hx, hy, hz))}"/>'
        )
        info = {"type": "box", "pos": [cx, cy, cz], "size": [hx, hy, hz]}
    elif shape == "sphere":
        r = max(min(max(hx, hy, hz), 0.045), 0.008)
        xml = (
            f'{indent}<geom name="{name}" class="{geom_class}" type="sphere" '
            f'pos="{fmt_vec((cx, cy, cz))}" size="{r:.6g}"/>'
        )
        info = {"type": "sphere", "pos": [cx, cy, cz], "size": [r]}
    elif shape == "capsule":
        # Align capsule along the longest AABB axis
        ext = (hx, hy, hz)
        axis = max(range(3), key=lambda k: ext[k])
        other = [ext[k] for k in range(3) if k != axis]
        radius = max(0.5 * (other[0] + other[1]) * 0.85, 0.006)
        half_len = max(ext[axis] - radius, 0.004)
        p0 = [cx, cy, cz]
        p1 = [cx, cy, cz]
        p0[axis] -= half_len
        p1[axis] += half_len
        xml = (
            f'{indent}<geom name="{name}" class="{geom_class}" type="capsule" '
            f'fromto="{fmt_vec(tuple(p0))} {fmt_vec(tuple(p1))}" size="{radius:.6g}"/>'
        )
        info = {"type": "capsule", "fromto": p0 + p1, "radius": radius}
    else:
        return None
    return xml, info


def compute_standing_root_z(
    links: Dict[str, dict],
    children_by_parent: Dict[str, List[dict]],
    root_name: str,
    mesh_aabbs: Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]],
) -> float:
    """Compute exact Z height of base_link when all links are at zero angle so feet rest at z=0."""
    min_z = math.inf

    def walk(link_name: str, px: float, py: float, pz: float) -> None:
        nonlocal min_z
        link = links[link_name]
        if link["mesh_file"] and link["mesh_file"] in mesh_aabbs:
            lo, _ = mesh_aabbs[link["mesh_file"]]
            sx, sy, sz = link["vis_scale"]
            ox, oy, oz = link["vis_origin"]
            z_bot = pz + lo[2] * sz + oz
            if z_bot < min_z:
                min_z = z_bot
        for j in children_by_parent.get(link_name, []):
            ox, oy, oz = j["origin"]
            walk(j["child"], px + ox, py + oy, pz + oz)

    walk(root_name, 0.0, 0.0, 0.0)
    if not math.isfinite(min_z):
        return 0.25
    return -min_z


def build_mjcf(
    urdf_path: Path,
    toml_path: Path,
    mesh_dir: Path,
    out_dir: Path,
    torque_override_nm: Optional[float] = None,
    pd_kp: float = 12.0,
    pd_kv: float = 0.6,
) -> Tuple[Path, Path]:
    urdf_root = ET.parse(urdf_path).getroot()
    with toml_path.open("rb") as f:
        robot_cfg = tomllib.load(f)

    # Parse materials
    materials: Dict[str, Tuple[float, float, float, float]] = {}
    for m in urdf_root.findall("material"):
        color = m.find("color")
        if color is not None and "rgba" in color.attrib:
            materials[m.attrib["name"]] = tuple(float(x) for x in color.attrib["rgba"].split())

    # Parse links & compute exact binary STL bounding boxes
    links: Dict[str, dict] = {}
    mesh_aabbs: Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]] = {}
    mesh_files_used: List[str] = []
    total_mass = 0.0

    for link_el in urdf_root.findall("link"):
        name = link_el.attrib["name"]
        inert_el = link_el.find("inertial")
        if inert_el is None:
            raise ValueError(f"Link {name!r} missing <inertial>")
        mass, ipos, fullinertia = inertial_to_mjcf_fullinertia(inert_el)
        total_mass += mass

        vis_el = link_el.find("visual")
        mesh_file = None
        vis_scale = (1.0, 1.0, 1.0)
        vis_origin = (0.0, 0.0, 0.0)
        vis_rpy = (0.0, 0.0, 0.0)
        mat_name = None
        if vis_el is not None:
            o = vis_el.find("origin")
            if o is not None:
                vis_origin = parse_vec(o.attrib.get("xyz"))
                vis_rpy = parse_vec(o.attrib.get("rpy"))
            geom = vis_el.find("geometry")
            if geom is not None:
                m = geom.find("mesh")
                if m is not None:
                    resolved = resolve_mesh_file(m.attrib["filename"], mesh_dir)
                    if resolved is not None:
                        mesh_file = resolved.name
                        if mesh_file not in mesh_aabbs:
                            mesh_aabbs[mesh_file] = stl_bounds(resolved)
                            mesh_files_used.append(mesh_file)
                    if "scale" in m.attrib:
                        vis_scale = parse_vec(m.attrib["scale"], (1.0, 1.0, 1.0))
            mat_el = vis_el.find("material")
            if mat_el is not None and "name" in mat_el.attrib:
                mat_name = mat_el.attrib["name"]

        links[name] = {
            "name": name,
            "mass": mass,
            "ipos": ipos,
            "fullinertia": fullinertia,
            "mesh_file": mesh_file,
            "vis_scale": vis_scale,
            "vis_origin": vis_origin,
            "vis_rpy": vis_rpy,
            "material": mat_name,
        }

    # Parse joints
    joints: List[dict] = []
    children_by_parent: Dict[str, List[dict]] = {}
    has_parent = set()
    for j_el in urdf_root.findall("joint"):
        j_name = j_el.attrib["name"]
        j_type = j_el.attrib["type"]
        parent = j_el.find("parent").attrib["link"]
        child = j_el.find("child").attrib["link"]
        o_el = j_el.find("origin")
        origin = parse_vec(o_el.attrib.get("xyz") if o_el is not None else None)
        rpy = parse_vec(o_el.attrib.get("rpy") if o_el is not None else None)
        axis_el = j_el.find("axis")
        axis = parse_vec(axis_el.attrib.get("xyz") if axis_el is not None else None, (0.0, 0.0, 1.0))
        lim_el = j_el.find("limit")
        lower = float(lim_el.attrib.get("lower", "-3.14159")) if lim_el is not None else 0.0
        upper = float(lim_el.attrib.get("upper", "3.14159")) if lim_el is not None else 0.0
        j_rec = {
            "name": j_name,
            "type": j_type,
            "parent": parent,
            "child": child,
            "origin": origin,
            "rpy": rpy,
            "axis": axis,
            "lower": lower,
            "upper": upper,
        }
        joints.append(j_rec)
        children_by_parent.setdefault(parent, []).append(j_rec)
        has_parent.add(child)

    root_links = [n for n in links if n not in has_parent]
    if len(root_links) != 1:
        raise ValueError(f"Expected 1 root link, found {root_links}")
    root_name = root_links[0]

    # Map actuators & coupled mimic equalities from humanoid.robot.toml
    actuators_cfg = robot_cfg["actuators"]
    coupled_pairs: List[dict] = []
    joint_by_name = {j["name"]: j for j in joints}
    for act in actuators_cfg:
        if "coupled_joint" in act:
            j1 = act["urdf_joint"]
            j2 = act["coupled_joint"]
            s1 = float(act["primary_mimic_scale"])
            s2 = float(act["coupled_mimic_scale"])
            ratio = s2 / s1  # -1.0 for knees, +1.0 for elbows
            coupled_pairs.append(
                {
                    "role": act["role"],
                    "primary_joint": j1,
                    "coupled_joint": j2,
                    "primary_scale": s1,
                    "coupled_scale": s2,
                    "equality_coef": ratio,
                    "motor_to_joint_ratio": float(act.get("motor_to_joint_ratio", 1.0)),
                }
            )

    root_stand_z = compute_standing_root_z(links, children_by_parent, root_name, mesh_aabbs)

    # Emit MJCF XML
    rel_mesh_dir = os.path.relpath(mesh_dir, out_dir)
    out: List[str] = []
    out.append('<?xml version="1.0" encoding="utf-8"?>')
    out.append("<!-- @generated by training/convert_urdf_to_mjcf.py. Do not edit manually. -->")
    out.append(f'<mujoco model="{robot_cfg["name"]}">')
    out.append('  <compiler angle="radian" coordinate="local" inertiafromgeom="false" autolimits="true" meshdir="{}"/>'.format(rel_mesh_dir))
    out.append('  <option timestep="0.005" iterations="10" ls_iterations="10" integrator="implicitfast" gravity="0 0 -9.81">')
    out.append('    <flag eulerdamp="disable"/>')
    out.append("  </option>")
    out.append('  <size memory="16M"/>')
    out.append("")
    out.append("  <visual>")
    out.append('    <global offwidth="640" offheight="480"/>')
    out.append('    <quality shadowsize="2048"/>')
    out.append('    <map force="0.1" zfar="8"/>')
    out.append("  </visual>")
    out.append("")
    out.append("  <default>")
    out.append('    <joint limited="true" damping="0.08" armature="0.002" frictionloss="0.01"/>')
    out.append('    <default class="visual">')
    out.append('      <geom contype="0" conaffinity="0" group="2" density="0"/>')
    out.append("    </default>")
    out.append('    <default class="body_col">')
    out.append('      <geom contype="1" conaffinity="1" group="3" rgba="0.2 0.7 0.9 0.25" friction="0.65 0.01 0.002" solref="0.015 1.0" solimp="0.9 0.95 0.001"/>')
    out.append("    </default>")
    out.append('    <default class="foot_col">')
    out.append('      <geom contype="1" conaffinity="1" group="3" rgba="0.1 0.9 0.4 0.35" friction="0.75 0.015 0.003" solref="0.012 1.0" solimp="0.92 0.97 0.001"/>')
    out.append("    </default>")
    out.append('    <position ctrllimited="true" forcelimited="true"/>')
    out.append("  </default>")
    out.append("")
    out.append("  <asset>")
    out.append('    <texture name="grid" type="2d" builtin="checker" width="512" height="512" rgb1="0.16 0.19 0.24" rgb2="0.22 0.26 0.32"/>')
    out.append('    <material name="floor_mat" texture="grid" texrepeat="6 6" reflectance="0.1"/>')
    for m_name, rgba in sorted(materials.items()):
        out.append(f'    <material name="{m_name}" rgba="{fmt_vec(rgba, 4)}"/>')
    for mf in sorted(mesh_files_used):
        asset_name = Path(mf).stem
        scale = (0.001, 0.001, 0.001)
        # Match actual scale from first link referencing this mesh
        for linfo in links.values():
            if linfo["mesh_file"] == mf:
                scale = linfo["vis_scale"]
                break
        out.append(f'    <mesh name="{asset_name}" file="{mf}" scale="{fmt_vec(scale, 6)}"/>')
    out.append("  </asset>")
    out.append("")
    out.append("  <worldbody>")
    out.append('    <light name="key" pos="0.8 -1.0 1.8" dir="-0.4 0.5 -0.8" diffuse="0.95 0.95 0.95" specular="0.3 0.3 0.3"/>')
    out.append('    <light name="fill" pos="-0.8 1.0 1.2" dir="0.4 -0.5 -0.6" diffuse="0.45 0.50 0.60"/>')
    out.append('    <geom name="floor" type="plane" size="4 4 0.05" material="floor_mat" contype="1" conaffinity="1" friction="0.75 0.015 0.003" solref="0.012 1.0"/>')
    out.append('    <camera name="track" mode="trackcom" pos="0.0 -0.85 0.32" xyaxes="1 0 0 0 0.25 1"/>')

    collision_summary: Dict[str, dict] = {}
    imu_link = robot_cfg["imu_link"]

    def emit_body(link_name: str, pos: Tuple[float, float, float], rpy: Tuple[float, float, float], joint: Optional[dict], depth: int) -> None:
        ind = "  " * depth
        linfo = links[link_name]
        quat_attr = ""
        if any(abs(v) > 1e-8 for v in rpy):
            quat_attr = f' quat="{fmt_vec(rpy_to_quat_wxyz(*rpy))}"'
        out.append(f'{ind}<body name="{link_name}" pos="{fmt_vec(pos)}"{quat_attr}>')
        if joint is None:
            out.append(f'{ind}  <freejoint name="root"/>')
        elif joint["type"] == "revolute":
            out.append(
                f'{ind}  <joint name="{joint["name"]}" type="hinge" '
                f'axis="{fmt_vec(joint["axis"], 4)}" '
                f'range="{joint["lower"]:.6g} {joint["upper"]:.6g}"/>'
            )

        out.append(
            f'{ind}  <inertial pos="{fmt_vec(linfo["ipos"])}" '
            f'mass="{linfo["mass"]:.7g}" '
            f'fullinertia="{fmt_vec(linfo["fullinertia"], 7)}"/>'
        )

        if link_name == imu_link:
            out.append(f'{ind}  <site name="imu" pos="0 0 0.025" size="0.006" rgba="1 0.2 0.2 0.9"/>')
        if link_name == robot_cfg["left_foot_link"]:
            out.append(f'{ind}  <site name="left_foot_site" pos="0.015 0 -0.025" size="0.005" rgba="0.1 1 0.4 0.9"/>')
        if link_name == robot_cfg["right_foot_link"]:
            out.append(f'{ind}  <site name="right_foot_site" pos="0.015 0 -0.025" size="0.005" rgba="0.1 0.6 1 0.9"/>')

        if linfo["mesh_file"]:
            asset_name = Path(linfo["mesh_file"]).stem
            mat_attr = f' material="{linfo["material"]}"' if linfo["material"] else ""
            v_pos = f' pos="{fmt_vec(linfo["vis_origin"])}"' if any(abs(v) > 1e-8 for v in linfo["vis_origin"]) else ""
            v_quat = f' quat="{fmt_vec(rpy_to_quat_wxyz(*linfo["vis_rpy"]))}"' if any(abs(v) > 1e-8 for v in linfo["vis_rpy"]) else ""
            out.append(f'{ind}  <geom name="{link_name}_vis" class="visual" type="mesh" mesh="{asset_name}"{v_pos}{v_quat}{mat_attr}/>')

            shape = COLLISION_SHAPE_BY_LINK.get(link_name)
            if shape is not None:
                lo, hi = mesh_aabbs[linfo["mesh_file"]]
                res = collision_geom_xml(link_name, shape, lo, hi, linfo["vis_scale"], linfo["vis_origin"], linfo["vis_rpy"], ind + "  ")
                if res is not None:
                    c_xml, c_info = res
                    out.append(c_xml)
                    collision_summary[link_name] = c_info

        for ch_j in children_by_parent.get(link_name, []):
            emit_body(ch_j["child"], ch_j["origin"], ch_j["rpy"], ch_j, depth + 1)

        out.append(f"{ind}</body>")

    emit_body(root_name, (0.0, 0.0, root_stand_z), (0.0, 0.0, 0.0), None, 2)
    out.append("  </worldbody>")
    out.append("")

    # Contact exclusions for adjacent parent-child + symmetric hip/ankle/shoulder clearance
    out.append("  <contact>")
    for j in joints:
        out.append(f'    <exclude body1="{j["parent"]}" body2="{j["child"]}"/>')
    # Also exclude grandparent pairs across the dual-joint knees/elbows and pelvis/waist
    extra_excludes = [
        ("base_link", "Chest_1"),
        ("Waist_1", "Chest_1"),
        ("Waist_1", "Backbone_1"),
        ("Thigh_Right_1", "Shin_Right_1"),
        ("Thigh_Left_1", "Shin_Left_1"),
        ("Upper_Arm_1", "Lower_Forearm_Right_1"),
        ("Upper_Arm_Left_1", "Lower_Forearm_Left_1"),
        ("Shin_Right_1", "Foot_Right_1"),
        ("Shin_Left_1", "Foot_Left_1"),
        ("Lower_Forearm_Right_1", "Hand_Right_1"),
        ("Lower_Forearm_Left_1", "Hand_Left_1"),
        ("Hip_Joint_Right_1", "Waist_1"),
        ("Hip_Joint_Left_1", "Waist_1"),
        ("Hip_Right_1", "Waist_1"),
        ("Hip_Left_1", "Waist_1"),
        ("Shoulder_Joint_Right_1", "Chest_1"),
        ("Shoulder_Joint_Left_1", "Chest_1"),
        ("Shoulder_Right_1", "Chest_1"),
        ("Shoulder_Left_1", "Chest_1"),
        ("Head_1", "Chest_1"),
        ("Neck_1", "Chest_1"),
    ]
    seen_pairs = {(j["parent"], j["child"]) for j in joints} | {(j["child"], j["parent"]) for j in joints}
    for b1, b2 in extra_excludes:
        if (b1, b2) not in seen_pairs and b1 in links and b2 in links:
            out.append(f'    <exclude body1="{b1}" body2="{b2}"/>')
            seen_pairs.add((b1, b2))
            seen_pairs.add((b2, b1))
    out.append("  </contact>")
    out.append("")

    # Coupled dual-joint knee & elbow equality constraints
    out.append("  <equality>")
    for cp in coupled_pairs:
        out.append(
            f'    <joint name="{cp["role"]}_mimic" joint1="{cp["coupled_joint"]}" '
            f'joint2="{cp["primary_joint"]}" polycoef="0 {cp["equality_coef"]:.6g} 0 0 0" '
            f'solref="0.005 1.0" solimp="0.95 0.99 0.001"/>'
        )
    out.append("  </equality>")
    out.append("")

    # Position servo actuators with exact torque limits & coupled ranges
    out.append("  <actuator>")
    actuator_meta: List[dict] = []
    for idx, act in enumerate(actuators_cfg):
        j_name = act["urdf_joint"]
        j = joint_by_name[j_name]
        tau = float(torque_override_nm if torque_override_nm is not None else act["max_torque_nm"])
        ctrl_lo = j["lower"]
        ctrl_hi = j["upper"]
        out.append(
            f'    <position name="{act["role"]}" joint="{j_name}" '
            f'kp="{pd_kp:.4g}" kv="{pd_kv:.4g}" '
            f'ctrlrange="{ctrl_lo:.6g} {ctrl_hi:.6g}" '
            f'forcerange="{-tau:.6g} {tau:.6g}"/>'
        )
        actuator_meta.append(
            {
                "index": idx,
                "role": act["role"],
                "urdf_joint": j_name,
                "coupled_joint": act.get("coupled_joint"),
                "motor_to_joint_ratio": float(act.get("motor_to_joint_ratio", 1.0)),
                "max_torque_nm_profile": float(act["max_torque_nm"]),
                "max_torque_nm_mjcf": tau,
                "max_velocity_rad_s": float(act["max_velocity_rad_s"]),
                "ctrl_range": [ctrl_lo, ctrl_hi],
            }
        )
    out.append("  </actuator>")
    out.append("")

    # Sensors mirroring real onboard hardware ONLY (IMU gyro/accel + joint pos/vel)
    out.append("  <sensor>")
    out.append('    <gyro name="imu_gyro" site="imu"/>')
    out.append('    <accelerometer name="imu_accel" site="imu"/>')
    out.append('    <framequat name="imu_quat" objtype="site" objname="imu"/>')
    out.append('    <subtreecom name="robot_com" body="base_link"/>')
    for act in actuators_cfg:
        out.append(f'    <jointpos name="{act["role"]}_pos" joint="{act["urdf_joint"]}"/>')
        out.append(f'    <jointvel name="{act["role"]}_vel" joint="{act["urdf_joint"]}"/>')
    out.append("  </sensor>")
    out.append("</mujoco>")

    out_dir.mkdir(parents=True, exist_ok=True)
    xml_path = out_dir / "humanoid.xml"
    xml_path.write_text("\n".join(out) + "\n", encoding="utf-8")

    # Emit metadata JSON for audit/training/export scripts
    active_indices = [
        next(a["index"] for a in actuator_meta if a["urdf_joint"] == jn)
        for jn in ACTIVE_RESIDUAL_JOINTS
    ]
    meta = {
        "name": robot_cfg["name"],
        "total_mass_kg": total_mass,
        "standing_root_z_m": root_stand_z,
        "nominal_hip_height_m": float(robot_cfg["leg_geometry"]["nominal_height"]),
        "h_com_m": float(robot_cfg["h_com_m"]),
        "foot_half_length_m": float(robot_cfg["foot_half_length_m"]),
        "z_up": bool(robot_cfg["z_up"]),
        "link_count": len(links),
        "actuator_count": len(actuator_meta),
        "active_residual_dim": len(active_indices),
        "active_residual_joints": ACTIVE_RESIDUAL_JOINTS,
        "active_residual_indices": active_indices,
        "obs_dim": 3 + 3 + 3 * len(active_indices) + 2,  # grav(3)+gyro(3)+qerr+qvel+prev_a+phase(2)
        "coupled_pairs": coupled_pairs,
        "actuators": actuator_meta,
        "collisions": collision_summary,
        "pd_kp": pd_kp,
        "pd_kv": pd_kv,
        "torque_override_nm": torque_override_nm,
    }
    meta_path = out_dir / "humanoid_meta.json"
    meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    return xml_path, meta_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert Rocky Mk1 URDF + robot.toml to MJX-ready MJCF")
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--toml", type=Path, default=DEFAULT_TOML)
    parser.add_argument("--meshes", type=Path, default=DEFAULT_MESH_DIR)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    parser.add_argument("--torque-nm", type=float, default=None, help="Override actuator torque cap (N·m) for sweep")
    parser.add_argument("--kp", type=float, default=12.0)
    parser.add_argument("--kv", type=float, default=0.6)
    args = parser.parse_args()

    xml_path, meta_path = build_mjcf(
        args.urdf,
        args.toml,
        args.meshes,
        args.out_dir,
        torque_override_nm=args.torque_nm,
        pd_kp=args.kp,
        pd_kv=args.kv,
    )
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    print(f"Generated {xml_path} ({meta['link_count']} links, {meta['actuator_count']} actuators, {len(meta['collisions'])} collision proxies)")
    print(f"Total mass: {meta['total_mass_kg']:.4f} kg | Standing root Z: {meta['standing_root_z_m']:.4f} m | Obs/Act: {meta['obs_dim']}/{meta['active_residual_dim']}")


if __name__ == "__main__":
    main()
