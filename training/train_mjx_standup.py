#!/usr/bin/env python3
"""MuJoCo + MJX (JAX) + Brax PPO trainer for Rocky Mk1 hybrid residual stand-up & balance.

Design invariants (1:1 parity with crates/rk-control/src/residual_policy.rs):
  - Sim physics dt = 0.005 s (200 Hz); policy dt = 0.020 s (50 Hz, action_repeat = 4)
  - Obs dim = 74:
      [0..3]   projected gravity in IMU body frame [gx, gy, gz] (no Euler gimbal lock)
      [3..6]   IMU body angular velocity [wx, wy, wz] / 5.0
      [6..28]  22 active joint positions relative to standing nominal
      [28..50] 22 active joint velocities / 8.0
      [50..72] 22 previous residual actions in [-1, 1]
      [72..74] phase cues: [standup_progress, is_stand_mode]
  - Act dim = 22 bounded residual offsets:
      q_target = q_ref(phase) + clamp(act * max_residual_rad)
      max_residual_rad = 0.35 rad during stand-up, 0.15 rad during upright hold
  - No cameras, no world position, no unmeasurable ground-reaction forces.
  - Domain randomization: friction, mass jitter, torque cap jitter, IMU noise, random shoves.
"""

from __future__ import annotations

import argparse
import functools
import json
import math
import os
import platform
import shutil
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Optional

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_XML = REPO_ROOT / "training" / "mujoco" / "humanoid.xml"
DEFAULT_META = REPO_ROOT / "training" / "mujoco" / "humanoid_meta.json"
DEFAULT_JAX_CACHE = REPO_ROOT / "training" / ".jax_cache"
CHECKPOINT_ROOT = REPO_ROOT / "training" / "checkpoints"

SIM_DT = 0.005
ACTION_REPEAT = 4  # 50 Hz policy over 200 Hz servo loop
CTRL_DT = SIM_DT * ACTION_REPEAT
STANDUP_DURATION_S = 2.8
RESIDUAL_STANDUP_RAD = 0.60
RESIDUAL_HOLD_RAD = 0.15


@dataclass(frozen=True)
class HardwarePreset:
    name: str
    description: str
    scope: str  # "local" or "cloud"
    requires_gpu: bool
    num_envs: int
    batch_size: int
    num_minibatches: int
    unroll_length: int
    default_timesteps_supine: int
    default_timesteps_mixed: int
    preallocate: Optional[bool]  # None leaves JAX default untouched
    mem_fraction: Optional[float]
    enable_disk_cache: bool


@dataclass(frozen=True)
class GpuInfo:
    name: str
    vram_mb: int
    driver_version: str


PRESETS: Dict[str, HardwarePreset] = {
    "cpu-smoke": HardwarePreset(
        name="cpu-smoke",
        description="CPU-only sanity check (no NVIDIA GPU required)",
        scope="local",
        requires_gpu=False,
        num_envs=4,
        batch_size=4,
        num_minibatches=2,
        unroll_length=8,
        default_timesteps_supine=2048,
        default_timesteps_mixed=2048,
        preallocate=None,
        mem_fraction=None,
        enable_disk_cache=True,
    ),
    "local-3050-4gb": HardwarePreset(
        name="local-3050-4gb",
        description="RTX 3050 Laptop / 4 GB VRAM (desktop-safe dynamic VRAM)",
        scope="local",
        requires_gpu=True,
        num_envs=256,
        batch_size=128,
        num_minibatches=16,
        unroll_length=10,
        default_timesteps_supine=4_000_000,
        default_timesteps_mixed=6_000_000,
        preallocate=False,
        mem_fraction=0.75,
        enable_disk_cache=True,
    ),
    "local-3050-8gb": HardwarePreset(
        name="local-3050-8gb",
        description="RTX 3050 Desktop / 6-8 GB VRAM (dynamic VRAM)",
        scope="local",
        requires_gpu=True,
        num_envs=512,
        batch_size=256,
        num_minibatches=16,
        unroll_length=12,
        default_timesteps_supine=6_000_000,
        default_timesteps_mixed=8_000_000,
        preallocate=False,
        mem_fraction=0.80,
        enable_disk_cache=True,
    ),
    "cloud-t4": HardwarePreset(
        name="cloud-t4",
        description="Cloud T4 / 16 GB VRAM (Colab / Kaggle)",
        scope="cloud",
        requires_gpu=True,
        num_envs=2048,
        batch_size=512,
        num_minibatches=32,
        unroll_length=16,
        default_timesteps_supine=8_000_000,
        default_timesteps_mixed=12_000_000,
        preallocate=None,
        mem_fraction=None,
        enable_disk_cache=False,
    ),
    "cloud-a100": HardwarePreset(
        name="cloud-a100",
        description="Cloud L4 / A100 / 24-80 GB VRAM (Colab Pro / RunPod)",
        scope="cloud",
        requires_gpu=True,
        num_envs=4096,
        batch_size=1024,
        num_minibatches=32,
        unroll_length=16,
        default_timesteps_supine=12_000_000,
        default_timesteps_mixed=16_000_000,
        preallocate=None,
        mem_fraction=None,
        enable_disk_cache=False,
    ),
}


def detect_os_summary() -> tuple[str, bool]:
    """Return human-readable OS string and whether it appears to be Fedora."""
    os_release = Path("/etc/os-release")
    if os_release.exists():
        data: Dict[str, str] = {}
        for line in os_release.read_text(encoding="utf-8", errors="ignore").splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                data[k.strip()] = v.strip().strip('"')
        pretty = data.get("PRETTY_NAME") or platform.platform()
        is_fedora = "fedora" in (data.get("ID", "") + " " + data.get("ID_LIKE", "")).lower()
        return pretty, is_fedora
    return platform.platform(), False


def detect_nvidia_gpu() -> Optional[GpuInfo]:
    """Probe the first NVIDIA GPU via nvidia-smi without importing JAX."""
    if shutil.which("nvidia-smi") is None:
        return None
    try:
        proc = subprocess.run(
            [
                "nvidia-smi",
                "--query-gpu=name,memory.total,driver_version",
                "--format=csv,noheader,nounits",
            ],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if proc.returncode != 0:
        return None
    first = proc.stdout.strip().splitlines()
    if not first:
        return None
    parts = [p.strip() for p in first[0].split(",")]
    if len(parts) < 3:
        return None
    try:
        vram_mb = int(float(parts[1]))
    except ValueError:
        return None
    return GpuInfo(name=parts[0], vram_mb=vram_mb, driver_version=parts[2])


def auto_select_preset_name(gpu: Optional[GpuInfo]) -> str:
    if gpu is None:
        return "cpu-smoke"
    if gpu.vram_mb <= 5120:
        return "local-3050-4gb"
    if gpu.vram_mb <= 10240:
        return "local-3050-8gb"
    if gpu.vram_mb <= 20480:
        return "cloud-t4"
    return "cloud-a100"


def resolve_preset(requested: str, gpu: Optional[GpuInfo]) -> HardwarePreset:
    if requested == "auto":
        return PRESETS[auto_select_preset_name(gpu)]
    return PRESETS[requested]


def configure_xla_env(preset: HardwarePreset) -> Dict[str, str]:
    """Apply XLA VRAM and cache settings strictly before importing JAX.

    Respects any environment variables already set by the caller.
    """
    applied: Dict[str, str] = {}
    if preset.preallocate is not None:
        val = "true" if preset.preallocate else "false"
        applied["XLA_PYTHON_CLIENT_PREALLOCATE"] = os.environ.setdefault(
            "XLA_PYTHON_CLIENT_PREALLOCATE", val
        )
    if preset.mem_fraction is not None:
        applied["XLA_PYTHON_CLIENT_MEM_FRACTION"] = os.environ.setdefault(
            "XLA_PYTHON_CLIENT_MEM_FRACTION", f"{preset.mem_fraction:.2f}"
        )
    if preset.enable_disk_cache:
        DEFAULT_JAX_CACHE.mkdir(parents=True, exist_ok=True)
        applied["JAX_COMPILATION_CACHE_DIR"] = os.environ.setdefault(
            "JAX_COMPILATION_CACHE_DIR", str(DEFAULT_JAX_CACHE)
        )
    return applied


def default_checkpoint_path(preset: HardwarePreset, stage: str) -> Path:
    suffix = "stage_a" if stage == "supine" else "stage_b"
    return CHECKPOINT_ROOT / preset.scope / f"rocky_standup_{suffix}.pkl"


def _parse_driver_major(driver_version: str) -> Optional[int]:
    try:
        return int(driver_version.split(".", 1)[0])
    except ValueError:
        return None


def print_startup_banner(
    preset: HardwarePreset,
    requested_preset: str,
    gpu: Optional[GpuInfo],
    num_envs: int,
    batch_size: int,
    num_minibatches: int,
    unroll_length: int,
    timesteps: int,
    out_path: Path,
    stage: str,
    torque_nm: float,
    xla_env: Dict[str, str],
) -> None:
    os_name, _ = detect_os_summary()
    gpu_str = (
        f"{gpu.name} ({gpu.vram_mb} MB VRAM, driver {gpu.driver_version})"
        if gpu is not None
        else "None detected (CPU)"
    )
    print("=== Rocky Mk1 MJX Stand-Up Trainer ===")
    print(f"  OS             : {os_name}")
    print(f"  Preset         : {preset.name} (requested: {requested_preset}) [{preset.scope}]")
    print(f"  GPU            : {gpu_str}")
    print(f"  Stage / Torque : {stage} | {torque_nm:.2f} N·m")
    print(
        f"  Schedule       : timesteps={timesteps:,} | num_envs={num_envs} | "
        f"batch_size={batch_size} | minibatches={num_minibatches} | unroll={unroll_length}"
    )
    if xla_env:
        env_line = ", ".join(f"{k}={v}" for k, v in xla_env.items())
        print(f"  XLA Env        : {env_line}")
    else:
        print("  XLA Env        : JAX defaults")
    print(f"  Checkpoint Out : {out_path}")


def run_preflight_check(requested_preset: str) -> int:
    """Inspect OS, NVIDIA driver, VRAM, and optional JAX CUDA visibility."""
    os_name, is_fedora = detect_os_summary()
    gpu = detect_nvidia_gpu()
    recommended = auto_select_preset_name(gpu)
    effective = resolve_preset(requested_preset, gpu)
    print("=== Rocky Mk1 GPU Preflight Check ===")
    print(f"  Python         : {platform.python_version()}")
    print(f"  OS             : {os_name}")
    if gpu is not None:
        print(f"  NVIDIA GPU     : {gpu.name}")
        print(f"  VRAM           : {gpu.vram_mb} MB")
        print(f"  Driver Version : {gpu.driver_version}")
        major = _parse_driver_major(gpu.driver_version)
        if major is not None and major < 525:
            print(
                "  WARNING        : Driver < 525 may be too old for jax[cuda12]. "
                "Update your NVIDIA driver first."
            )
    else:
        print("  NVIDIA GPU     : NOT DETECTED via nvidia-smi")
        if is_fedora:
            print(
                "  Fedora Hint    : Enable RPM Fusion nonfree and install the driver:\n"
                "                   sudo dnf install akmod-nvidia xorg-x11-drv-nvidia-cuda\n"
                "                   Then reboot and re-run `nvidia-smi`."
            )
        else:
            print(
                "  Hint           : Ensure proprietary NVIDIA drivers and `nvidia-smi` "
                "are installed (on Windows use WSL2; native Windows JAX is CPU-only)."
            )

    print(f"  Recommended    : --preset {recommended} ({PRESETS[recommended].description})")
    print(f"  Selected       : --preset {effective.name} -> {default_checkpoint_path(effective, 'supine')}")

    # Optional JAX probe (only if installed in current environment)
    try:
        configure_xla_env(effective)
        import jax  # type: ignore

        backend = jax.default_backend()
        devices = jax.devices()
        print(f"  JAX            : {jax.__version__} | backend={backend} | devices={devices}")
        if effective.requires_gpu and backend != "gpu":
            print(
                "  WARNING        : JAX did not detect CUDA! Install the CUDA wheel inside your venv:\n"
                '                   pip install -U "jax[cuda12]"'
            )
            return 1
    except ImportError:
        print(
            "  JAX            : not installed in this Python environment\n"
            "  Install Hint   : python3 -m venv .venv && source .venv/bin/activate && "
            'pip install -U "jax[cuda12]" -r training/requirements.txt'
        )
    except Exception as exc:
        print(f"  JAX WARNING    : failed to initialize JAX ({exc})")
        return 1

    print("Preflight complete.")
    return 0


def build_mjx_env(
    xml_path: Path,
    meta: dict,
    stage: str = "supine",
    torque_cap_nm: float = 0.40,
    domain_rand: bool = True,
):
    import jax
    import jax.numpy as jp
    import mujoco
    from mujoco import mjx
    from brax.envs.base import PipelineEnv, State
    from brax.io import mjcf

    mj_model = mujoco.MjModel.from_xml_path(str(xml_path))
    mj_model.opt.timestep = SIM_DT
    # Fast MJX training defaults: reduce solver iterations and disable expensive
    # all-pairs self-collision while keeping every collision geom hitting the floor.
    mj_model.opt.iterations = 4
    mj_model.opt.ls_iterations = 4
    floor_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    if floor_id >= 0:
        for g in range(mj_model.ngeom):
            if g == floor_id:
                mj_model.geom_contype[g] = 1
                mj_model.geom_conaffinity[g] = 2
            elif mj_model.geom_contype[g] != 0 or mj_model.geom_conaffinity[g] != 0:
                mj_model.geom_contype[g] = 2
                mj_model.geom_conaffinity[g] = 1
    mj_model.actuator_forcerange[:, 0] = -torque_cap_nm
    mj_model.actuator_forcerange[:, 1] = torque_cap_nm
    mjx_model = mjx.put_model(mj_model)

    active_idx = jp.array(meta["active_residual_indices"], dtype=jp.int32)
    ctrl_lo = jp.array([a["ctrl_range"][0] for a in meta["actuators"]], dtype=jp.float32)
    ctrl_hi = jp.array([a["ctrl_range"][1] for a in meta["actuators"]], dtype=jp.float32)
    role_to_idx = {a["role"]: a["index"] for a in meta["actuators"]}

    imu_quat_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_quat")
    imu_gyro_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")
    com_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_SENSOR, "robot_com")
    imu_quat_adr = int(mj_model.sensor_adr[imu_quat_id])
    imu_gyro_adr = int(mj_model.sensor_adr[imu_gyro_id])
    com_adr = int(mj_model.sensor_adr[com_id])

    # Standing nominal joint target (matches baseline Pose 4)
    q_nom = jp.zeros(len(meta["actuators"]), dtype=jp.float32)
    for r_l, r_r, val in [
        ("l_hip_pitch", "r_hip_pitch", -0.10),
        ("l_knee_pitch", "r_knee_pitch", 0.10),  # actuator shaft = 0.5 * 0.20
        ("l_ankle_pitch", "r_ankle_pitch", -0.10),
        ("l_shoulder_roll", "r_shoulder_roll", 0.06),
        ("l_elbow_pitch", "r_elbow_pitch", -0.025),
    ]:
        q_nom = q_nom.at[role_to_idx[r_l]].set(val)
        q_nom = q_nom.at[role_to_idx[r_r]].set(-val if "roll" in r_l else val)

    def quat_to_proj_gravity(quat_wxyz: jax.Array) -> jax.Array:
        w, x, y, z = quat_wxyz[0], quat_wxyz[1], quat_wxyz[2], quat_wxyz[3]
        # R^T * [0, 0, -1]
        gx = -2.0 * (x * z - w * y)
        gy = -2.0 * (y * z + w * x)
        gz = -(1.0 - 2.0 * (x * x + y * y))
        return jp.array([gx, gy, gz], dtype=jp.float32)

    def ref_pose(p: jax.Array, pitch: jax.Array) -> jax.Array:
        def smooth(x):
            x = jp.clip(x, 0.0, 1.0)
            return x * x * (3.0 - 2.0 * x)

        sit_wp = -0.18
        sh_press = jp.clip(-(pitch + sit_wp) + 0.22, 0.42, 2.02)
        sq_wp, sq_sh, sq_el = 0.44, -0.92, -0.16

        def leg_blend(a, b, u):
            return a + (b - a) * u

        s0 = jp.array([0.0, 0.04, -0.04, 0.04, 0.08, -0.04])
        frog = jp.array([1.52, 0.10, -1.84, 1.15, -0.35, 0.0])
        squat = jp.array([0.0, 0.06, -1.35, 1.025, -0.70, -0.06])
        mid = jp.array([0.0, 0.05, -0.75, 0.725, -0.70, -0.05])
        stand = jp.array([0.0, 0.0, -0.10, 0.10, -0.10, 0.0])

        u0 = smooth(p / 0.16)
        u2 = smooth((p - 0.42) / 0.24)
        u3 = smooth((p - 0.66) / 0.16)
        u4 = smooth((p - 0.82) / 0.18)

        leg = jp.where(
            p < 0.16, leg_blend(s0, frog, u0),
            jp.where(
                p < 0.42, frog,
                jp.where(
                    p < 0.66, leg_blend(frog, squat, u2),
                    jp.where(p < 0.82, leg_blend(squat, mid, u3), leg_blend(mid, stand, u4)),
                ),
            ),
        )
        wp = jp.where(
            p < 0.16, sit_wp * u0,
            jp.where(
                p < 0.42, sit_wp,
                jp.where(
                    p < 0.66, sit_wp + (sq_wp - sit_wp) * u2,
                    jp.where(p < 0.82, sq_wp + (0.26 - sq_wp) * u3, 0.26 * (1.0 - u4)),
                ),
            ),
        )
        rear_g = jp.clip(-(jp.minimum(0.0, pitch) + wp) + 0.22, 0.25, 1.35)
        sh_p = jp.where(
            p < 0.16, sh_press * u0,
            jp.where(
                p < 0.42, sh_press,
                jp.where(
                    p < 0.66, rear_g + (sq_sh - rear_g) * u2,
                    jp.where(p < 0.82, sq_sh + (-0.52 - sq_sh) * u3, -0.52 * (1.0 - u4)),
                ),
            ),
        )
        sh_r = jp.where(
            p < 0.16, 0.06 + (0.22 - 0.06) * u0,
            jp.where(
                p < 0.42, 0.20,
                jp.where(
                    p < 0.66, 0.20 + (0.16 - 0.20) * u2,
                    jp.where(p < 0.82, 0.15, 0.15 + (0.06 - 0.15) * u4),
                ),
            ),
        )
        el_p = jp.where(
            p < 0.16, -0.025 * (1.0 - u0),
            jp.where(
                p < 0.42, 0.0,
                jp.where(
                    p < 0.66, 0.5 * sq_el * u2,
                    jp.where(p < 0.82, 0.5 * (sq_el + (-0.14 - sq_el) * u3), 0.5 * (-0.14 + (-0.05 + 0.14) * u4)),
                ),
            ),
        )

        q = jp.zeros(len(meta["actuators"]), dtype=jp.float32)
        for role, val in [
            ("l_hip_yaw", leg[0]), ("r_hip_yaw", leg[0]),
            ("l_hip_roll", leg[1]), ("r_hip_roll", -leg[1]),
            ("l_hip_pitch", leg[2]), ("r_hip_pitch", leg[2]),
            ("l_knee_pitch", leg[3]), ("r_knee_pitch", leg[3]),
            ("l_ankle_pitch", leg[4]), ("r_ankle_pitch", leg[4]),
            ("l_ankle_roll", leg[5]), ("r_ankle_roll", -leg[5]),
            ("waist_pitch", wp),
            ("l_shoulder_pitch", sh_p), ("r_shoulder_pitch", sh_p),
            ("l_shoulder_roll", sh_r), ("r_shoulder_roll", -sh_r),
            ("l_elbow_pitch", el_p), ("r_elbow_pitch", el_p),
        ]:
            q = q.at[role_to_idx[role]].set(val)
        return q

    class RockyStandUpEnv(PipelineEnv):
        def __init__(self):
            sys = mjcf.load_model(mj_model)
            super().__init__(sys=sys, backend="mjx", n_frames=ACTION_REPEAT)
            self._mjx_model = mjx_model

        @property
        def observation_size(self) -> int:
            return int(meta["obs_dim"])

        @property
        def action_size(self) -> int:
            return int(meta["active_residual_dim"])

        def _make_obs(self, d: mjx.Data, prev_act: jax.Array, phase_p: jax.Array, rng: jax.Array) -> jax.Array:
            quat = d.sensordata[imu_quat_adr : imu_quat_adr + 4]
            gyro = d.sensordata[imu_gyro_adr : imu_gyro_adr + 3]
            grav = quat_to_proj_gravity(quat)
            if domain_rand:
                rng_g, rng_w = jax.random.split(rng)
                grav = grav + 0.02 * jax.random.normal(rng_g, (3,))
                grav = grav / (jp.linalg.norm(grav) + 1e-6)
                gyro = gyro + 0.05 * jax.random.normal(rng_w, (3,))
            # Extract actuator joint positions/vels via sensor data (exact parity with jointpos/jointvel sensors)
            # Sensor layout: gyro(3) + accel(3) + quat(4) + com(3) = 13, then 28 (jointpos, jointvel) pairs.
            sens_q = d.sensordata[13 : 13 + 2 * len(meta["actuators"]) : 2]
            sens_v = d.sensordata[14 : 13 + 2 * len(meta["actuators"]) : 2]
            q_err = (sens_q - q_nom)[active_idx]
            q_vel = jp.clip(sens_v[active_idx] / 8.0, -2.0, 2.0)
            is_stand = jp.where(phase_p >= 1.0, 1.0, 0.0)
            return jp.concatenate([
                grav,
                jp.clip(gyro / 5.0, -3.0, 3.0),
                q_err,
                q_vel,
                prev_act,
                jp.array([phase_p, is_stand], dtype=jp.float32),
            ])

        def reset(self, rng: jax.Array) -> State:
            rng, k_mode, k_yaw, k_j, k_obs = jax.random.split(rng, 5)
            d = mjx.make_data(self._mjx_model)
            yaw = jax.random.uniform(k_yaw, minval=-math.pi, maxval=math.pi)
            if stage == "mixed":
                choice = jax.random.randint(k_mode, (), 0, 4)
                # 0: supine (-pi/2 pitch), 1: prone (+pi/2 pitch), 2: left side (+pi/2 roll), 3: right side (-pi/2 roll)
                pitch = jp.where(choice == 0, -0.5 * math.pi, jp.where(choice == 1, 0.5 * math.pi, 0.0))
                roll = jp.where(choice == 2, 0.5 * math.pi, jp.where(choice == 3, -0.5 * math.pi, 0.0))
                root_z = 0.065
                init_phase = 0.0
            elif stage == "squat":
                # Stage 0 curriculum: near-upright deep squat -> stand + hold balance
                pitch = -0.15
                roll = 0.0
                root_z = 0.24
                init_phase = 0.66
            elif stage == "seated":
                # Stage 1 curriculum: reclined seated (-45 deg) -> push up -> stand
                pitch = -0.78
                roll = 0.0
                root_z = 0.14
                init_phase = 0.42
            elif stage == "crawl":
                # Crawl-to-stand curriculum: prone 4-point crawl posture -> push up -> stand
                pitch = 1.35
                roll = 0.0
                root_z = 0.12
                init_phase = 0.42
            else:
                pitch = -0.5 * math.pi
                roll = 0.0
                root_z = 0.065
                init_phase = 0.0
            cr, sr = jp.cos(roll * 0.5), jp.sin(roll * 0.5)
            cp, sp = jp.cos(pitch * 0.5), jp.sin(pitch * 0.5)
            cy, sy = jp.cos(yaw * 0.5), jp.sin(yaw * 0.5)
            q_root = jp.array([
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ])
            qpos = d.qpos.at[0:3].set(jp.array([0.0, 0.0, root_z]))
            qpos = qpos.at[3:7].set(q_root)
            d = d.replace(qpos=qpos, qvel=jp.zeros_like(d.qvel))
            d = mjx.forward(self._mjx_model, d)

            prev_act = jp.zeros(int(meta["active_residual_dim"]), dtype=jp.float32)
            phase_p = jp.array(init_phase, dtype=jp.float32)
            obs = self._make_obs(d, prev_act, phase_p, k_obs)
            metrics = {"com_z": jp.array(0.065), "upright": jp.array(0.0), "success": jp.array(0.0)}
            return State(
                pipeline_state=d,
                obs=obs,
                reward=jp.array(0.0),
                done=jp.array(0.0),
                metrics=metrics,
                info={"rng": rng, "prev_act": prev_act, "phase_p": phase_p, "step": jp.array(0)},
            )

        def step(self, state: State, action: jax.Array) -> State:
            action = jp.clip(action, -1.0, 1.0)
            rng, k_obs, k_push = jax.random.split(state.info["rng"], 3)
            phase_p = jp.minimum(1.0, state.info["phase_p"] + CTRL_DT / STANDUP_DURATION_S)
            max_res = jp.where(phase_p < 1.0, RESIDUAL_STANDUP_RAD, RESIDUAL_HOLD_RAD)

            d = state.pipeline_state
            quat = d.sensordata[imu_quat_adr : imu_quat_adr + 4]
            grav = quat_to_proj_gravity(quat)
            pitch_est = jp.arcsin(jp.clip(grav[0], -1.0, 1.0))

            q_base = ref_pose(phase_p, pitch_est)
            q_cmd = q_base.at[active_idx].add(action * max_res)
            q_cmd = jp.clip(q_cmd, ctrl_lo, ctrl_hi)

            # Random upright disturbance shoves in Stage B once standing
            if domain_rand and stage == "mixed":
                do_push = (phase_p >= 1.0) & (jax.random.uniform(k_push) < 0.015)
                push_v = jax.random.uniform(k_push, (2,), minval=-0.25, maxval=0.25)
                qvel_p = d.qvel.at[0:2].add(jp.where(do_push, push_v, jp.zeros(2)))
                d = d.replace(qvel=qvel_p)

            def substep(d_cur, _):
                return mjx.step(self._mjx_model, d_cur.replace(ctrl=q_cmd)), None

            d, _ = jax.lax.scan(substep, d, None, length=ACTION_REPEAT)

            quat_n = d.sensordata[imu_quat_adr : imu_quat_adr + 4]
            grav_n = quat_to_proj_gravity(quat_n)
            com = d.sensordata[com_adr : com_adr + 3]
            com_z = com[2]
            upright = -grav_n[2]  # +1.0 when perfectly upright, -1.0 when upside down

            # Physically honest rewards (zero helper forces / zero frozen feet)
            r_height = jp.exp(-jp.square((com_z - 0.22) / 0.09))
            r_upright = jp.clip(0.5 * (upright + 1.0), 0.0, 1.0) ** 2
            r_stand_bonus = jp.where((com_z > 0.19) & (upright > 0.94), 2.5, 0.0)
            vel_xy = jp.linalg.norm(d.qvel[0:2])
            r_quiet = jp.where(phase_p >= 1.0, 0.8 * jp.exp(-4.0 * vel_xy), 0.0)

            p_action_rate = 0.01 * jp.sum(jp.square(action - state.info["prev_act"]))
            p_action_mag = 0.002 * jp.sum(jp.square(action))
            p_torque = 0.005 * jp.sum(jp.square(d.actuator_force / max(torque_cap_nm, 0.1)))
            p_angvel = 0.005 * jp.sum(jp.square(d.qvel[3:6]))

            reward = 3.0 * r_height + 3.0 * r_upright + r_stand_bonus + r_quiet - p_action_rate - p_action_mag - p_torque - p_angvel
            success = ((com_z > 0.185) & (upright > 0.94)).astype(jp.float32)

            obs = self._make_obs(d, action, phase_p, k_obs)
            metrics = {**state.metrics, "com_z": com_z, "upright": upright, "success": success}
            info = {**state.info, "rng": rng, "prev_act": action, "phase_p": phase_p, "step": state.info["step"] + 1}
            return state.replace(
                pipeline_state=d,
                obs=obs,
                reward=reward,
                done=jp.array(0.0),
                metrics=metrics,
                info=info,
            )

    return RockyStandUpEnv()


def train(
    args: argparse.Namespace,
    preset: HardwarePreset,
    gpu: Optional[GpuInfo],
    xla_env: Dict[str, str],
) -> None:
    import jax
    from brax.training.agents.ppo import networks as ppo_networks
    from brax.training.agents.ppo import train as ppo
    import pickle

    backend = jax.default_backend()
    print(f"JAX backend: {backend} | devices: {jax.devices()}")
    if preset.requires_gpu and backend != "gpu":
        print(
            "WARNING: Requested GPU preset "
            f"'{preset.name}', but JAX initialized on '{backend}'. "
            "Training will be VERY slow on CPU. "
            'Install CUDA JAX via: pip install -U "jax[cuda12]" '
            "and check `python3 training/train_mjx_standup.py --check-gpu`."
        )

    meta = json.loads(args.meta.read_text(encoding="utf-8"))
    env = build_mjx_env(
        args.xml,
        meta,
        stage=args.stage,
        torque_cap_nm=args.torque_nm,
        domain_rand=not args.no_dr,
    )

    make_networks = functools.partial(
        ppo_networks.make_ppo_networks,
        policy_hidden_layer_sizes=(64, 64),
        value_hidden_layer_sizes=(128, 128),
    )

    t_start = time.monotonic()

    def progress(num_steps: int, metrics: Dict[str, Any]) -> None:
        elapsed = max(time.monotonic() - t_start, 1e-6)
        sps = num_steps / elapsed
        r = metrics.get("eval/episode_reward", float("nan"))
        s = metrics.get("eval/episode_success", float("nan"))
        cz = metrics.get("eval/episode_com_z", float("nan"))
        up = metrics.get("eval/episode_upright", float("nan"))
        print(f"step={num_steps:9d} | reward={r:8.2f} | success={s:.3f} | {sps:8.0f} steps/s | com_z={cz:.3f} | up={up:.3f}")

    # Compatibility shim for JAX >= 0.12 where jax.device_put_replicated was removed.
    if not hasattr(jax, "device_put_replicated"):
        import jax.numpy as _jnp

        def _device_put_replicated(x, devices):
            mesh = jax.sharding.Mesh(list(devices), ("_dev",))
            sharding = jax.sharding.NamedSharding(mesh, jax.sharding.PartitionSpec("_dev"))
            return jax.tree_util.tree_map(
                lambda a: jax.device_put(
                    _jnp.broadcast_to(
                        _jnp.asarray(a)[None, ...],
                        (len(devices),) + _jnp.asarray(a).shape,
                    ),
                    sharding,
                ),
                x,
            )

        jax.device_put_replicated = _device_put_replicated  # type: ignore[attr-defined]

    try:
        make_inference_fn, params, metrics = ppo.train(
            environment=env,
            num_timesteps=args.timesteps,
            num_evals=10,
            reward_scaling=1.0,
            episode_length=args.episode_len,
            normalize_observations=True,
            action_repeat=1,
            unroll_length=args.unroll_length,
            num_minibatches=args.num_minibatches,
            num_updates_per_batch=4,
            discounting=0.985,
            learning_rate=1e-4,
            entropy_cost=1e-3,
            num_envs=args.num_envs,
            batch_size=args.batch_size,
            network_factory=make_networks,
            seed=args.seed,
            progress_fn=progress,
        )
    except Exception as exc:
        msg = str(exc).lower()
        if "out of memory" in msg or "resource_exhausted" in msg or "oom" in msg:
            raise SystemExit(
                f"CUDA out of memory under preset '{preset.name}' "
                f"(num_envs={args.num_envs}, batch_size={args.batch_size}).\n"
                "Retry with `--preset local-3050-4gb` or lower `--num-envs` / `--batch-size`."
            ) from exc
        raise

    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("wb") as f:
        pickle.dump(
            {
                "params": params,
                "meta": meta,
                "stage": args.stage,
                "preset": preset.name,
                "scope": preset.scope,
                "torque_cap_nm": args.torque_nm,
                "hidden_dim": 64,
                "metrics": {
                    k: float(v)
                    for k, v in metrics.items()
                    if hasattr(v, "item") or isinstance(v, (int, float))
                },
            },
            f,
        )
    print(f"Saved checkpoint to {args.out}")


def main() -> None:
    preset_choices = ["auto", *PRESETS.keys()]
    parser = argparse.ArgumentParser(
        description="Train Rocky Mk1 hybrid residual stand-up policy (local Fedora RTX 3050 or cloud GPU)"
    )
    parser.add_argument("--preset", choices=preset_choices, default="auto")
    parser.add_argument("--check-gpu", action="store_true", help="Inspect OS, NVIDIA driver, VRAM, and JAX CUDA status")
    parser.add_argument("--dry-run", action="store_true", help="Print resolved config and exit without importing JAX/MuJoCo")
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--meta", type=Path, default=DEFAULT_META)
    parser.add_argument("--stage", choices=["squat", "seated", "crawl", "supine", "mixed"], default="supine")
    parser.add_argument("--torque-nm", type=float, default=0.40)
    parser.add_argument("--timesteps", type=int, default=None)
    parser.add_argument("--num-envs", type=int, default=None)
    parser.add_argument("--batch-size", type=int, default=None)
    parser.add_argument("--num-minibatches", type=int, default=None)
    parser.add_argument("--unroll-length", type=int, default=None)
    parser.add_argument("--episode-len", type=int, default=350, help="Policy steps (350 * 0.02s = 7.0s)")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--no-dr", action="store_true")
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    if args.check_gpu:
        raise SystemExit(run_preflight_check(args.preset))

    gpu = detect_nvidia_gpu()
    preset = resolve_preset(args.preset, gpu)

    # Apply preset defaults for any unset CLI overrides.
    if args.timesteps is None:
        args.timesteps = (
            preset.default_timesteps_supine
            if args.stage == "supine"
            else preset.default_timesteps_mixed
        )
    if args.num_envs is None:
        args.num_envs = preset.num_envs
    if args.batch_size is None:
        args.batch_size = preset.batch_size
    if args.num_minibatches is None:
        args.num_minibatches = preset.num_minibatches
    if args.unroll_length is None:
        args.unroll_length = preset.unroll_length
    if args.out is None:
        args.out = default_checkpoint_path(preset, args.stage)

    # MUST run strictly before `import jax` inside `train()`.
    xla_env = configure_xla_env(preset)

    print_startup_banner(
        preset=preset,
        requested_preset=args.preset,
        gpu=gpu,
        num_envs=args.num_envs,
        batch_size=args.batch_size,
        num_minibatches=args.num_minibatches,
        unroll_length=args.unroll_length,
        timesteps=args.timesteps,
        out_path=args.out,
        stage=args.stage,
        torque_nm=args.torque_nm,
        xla_env=xla_env,
    )

    if args.dry_run:
        print("Dry run complete (no training started).")
        return

    train(args, preset, gpu, xla_env)


if __name__ == "__main__":
    main()
