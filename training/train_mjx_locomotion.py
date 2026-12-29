#!/usr/bin/env python3
"""MuJoCo + MJX (JAX) + Brax PPO trainer for Rocky Mk1 blind rough-terrain locomotion.

Follows the proven conventions and fixes of `training/train_mjx_standup.py` while
targeting `DirectPdTarget` `.rkskill` v1 policies with:
  - Fast MJX solver (`iterations=4`, `ls_iterations=4`) and floor-vs-robot
    collision bitmask (`floor: 1/2`, `robot: 2/1`).
  - `mjcf.load_model(mj_model)` compatibility with `brax 0.14.2` / `mujoco 4.2.0`.
  - Wrapper-safe `state.metrics` / `state.info` updates (`{**state.metrics, ...}`).
  - Observation history stacking (`history_len = 5`, shape `(5, 76)` -> `380`).
  - Command conditioning (`[vx, vy, vyaw, target_height]`).
  - Skill presets: `crawl` (low-CoM 4-point prone crawl), `crouch`, `walk_rough`.
  - Gentle action/torque smoothness penalties so PPO stays stable.
  - Optional `.rkskill` v1 export via `--export-rkskill`.
"""

from __future__ import annotations

import argparse
import functools
import json
import math
import pickle
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = str(Path(__file__).resolve().parent)
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

from export_rkskill import MODE_DIRECT_PD_TARGET, export_from_pickle
from train_mjx_standup import (
    ACTION_REPEAT,
    CHECKPOINT_ROOT,
    CTRL_DT,
    DEFAULT_META,
    DEFAULT_XML,
    PRESETS,
    SIM_DT,
    HardwarePreset,
    configure_xla_env,
    detect_nvidia_gpu,
    resolve_preset,
)

SINGLE_FRAME_OBS_DIM = 76  # grav(3) + gyro(3) + q(22) + dq(22) + prev_act(22) + cmd(4)
DEFAULT_HISTORY_LEN = 5
COMMAND_DIM = 4  # [vx, vy, vyaw, target_height]
ACT_DIM = 22
DEFAULT_HIDDEN_DIM = 128
DEFAULT_TORQUE_NM = 0.40
CMD_RESAMPLE_STEPS = 250
HUMAN_LIKE_GAIT_SKILLS = ("walk_rough", "jog", "run", "stairs_blind", "walk_slippery")
FLIGHT_GAIT_SKILLS = ("jog", "run")
PRONE_CRAWL_SKILLS = ("crawl", "military_crawl", "lying_to_crawl")
FOOT_CONTACT_THRESHOLD_M = 0.010
FOOT_BOX_HALF_Z_M = 0.0124955
TOE_BOX_HALF_Z_M = 0.006


@dataclass(frozen=True)
class TerrainRandConfig:
    """Blind rough-terrain and dynamics domain randomization ranges."""

    # Heightfield bumps
    hfield_enabled: bool = True
    hfield_bump_min_m: float = 0.00
    hfield_bump_max_m: float = 0.045
    hfield_grid_size: int = 64
    hfield_patch_size_m: float = 4.0

    # Slopes (±12°)
    slope_deg_range: Tuple[float, float] = (-12.0, 12.0)

    # Contact friction
    friction_range: Tuple[float, float] = (0.35, 1.20)

    # Mass & CoM jitter (±15%)
    mass_scale_range: Tuple[float, float] = (0.85, 1.15)
    com_offset_range_m: Tuple[float, float] = (-0.015, 0.015)

    # Actuator torque capability scaling
    torque_scale_range: Tuple[float, float] = (0.85, 1.10)

    # Control latency (0–15 ms -> 0..3 sim ticks at 5 ms SIM_DT)
    control_latency_ms_range: Tuple[float, float] = (0.0, 15.0)

    # Random external pushes
    push_enabled: bool = True
    push_interval_s: float = 2.5
    push_max_vel_m_s: float = 0.65
    push_duration_s: float = 0.15


@dataclass(frozen=True)
class SkillPreset:
    """Locomotion skill preset targeting `DirectPdTarget` `.rkskill` v1 export."""

    name: str
    skill_id: int
    description: str
    mode: int = MODE_DIRECT_PD_TARGET
    history_len: int = DEFAULT_HISTORY_LEN
    decimation_ticks: int = ACTION_REPEAT
    hidden_dim: int = DEFAULT_HIDDEN_DIM
    max_action_rad: float = 0.85
    init_root_z_m: float = 0.21
    init_pitch_rad: float = 0.0
    # Human-like gait shaping parameters (used only for walk_rough / jog / run).
    air_time_range_s: Tuple[float, float] = (0.30, 0.50)
    swing_clearance_target_m: float = 0.030
    flight_time_target_s: float = 0.08
    knee_straight_limit_rad: float = 0.20
    # Optional per-skill terrain/disturbance overrides.
    push_scale: float = 1.0
    friction_range_override: Optional[Tuple[float, float]] = None
    # Command conditioning ranges: [vx (m/s), vy (m/s), vyaw (rad/s), target_height (m)]
    cmd_vx_range: Tuple[float, float] = (-0.25, 0.55)
    cmd_vy_range: Tuple[float, float] = (-0.20, 0.20)
    cmd_vyaw_range: Tuple[float, float] = (-0.60, 0.60)
    cmd_target_height_range: Tuple[float, float] = (0.34, 0.42)
    # Gentle penalties scaled to match Stage A PPO stability lessons.
    reward_weights: Tuple[Tuple[str, float], ...] = (
        ("lin_vel_track", 2.5),
        ("ang_vel_track", 1.2),
        ("height_track", 1.5),
        ("orientation", 1.5),
        ("action_rate", -0.01),
        ("action_mag", -0.002),
        ("torque", -0.005),
    )


SKILL_PRESETS: Dict[str, SkillPreset] = {
    "walk_rough": SkillPreset(
        name="walk_rough",
        skill_id=10,
        description="Human-like rough-terrain bipedal walking (straight stance knees, long steps)",
        max_action_rad=0.85,
        init_root_z_m=0.215,
        init_pitch_rad=0.0,
        air_time_range_s=(0.30, 0.50),
        swing_clearance_target_m=0.030,
        knee_straight_limit_rad=0.20,
        cmd_vx_range=(-0.25, 0.55),
        cmd_vy_range=(-0.20, 0.20),
        cmd_vyaw_range=(-0.60, 0.60),
        cmd_target_height_range=(0.20, 0.235),
        reward_weights=(
            ("lin_vel_track", 2.5),
            ("ang_vel_track", 1.2),
            ("height_track", 1.5),
            ("orientation", 1.8),
            ("stance_knee_straight", 1.2),
            ("feet_air_time", 1.8),
            ("foot_clearance", 0.8),
            ("arm_swing", 0.5),
            ("action_rate", -0.01),
            ("action_mag", -0.002),
            ("torque", -0.005),
        ),
    ),
    "jog": SkillPreset(
        name="jog",
        skill_id=13,
        description="Human-like upright jogging with straight stance knees and brief flight phase",
        max_action_rad=0.95,
        init_root_z_m=0.22,
        init_pitch_rad=0.05,
        air_time_range_s=(0.25, 0.42),
        swing_clearance_target_m=0.045,
        flight_time_target_s=0.07,
        knee_straight_limit_rad=0.20,
        cmd_vx_range=(0.35, 0.90),
        cmd_vy_range=(-0.15, 0.15),
        cmd_vyaw_range=(-0.55, 0.55),
        cmd_target_height_range=(0.20, 0.24),
        reward_weights=(
            ("lin_vel_track", 2.8),
            ("ang_vel_track", 1.2),
            ("height_track", 1.4),
            ("orientation", 1.8),
            ("stance_knee_straight", 1.1),
            ("feet_air_time", 2.2),
            ("foot_clearance", 1.0),
            ("arm_swing", 0.7),
            ("flight_phase", 0.8),
            ("action_rate", -0.01),
            ("action_mag", -0.002),
            ("torque", -0.005),
        ),
    ),
    "run": SkillPreset(
        name="run",
        skill_id=14,
        description="Human-like fast running with long strides, extended knees, and flight phase",
        max_action_rad=1.05,
        init_root_z_m=0.22,
        init_pitch_rad=0.08,
        air_time_range_s=(0.25, 0.42),
        swing_clearance_target_m=0.055,
        flight_time_target_s=0.09,
        knee_straight_limit_rad=0.20,
        cmd_vx_range=(0.70, 1.35),
        cmd_vy_range=(-0.15, 0.15),
        cmd_vyaw_range=(-0.50, 0.50),
        cmd_target_height_range=(0.20, 0.245),
        reward_weights=(
            ("lin_vel_track", 3.0),
            ("ang_vel_track", 1.2),
            ("height_track", 1.4),
            ("orientation", 1.6),
            ("stance_knee_straight", 1.0),
            ("feet_air_time", 2.5),
            ("foot_clearance", 1.2),
            ("arm_swing", 0.8),
            ("flight_phase", 1.2),
            ("action_rate", -0.01),
            ("action_mag", -0.002),
            ("torque", -0.005),
        ),
    ),
    "crouch": SkillPreset(
        name="crouch",
        skill_id=11,
        description="Low-CoM crouched locomotion for tight clearance and high stability",
        max_action_rad=0.90,
        init_root_z_m=0.16,
        init_pitch_rad=0.08,
        cmd_vx_range=(-0.15, 0.35),
        cmd_vy_range=(-0.15, 0.15),
        cmd_vyaw_range=(-0.45, 0.45),
        cmd_target_height_range=(0.14, 0.19),
        reward_weights=(
            ("lin_vel_track", 2.2),
            ("ang_vel_track", 1.0),
            ("height_track", 2.2),
            ("orientation", 1.8),
            ("action_rate", -0.01),
            ("action_mag", -0.002),
            ("torque", -0.005),
        ),
    ),
    "crawl": SkillPreset(
        name="crawl",
        skill_id=12,
        description="Low-CoM 4-point prone crawl gait (hands + knees near floor)",
        max_action_rad=1.05,
        init_root_z_m=0.10,
        init_pitch_rad=1.35,  # ~77 deg forward prone tilt (chest toward floor)
        cmd_vx_range=(-0.05, 0.22),
        cmd_vy_range=(-0.08, 0.08),
        cmd_vyaw_range=(-0.35, 0.35),
        cmd_target_height_range=(0.10, 0.16),
        reward_weights=(
            ("lin_vel_track", 2.8),
            ("ang_vel_track", 1.0),
            ("height_track", 2.5),
            ("orientation", 2.0),
            ("action_rate", -0.01),
            ("action_mag", -0.002),
            ("torque", -0.005),
        ),
    ),
    "lying_to_crawl": SkillPreset(
        name="lying_to_crawl",
        skill_id=21,
        description="Transition from lying (supine/prone/side) into stable 4-point crawl posture",
        max_action_rad=1.10,
        init_root_z_m=0.065,
        init_pitch_rad=1.35,  # Target prone crawl orientation; reset() randomizes lying start
        cmd_vx_range=(0.0, 0.0),
        cmd_vy_range=(0.0, 0.0),
        cmd_vyaw_range=(0.0, 0.0),
        cmd_target_height_range=(0.11, 0.15),
        reward_weights=(
            ("lin_vel_track", 0.5),
            ("ang_vel_track", 0.5),
            ("height_track", 3.5),
            ("orientation", 3.0),
            ("action_rate", -0.01),
            ("action_mag", -0.002),
            ("torque", -0.005),
        ),
    ),
    "fight": SkillPreset(
        name="fight",
        skill_id=15,
        description="Bent-knee athletic guard stance with high shove recovery and zero drift",
        max_action_rad=0.95,
        init_root_z_m=0.175,
        init_pitch_rad=0.06,
        push_scale=2.0,
        cmd_vx_range=(0.0, 0.0),
        cmd_vy_range=(0.0, 0.0),
        cmd_vyaw_range=(0.0, 0.0),
        cmd_target_height_range=(0.155, 0.19),
        reward_weights=(
            ("lin_vel_track", 3.0),
            ("ang_vel_track", 1.5),
            ("height_track", 2.2),
            ("orientation", 2.8),
            ("action_rate", -0.01),
            ("action_mag", -0.002),
            ("torque", -0.005),
        ),
    ),
    "military_crawl": SkillPreset(
        name="military_crawl",
        skill_id=16,
        description="Belly-down low-profile army crawl with alternating limb motion",
        max_action_rad=1.05,
        init_root_z_m=0.065,
        init_pitch_rad=1.50,
        cmd_vx_range=(-0.03, 0.18),
        cmd_vy_range=(-0.06, 0.06),
        cmd_vyaw_range=(-0.30, 0.30),
        cmd_target_height_range=(0.05, 0.095),
        reward_weights=(
            ("lin_vel_track", 2.8),
            ("ang_vel_track", 1.0),
            ("height_track", 2.6),
            ("orientation", 2.4),
            ("alternating_crawl", 1.2),
            ("action_rate", -0.01),
            ("action_mag", -0.002),
            ("torque", -0.005),
        ),
    ),
    "walk_slippery": SkillPreset(
        name="walk_slippery",
        skill_id=17,
        description="Low-friction upright walking with careful flat-foot balance",
        max_action_rad=0.75,
        init_root_z_m=0.205,
        init_pitch_rad=0.0,
        air_time_range_s=(0.25, 0.45),
        swing_clearance_target_m=0.025,
        friction_range_override=(0.15, 0.45),
        cmd_vx_range=(-0.20, 0.40),
        cmd_vy_range=(-0.15, 0.15),
        cmd_vyaw_range=(-0.45, 0.45),
        cmd_target_height_range=(0.19, 0.23),
        reward_weights=(
            ("lin_vel_track", 2.2),
            ("ang_vel_track", 1.2),
            ("height_track", 1.8),
            ("orientation", 2.4),
            ("feet_air_time", 1.0),
            ("foot_clearance", 0.5),
            ("action_rate", -0.015),
            ("action_mag", -0.003),
            ("torque", -0.006),
        ),
    ),
    "sit": SkillPreset(
        name="sit",
        skill_id=18,
        description="Low-CoM resting seated pose hold with energy-saving penalties",
        max_action_rad=0.65,
        init_root_z_m=0.12,
        init_pitch_rad=-0.10,
        cmd_vx_range=(0.0, 0.0),
        cmd_vy_range=(0.0, 0.0),
        cmd_vyaw_range=(0.0, 0.0),
        cmd_target_height_range=(0.10, 0.14),
        reward_weights=(
            ("lin_vel_track", 1.5),
            ("ang_vel_track", 1.0),
            ("height_track", 2.6),
            ("orientation", 2.0),
            ("action_rate", -0.015),
            ("action_mag", -0.004),
            ("torque", -0.008),
        ),
    ),
    "squat_hold": SkillPreset(
        name="squat_hold",
        skill_id=19,
        description="Athletic deep-squat pose hold with strong balance and height tracking",
        max_action_rad=0.75,
        init_root_z_m=0.155,
        init_pitch_rad=0.06,
        cmd_vx_range=(0.0, 0.0),
        cmd_vy_range=(0.0, 0.0),
        cmd_vyaw_range=(0.0, 0.0),
        cmd_target_height_range=(0.135, 0.175),
        reward_weights=(
            ("lin_vel_track", 1.8),
            ("ang_vel_track", 1.2),
            ("height_track", 2.6),
            ("orientation", 2.4),
            ("action_rate", -0.012),
            ("action_mag", -0.003),
            ("torque", -0.006),
        ),
    ),
    "stairs_blind": SkillPreset(
        name="stairs_blind",
        skill_id=20,
        description="Blind small-step stair climbing with strong foot clearance and airtime",
        max_action_rad=0.95,
        init_root_z_m=0.215,
        init_pitch_rad=0.03,
        air_time_range_s=(0.30, 0.52),
        swing_clearance_target_m=0.055,
        knee_straight_limit_rad=0.20,
        cmd_vx_range=(0.05, 0.40),
        cmd_vy_range=(-0.10, 0.10),
        cmd_vyaw_range=(-0.40, 0.40),
        cmd_target_height_range=(0.20, 0.24),
        reward_weights=(
            ("lin_vel_track", 2.4),
            ("ang_vel_track", 1.2),
            ("height_track", 1.6),
            ("orientation", 1.8),
            ("stance_knee_straight", 0.8),
            ("feet_air_time", 2.4),
            ("foot_clearance", 2.0),
            ("arm_swing", 0.5),
            ("action_rate", -0.01),
            ("action_mag", -0.002),
            ("torque", -0.005),
        ),
    ),
}

# Nominal actuator targets per skill (joint roles -> radians).
SKILL_NOMINAL_POSES: Dict[str, Tuple[Tuple[str, str, float], ...]] = {
    "walk_rough": (
        ("l_hip_pitch", "r_hip_pitch", -0.06),
        ("l_knee_pitch", "r_knee_pitch", 0.08),
        ("l_ankle_pitch", "r_ankle_pitch", -0.06),
        ("l_shoulder_roll", "r_shoulder_roll", 0.06),
        ("l_elbow_pitch", "r_elbow_pitch", -0.05),
    ),
    "jog": (
        ("l_hip_pitch", "r_hip_pitch", -0.08),
        ("l_knee_pitch", "r_knee_pitch", 0.10),
        ("l_ankle_pitch", "r_ankle_pitch", -0.08),
        ("l_shoulder_roll", "r_shoulder_roll", 0.08),
        ("l_elbow_pitch", "r_elbow_pitch", -0.25),
    ),
    "run": (
        ("l_hip_pitch", "r_hip_pitch", -0.10),
        ("l_knee_pitch", "r_knee_pitch", 0.10),
        ("l_ankle_pitch", "r_ankle_pitch", -0.10),
        ("l_shoulder_roll", "r_shoulder_roll", 0.08),
        ("l_elbow_pitch", "r_elbow_pitch", -0.35),
    ),
    "crouch": (
        ("l_hip_pitch", "r_hip_pitch", -0.75),
        ("l_knee_pitch", "r_knee_pitch", 0.725),
        ("l_ankle_pitch", "r_ankle_pitch", -0.55),
        ("l_hip_roll", "r_hip_roll", 0.06),
        ("l_ankle_roll", "r_ankle_roll", -0.06),
        ("l_shoulder_pitch", "r_shoulder_pitch", -0.35),
        ("l_shoulder_roll", "r_shoulder_roll", 0.14),
        ("l_elbow_pitch", "r_elbow_pitch", -0.15),
    ),
    # Low-CoM 4-point crawling posture: knees bent under torso, hands reaching down.
    "crawl": (
        ("l_hip_pitch", "r_hip_pitch", -1.10),
        ("l_knee_pitch", "r_knee_pitch", 0.90),
        ("l_ankle_pitch", "r_ankle_pitch", -0.35),
        ("l_hip_roll", "r_hip_roll", 0.08),
        ("l_ankle_roll", "r_ankle_roll", -0.08),
        ("l_shoulder_pitch", "r_shoulder_pitch", -1.15),
        ("l_shoulder_roll", "r_shoulder_roll", 0.20),
        ("l_elbow_pitch", "r_elbow_pitch", -0.20),
    ),
    "lying_to_crawl": (
        ("l_hip_pitch", "r_hip_pitch", -1.10),
        ("l_knee_pitch", "r_knee_pitch", 0.90),
        ("l_ankle_pitch", "r_ankle_pitch", -0.35),
        ("l_hip_roll", "r_hip_roll", 0.08),
        ("l_ankle_roll", "r_ankle_roll", -0.08),
        ("l_shoulder_pitch", "r_shoulder_pitch", -1.15),
        ("l_shoulder_roll", "r_shoulder_roll", 0.20),
        ("l_elbow_pitch", "r_elbow_pitch", -0.20),
    ),
    # Bent-knee wide athletic guard stance.
    "fight": (
        ("l_hip_pitch", "r_hip_pitch", -0.55),
        ("l_knee_pitch", "r_knee_pitch", 0.55),
        ("l_ankle_pitch", "r_ankle_pitch", -0.35),
        ("l_hip_roll", "r_hip_roll", 0.14),
        ("l_ankle_roll", "r_ankle_roll", -0.14),
        ("l_shoulder_pitch", "r_shoulder_pitch", -0.75),
        ("l_shoulder_roll", "r_shoulder_roll", 0.20),
        ("l_elbow_pitch", "r_elbow_pitch", -0.65),
    ),
    # Belly-down low-profile army crawl.
    "military_crawl": (
        ("l_hip_pitch", "r_hip_pitch", -0.45),
        ("l_knee_pitch", "r_knee_pitch", 0.45),
        ("l_ankle_pitch", "r_ankle_pitch", -0.20),
        ("l_hip_roll", "r_hip_roll", 0.18),
        ("l_shoulder_pitch", "r_shoulder_pitch", -1.35),
        ("l_shoulder_roll", "r_shoulder_roll", 0.28),
        ("l_elbow_pitch", "r_elbow_pitch", -0.55),
    ),
    "walk_slippery": (
        ("l_hip_pitch", "r_hip_pitch", -0.18),
        ("l_knee_pitch", "r_knee_pitch", 0.18),
        ("l_ankle_pitch", "r_ankle_pitch", -0.14),
        ("l_hip_roll", "r_hip_roll", 0.08),
        ("l_ankle_roll", "r_ankle_roll", -0.08),
        ("l_shoulder_roll", "r_shoulder_roll", 0.10),
        ("l_elbow_pitch", "r_elbow_pitch", -0.08),
    ),
    "sit": (
        ("l_hip_pitch", "r_hip_pitch", -1.35),
        ("l_knee_pitch", "r_knee_pitch", 0.95),
        ("l_ankle_pitch", "r_ankle_pitch", -0.30),
        ("l_hip_roll", "r_hip_roll", 0.10),
        ("l_shoulder_pitch", "r_shoulder_pitch", -0.25),
        ("l_shoulder_roll", "r_shoulder_roll", 0.14),
        ("l_elbow_pitch", "r_elbow_pitch", -0.25),
    ),
    "squat_hold": (
        ("l_hip_pitch", "r_hip_pitch", -0.95),
        ("l_knee_pitch", "r_knee_pitch", 0.90),
        ("l_ankle_pitch", "r_ankle_pitch", -0.60),
        ("l_hip_roll", "r_hip_roll", 0.10),
        ("l_ankle_roll", "r_ankle_roll", -0.10),
        ("l_shoulder_pitch", "r_shoulder_pitch", -0.45),
        ("l_shoulder_roll", "r_shoulder_roll", 0.15),
        ("l_elbow_pitch", "r_elbow_pitch", -0.20),
    ),
    "stairs_blind": (
        ("l_hip_pitch", "r_hip_pitch", -0.10),
        ("l_knee_pitch", "r_knee_pitch", 0.12),
        ("l_ankle_pitch", "r_ankle_pitch", -0.08),
        ("l_shoulder_roll", "r_shoulder_roll", 0.08),
        ("l_elbow_pitch", "r_elbow_pitch", -0.10),
    ),
}

SKILL_NOMINAL_SINGLE_JOINTS: Dict[str, Tuple[Tuple[str, float], ...]] = {
    "walk_rough": (),
    "jog": (("waist_pitch", 0.04),),
    "run": (("waist_pitch", 0.08),),
    "crouch": (("waist_pitch", 0.25),),
    "crawl": (("waist_pitch", -0.15),),
    "lying_to_crawl": (("waist_pitch", -0.15),),
    "fight": (("waist_pitch", 0.12),),
    "military_crawl": (("waist_pitch", -0.08),),
    "walk_slippery": (("waist_pitch", 0.04),),
    "sit": (("waist_pitch", -0.08),),
    "squat_hold": (("waist_pitch", 0.22),),
    "stairs_blind": (("waist_pitch", 0.04),),
}

# Target projected gravity [gx, gy, gz] in IMU body frame when in desired posture.
# Upright standing: [0, 0, -1]. Level/prone crawl (slightly head-up): [0.96, 0, -0.26].
SKILL_TARGET_GRAVITY: Dict[str, Tuple[float, float, float]] = {
    "walk_rough": (0.0, 0.0, -1.0),
    "jog": (0.05, 0.0, -0.998),
    "run": (0.08, 0.0, -0.996),
    "crouch": (0.08, 0.0, -0.996),
    "crawl": (0.96, 0.0, -0.26),
    "lying_to_crawl": (0.96, 0.0, -0.26),
    "fight": (0.06, 0.0, -0.998),
    "military_crawl": (0.99, 0.0, -0.10),
    "walk_slippery": (0.0, 0.0, -1.0),
    "sit": (-0.10, 0.0, -0.995),
    "squat_hold": (0.06, 0.0, -0.998),
    "stairs_blind": (0.03, 0.0, -0.999),
}


def stacked_obs_dim(history_len: int = DEFAULT_HISTORY_LEN) -> int:
    return SINGLE_FRAME_OBS_DIM * history_len


def build_command_vector(vx: float, vy: float, vyaw: float, target_height: float) -> List[float]:
    """Pack the 4D locomotion command vector `[vx, vy, vyaw, target_height]`."""
    return [float(vx), float(vy), float(vyaw), float(target_height)]


def skill_reward_weight_map(skill: SkillPreset) -> Dict[str, float]:
    """Return reward weights as a dict (positive weights for rewards, negative for penalties)."""
    return {k: float(v) for k, v in skill.reward_weights}


def effective_terrain_for_skill(skill: SkillPreset, terrain: TerrainRandConfig) -> TerrainRandConfig:
    """Apply per-skill friction or push-magnitude overrides to the terrain config."""
    friction = skill.friction_range_override if skill.friction_range_override is not None else terrain.friction_range
    push_max_vel = float(terrain.push_max_vel_m_s) * float(skill.push_scale)
    return TerrainRandConfig(
        hfield_enabled=terrain.hfield_enabled,
        hfield_bump_min_m=terrain.hfield_bump_min_m,
        hfield_bump_max_m=terrain.hfield_bump_max_m,
        hfield_grid_size=terrain.hfield_grid_size,
        hfield_patch_size_m=terrain.hfield_patch_size_m,
        slope_deg_range=terrain.slope_deg_range,
        friction_range=friction,
        mass_scale_range=terrain.mass_scale_range,
        com_offset_range_m=terrain.com_offset_range_m,
        torque_scale_range=terrain.torque_scale_range,
        control_latency_ms_range=terrain.control_latency_ms_range,
        push_enabled=terrain.push_enabled,
        push_interval_s=terrain.push_interval_s,
        push_max_vel_m_s=push_max_vel,
        push_duration_s=terrain.push_duration_s,
    )


def default_checkpoint_path(hw_preset: HardwarePreset, skill: SkillPreset) -> Path:
    return CHECKPOINT_ROOT / f"rocky_loco_{skill.name}_{hw_preset.name}.pkl"


def init_obs_history(frame: Sequence[float], history_len: int = DEFAULT_HISTORY_LEN) -> List[List[float]]:
    """Pure-Python helper: tile a single observation frame across `history_len` rows."""
    row = [float(x) for x in frame]
    return [list(row) for _ in range(history_len)]


def update_obs_history(hist: Sequence[Sequence[float]], new_frame: Sequence[float]) -> List[List[float]]:
    """Pure-Python helper: drop oldest frame and append `new_frame` at the end."""
    out = [list(map(float, row)) for row in hist[1:]]
    out.append([float(x) for x in new_frame])
    return out


def flatten_obs_history(hist: Sequence[Sequence[float]]) -> List[float]:
    """Pure-Python helper: flatten `(history_len, obs_dim)` row-major."""
    flat: List[float] = []
    for row in hist:
        flat.extend(float(x) for x in row)
    return flat


def compute_air_time_reward_py(
    feet_air_time: Sequence[float],
    first_contact: Sequence[float],
    air_time_range_s: Tuple[float, float],
    moving_mask: float = 1.0,
) -> float:
    """Reward sustained swing durations inside `[t_min, t_max]` on touchdown."""
    t_min, t_max = float(air_time_range_s[0]), float(air_time_range_s[1])
    total = 0.0
    for air_t, fc in zip(feet_air_time, first_contact):
        at = float(air_t)
        if at < t_min:
            score = max(0.0, min(1.0, (at - 0.08) / max(t_min - 0.08, 1e-3)))
        elif at <= t_max:
            score = 1.0
        else:
            score = math.exp(-(((at - t_max) / 0.15) ** 2))
        total += score * float(fc)
    return float(moving_mask) * total


def compute_stance_knee_straight_py(
    knee_angles: Sequence[float],
    feet_contact: Sequence[float],
    knee_limit_rad: float = 0.20,
) -> float:
    """Reward straight knees (`0..knee_limit_rad`) on stance legs."""
    denom = max(sum(float(c) for c in feet_contact), 1e-6)
    has_stance = 1.0 if any(float(c) > 0.5 for c in feet_contact) else 0.0
    acc = 0.0
    for ka, c in zip(knee_angles, feet_contact):
        excess = max(0.0, abs(float(ka)) - float(knee_limit_rad))
        acc += float(c) * math.exp(-((excess / 0.25) ** 2))
    return has_stance * (acc / denom)


def compute_arm_swing_reward_py(
    hip_pitch: Sequence[float],
    shoulder_pitch: Sequence[float],
    gyro_x: float = 0.0,
) -> float:
    """Reward counter-phase arm swing (`shoulder_pitch ≈ -hip_pitch`) and low roll wobble."""
    l_err = (float(shoulder_pitch[0]) + float(hip_pitch[0])) ** 2
    r_err = (float(shoulder_pitch[1]) + float(hip_pitch[1])) ** 2
    r_arm = 0.5 * (math.exp(-l_err / 0.25) + math.exp(-r_err / 0.25))
    roll_quiet = math.exp(-((float(gyro_x) ** 2) / 0.50))
    return 0.7 * r_arm + 0.3 * roll_quiet


def compute_locomotion_reward_py(
    *,
    skill: SkillPreset,
    grav: Sequence[float],
    com_z: float,
    vx_body: float,
    vy_body: float,
    vyaw: float,
    cmd: Sequence[float],
    action: Sequence[float],
    prev_action: Sequence[float],
    actuator_force: Sequence[float],
    torque_cap_nm: float = DEFAULT_TORQUE_NM,
    feet_contact: Sequence[float] = (1.0, 1.0),
    prev_feet_contact: Sequence[float] = (1.0, 1.0),
    feet_air_time: Sequence[float] = (0.0, 0.0),
    feet_clearance_m: Sequence[float] = (0.0, 0.0),
    knee_angles: Sequence[float] = (0.08, 0.08),
    hip_pitch: Sequence[float] = (0.0, 0.0),
    shoulder_pitch: Sequence[float] = (0.0, 0.0),
    gyro_x: float = 0.0,
    flight_time_s: float = 0.0,
) -> Dict[str, float]:
    """Pure-Python mirror of the MJX reward calculation for unit tests and inspection."""
    w = skill_reward_weight_map(skill)
    cmd_vx, cmd_vy, cmd_vyaw, cmd_h = float(cmd[0]), float(cmd[1]), float(cmd[2]), float(cmd[3])
    gx, gy, gz = float(grav[0]), float(grav[1]), float(grav[2])

    lin_sigma2 = 0.04 if skill.name == "crawl" else (0.12 if skill.name in FLIGHT_GAIT_SKILLS else 0.09)
    h_sigma2 = 0.0025 if skill.name in ("crawl", "crouch") else 0.0036

    r_lin_vel = math.exp(-((vx_body - cmd_vx) ** 2 + (vy_body - cmd_vy) ** 2) / lin_sigma2)
    r_ang_vel = math.exp(-((vyaw - cmd_vyaw) ** 2) / 0.25)
    r_height = math.exp(-((com_z - cmd_h) ** 2) / h_sigma2)

    r_stance_knee = 0.0
    r_air_time = 0.0
    r_clearance = 0.0
    r_arm_swing = 0.0
    r_flight = 0.0
    r_alt_crawl = 0.0

    if skill.name in PRONE_CRAWL_SKILLS:
        tgx, tgy, tgz = SKILL_TARGET_GRAVITY[skill.name]
        roll_pen = 2.5 if skill.name == "military_crawl" else 2.0
        # Favor level-forward prone/belly torso and strongly penalize sideways rolling.
        r_orient = math.exp(-((gx - tgx) ** 2 + roll_pen * (gy - tgy) ** 2 + (gz - tgz) ** 2) / 0.25)
        if skill.name == "military_crawl":
            moving = 1.0 if math.hypot(cmd_vx, cmd_vy) > 0.02 else 0.0
            r_alt_crawl = moving * 0.5 * (
                math.tanh(abs(float(shoulder_pitch[0]) - float(shoulder_pitch[1])))
                + math.tanh(abs(float(hip_pitch[0]) - float(hip_pitch[1])))
            )
            success = float((0.04 <= com_z <= 0.11) and (gx > 0.6) and (abs(vx_body - cmd_vx) < 0.09))
        else:
            success = float((0.07 <= com_z <= 0.18) and (gx > 0.5) and (abs(vx_body - cmd_vx) < 0.10))
    else:
        upright = -gz
        r_orient = max(0.0, min(1.0, 0.5 * (upright + 1.0))) ** 2
        if skill.name in HUMAN_LIKE_GAIT_SKILLS:
            moving = 1.0 if math.hypot(cmd_vx, cmd_vy) > 0.05 else 0.0
            first_contact = [
                1.0 if (float(c) > 0.5 and float(pc) < 0.5) else 0.0
                for c, pc in zip(feet_contact, prev_feet_contact)
            ]
            r_stance_knee = compute_stance_knee_straight_py(
                knee_angles, feet_contact, skill.knee_straight_limit_rad
            )
            r_air_time = compute_air_time_reward_py(
                feet_air_time, first_contact, skill.air_time_range_s, moving_mask=moving
            )
            tgt_clr = skill.swing_clearance_target_m
            r_clearance = moving * sum(
                (1.0 - float(c)) * math.exp(-(((float(fz) - tgt_clr) / 0.025) ** 2))
                for c, fz in zip(feet_contact, feet_clearance_m)
            )
            r_arm_swing = compute_arm_swing_reward_py(hip_pitch, shoulder_pitch, gyro_x=gyro_x)
            if skill.name in FLIGHT_GAIT_SKILLS:
                both_air = 1.0 if all(float(c) < 0.5 for c in feet_contact) else 0.0
                r_flight = both_air * math.exp(
                    -(((float(flight_time_s) - skill.flight_time_target_s) / 0.06) ** 2)
                )
        vx_tol = 0.22 if skill.name == "run" else (0.18 if skill.name == "jog" else 0.12)
        success = float((com_z >= 0.7 * cmd_h) and (upright > 0.80) and (abs(vx_body - cmd_vx) < vx_tol))

    # Penalty weights are stored negative in `skill.reward_weights`.
    p_action_rate = abs(w.get("action_rate", -0.01)) * sum(
        (float(a) - float(pa)) ** 2 for a, pa in zip(action, prev_action)
    )
    p_action_mag = abs(w.get("action_mag", -0.002)) * sum(float(a) ** 2 for a in action)
    denom = max(float(torque_cap_nm), 0.1)
    p_torque = abs(w.get("torque", -0.005)) * sum((float(f) / denom) ** 2 for f in actuator_force)

    reward = (
        w.get("lin_vel_track", 2.0) * r_lin_vel
        + w.get("ang_vel_track", 1.0) * r_ang_vel
        + w.get("height_track", 1.5) * r_height
        + w.get("orientation", 1.5) * r_orient
        + w.get("stance_knee_straight", 0.0) * r_stance_knee
        + w.get("feet_air_time", 0.0) * r_air_time
        + w.get("foot_clearance", 0.0) * r_clearance
        + w.get("arm_swing", 0.0) * r_arm_swing
        + w.get("flight_phase", 0.0) * r_flight
        + w.get("alternating_crawl", 0.0) * r_alt_crawl
        - p_action_rate
        - p_action_mag
        - p_torque
    )
    return {
        "reward": reward,
        "r_lin_vel": r_lin_vel,
        "r_ang_vel": r_ang_vel,
        "r_height": r_height,
        "r_orient": r_orient,
        "r_stance_knee": r_stance_knee,
        "r_air_time": r_air_time,
        "r_clearance": r_clearance,
        "r_arm_swing": r_arm_swing,
        "r_flight": r_flight,
        "r_alt_crawl": r_alt_crawl,
        "p_action_rate": p_action_rate,
        "p_action_mag": p_action_mag,
        "p_torque": p_torque,
        "success": success,
    }


def print_config_summary(
    *,
    hw_preset: HardwarePreset,
    skill: SkillPreset,
    terrain: TerrainRandConfig,
    args: argparse.Namespace,
    xla_env: Dict[str, str],
) -> None:
    summary = {
        "skill": skill.name,
        "skill_id": skill.skill_id,
        "mode": "DirectPdTarget",
        "sim_dt_s": SIM_DT,
        "ctrl_dt_s": CTRL_DT,
        "decimation_ticks": skill.decimation_ticks,
        "single_frame_obs_dim": SINGLE_FRAME_OBS_DIM,
        "history_len": skill.history_len,
        "stacked_obs_dim": stacked_obs_dim(skill.history_len),
        "hidden_dim": skill.hidden_dim,
        "act_dim": ACT_DIM,
        "command_fields": ["vx", "vy", "vyaw", "target_height"],
        "init_root_z_m": skill.init_root_z_m,
        "init_pitch_rad": skill.init_pitch_rad,
        "human_like_gait": skill.name in HUMAN_LIKE_GAIT_SKILLS,
        "cmd_vx_range": list(skill.cmd_vx_range),
        "cmd_target_height_range": list(skill.cmd_target_height_range),
        "air_time_range_s": list(skill.air_time_range_s) if skill.name in HUMAN_LIKE_GAIT_SKILLS else None,
        "swing_clearance_target_m": skill.swing_clearance_target_m if skill.name in HUMAN_LIKE_GAIT_SKILLS else None,
        "flight_time_target_s": skill.flight_time_target_s if skill.name in FLIGHT_GAIT_SKILLS else None,
        "max_action_rad": skill.max_action_rad,
        "torque_nm": args.torque_nm,
        "hw_preset": hw_preset.name,
        "num_envs": args.num_envs,
        "batch_size": args.batch_size,
        "num_minibatches": args.num_minibatches,
        "unroll_length": args.unroll_length,
        "timesteps": args.timesteps,
        "episode_len": args.episode_len,
        "domain_rand": not args.no_dr,
        "terrain_rand": asdict(terrain),
        "out_checkpoint": str(args.out),
        "export_rkskill": str(args.export_rkskill) if args.export_rkskill is not None else None,
        "xla_env": xla_env,
    }
    print(json.dumps(summary, indent=2))


def format_progress_line(
    num_steps: int,
    reward: float,
    success: float,
    steps_per_s: float,
    com_z: float,
    upright: float,
    vx: float,
) -> str:
    """Format progress line compatible with `PROGRESS_RE` in `training_bridge.py`."""
    return (
        f"step={num_steps:9d} | reward={reward:8.2f} | success={success:.3f} | "
        f"{steps_per_s:8.0f} steps/s | com_z={com_z:.3f} | up={upright:.3f} | vx={vx:+.3f}"
    )


def build_locomotion_env(
    xml_path: Path,
    meta: Dict[str, Any],
    skill: SkillPreset,
    terrain: TerrainRandConfig,
    torque_cap_nm: float = DEFAULT_TORQUE_NM,
    domain_rand: bool = True,
):
    """Build the vectorized MJX `PipelineEnv` for Rocky Mk1 locomotion."""
    import jax  # type: ignore
    import jax.numpy as jp  # type: ignore
    import mujoco  # type: ignore
    from brax.envs.base import PipelineEnv, State  # type: ignore
    from brax.io import mjcf  # type: ignore
    from mujoco import mjx  # type: ignore

    mj_model = mujoco.MjModel.from_xml_path(str(xml_path))
    mj_model.opt.timestep = SIM_DT
    # Proven MJX fast solver & collision bitmask (~11.5x fewer pairs on T4).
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
        # Apply nominal midpoint friction when a skill overrides friction (e.g. walk_slippery).
        if skill.friction_range_override is not None:
            f_lo, f_hi = skill.friction_range_override
            mj_model.geom_friction[floor_id, 0] = 0.5 * (f_lo + f_hi)
    mj_model.actuator_forcerange[:, 0] = -torque_cap_nm
    mj_model.actuator_forcerange[:, 1] = torque_cap_nm
    mjx_model = mjx.put_model(mj_model)

    active_idx = jp.array(meta["active_residual_indices"], dtype=jp.int32)
    ctrl_lo = jp.array([a["ctrl_range"][0] for a in meta["actuators"]], dtype=jp.float32)
    ctrl_hi = jp.array([a["ctrl_range"][1] for a in meta["actuators"]], dtype=jp.float32)
    role_to_idx = {a["role"]: a["index"] for a in meta["actuators"]}
    num_act = len(meta["actuators"])

    imu_quat_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_quat")
    imu_gyro_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")
    com_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_SENSOR, "robot_com")
    imu_quat_adr = int(mj_model.sensor_adr[imu_quat_id])
    imu_gyro_adr = int(mj_model.sensor_adr[imu_gyro_id])
    com_adr = int(mj_model.sensor_adr[com_id])

    # Standing nominal (used as joint-position observation reference for parity).
    q_stand = jp.zeros(num_act, dtype=jp.float32)
    for r_l, r_r, val in SKILL_NOMINAL_POSES["walk_rough"]:
        q_stand = q_stand.at[role_to_idx[r_l]].set(val)
        q_stand = q_stand.at[role_to_idx[r_r]].set(-val if "roll" in r_l else val)

    # Skill-specific nominal posture (action offset center for DirectPdTarget).
    q_base = jp.zeros(num_act, dtype=jp.float32)
    for r_l, r_r, val in SKILL_NOMINAL_POSES[skill.name]:
        q_base = q_base.at[role_to_idx[r_l]].set(val)
        q_base = q_base.at[role_to_idx[r_r]].set(-val if "roll" in r_l else val)
    for role, val in SKILL_NOMINAL_SINGLE_JOINTS[skill.name]:
        q_base = q_base.at[role_to_idx[role]].set(val)

    # Map actuator indices into the floating-base qpos slice (after 7-DOF freejoint).
    act_qpos_idx = []
    for a in meta["actuators"]:
        jid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_JOINT, a["urdf_joint"])
        act_qpos_idx.append(int(mj_model.jnt_qposadr[jid]))
    act_qpos_idx_arr = jp.array(act_qpos_idx, dtype=jp.int32)

    w = skill_reward_weight_map(skill)
    w_lin = float(w.get("lin_vel_track", 2.0))
    w_ang = float(w.get("ang_vel_track", 1.0))
    w_h = float(w.get("height_track", 1.5))
    w_ori = float(w.get("orientation", 1.5))
    w_knee = float(w.get("stance_knee_straight", 0.0))
    w_air = float(w.get("feet_air_time", 0.0))
    w_clr = float(w.get("foot_clearance", 0.0))
    w_arm = float(w.get("arm_swing", 0.0))
    w_flt = float(w.get("flight_phase", 0.0))
    w_alt = float(w.get("alternating_crawl", 0.0))
    w_rate = abs(float(w.get("action_rate", -0.01)))
    w_mag = abs(float(w.get("action_mag", -0.002)))
    w_tau = abs(float(w.get("torque", -0.005)))

    is_crawl = skill.name in PRONE_CRAWL_SKILLS
    is_military_crawl = skill.name == "military_crawl"
    is_human_gait = skill.name in HUMAN_LIKE_GAIT_SKILLS
    is_flight_gait = skill.name in FLIGHT_GAIT_SKILLS
    lin_sigma2 = 0.04 if is_crawl else (0.12 if is_flight_gait else 0.09)
    h_sigma2 = 0.0025 if skill.name in ("crawl", "military_crawl", "crouch", "sit", "squat_hold") else 0.0036
    tgx, tgy, tgz = SKILL_TARGET_GRAVITY[skill.name]
    roll_pen_crawl = 2.5 if is_military_crawl else 2.0
    air_t_min, air_t_max = float(skill.air_time_range_s[0]), float(skill.air_time_range_s[1])
    clr_target = float(skill.swing_clearance_target_m)
    flt_target = float(skill.flight_time_target_s)
    knee_limit = float(skill.knee_straight_limit_rad)
    vx_tol = 0.22 if skill.name == "run" else (0.18 if skill.name == "jog" else 0.12)
    history_len = int(skill.history_len)
    push_prob = CTRL_DT / max(float(terrain.push_interval_s), 0.2)
    push_max_dv = min(0.35, float(terrain.push_max_vel_m_s) * CTRL_DT * 4.0)

    # Geom IDs for foot sole height / contact detection (from humanoid.xml).
    foot_l_gid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_GEOM, "Foot_Left_1_col")
    toe_l_gid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_GEOM, "Toe_Left_1_col")
    foot_r_gid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_GEOM, "Foot_Right_1_col")
    toe_r_gid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_GEOM, "Toe_1_col")
    l_knee_idx = role_to_idx["l_knee_pitch"]
    r_knee_idx = role_to_idx["r_knee_pitch"]
    l_hip_idx = role_to_idx["l_hip_pitch"]
    r_hip_idx = role_to_idx["r_hip_pitch"]
    l_sh_idx = role_to_idx["l_shoulder_pitch"]
    r_sh_idx = role_to_idx["r_shoulder_pitch"]

    def quat_to_proj_gravity(quat_wxyz: jax.Array) -> jax.Array:
        qw, qx, qy, qz = quat_wxyz[0], quat_wxyz[1], quat_wxyz[2], quat_wxyz[3]
        gx = -2.0 * (qx * qz - qw * qy)
        gy = -2.0 * (qy * qz + qw * qx)
        gz = -(1.0 - 2.0 * (qx * qx + qy * qy))
        return jp.array([gx, gy, gz], dtype=jp.float32)

    def world_xy_to_body_xy(vel_xy: jax.Array, quat_wxyz: jax.Array) -> jax.Array:
        qw, qx, qy, qz = quat_wxyz[0], quat_wxyz[1], quat_wxyz[2], quat_wxyz[3]
        yaw = jp.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        cy, sy = jp.cos(yaw), jp.sin(yaw)
        vx_b = cy * vel_xy[0] + sy * vel_xy[1]
        vy_b = -sy * vel_xy[0] + cy * vel_xy[1]
        return jp.array([vx_b, vy_b], dtype=jp.float32)

    def sample_command(rng: jax.Array) -> jax.Array:
        k1, k2, k3, k4 = jax.random.split(rng, 4)
        vx = jax.random.uniform(k1, minval=skill.cmd_vx_range[0], maxval=skill.cmd_vx_range[1])
        vy = jax.random.uniform(k2, minval=skill.cmd_vy_range[0], maxval=skill.cmd_vy_range[1])
        vyaw = jax.random.uniform(k3, minval=skill.cmd_vyaw_range[0], maxval=skill.cmd_vyaw_range[1])
        h = jax.random.uniform(
            k4,
            minval=skill.cmd_target_height_range[0],
            maxval=skill.cmd_target_height_range[1],
        )
        return jp.array([vx, vy, vyaw, h], dtype=jp.float32)

    class RockyLocomotionEnv(PipelineEnv):
        def __init__(self):
            # Must use mjcf.load_model(mj_model) for brax 0.14.2 / mujoco 4.2.0.
            sys_model = mjcf.load_model(mj_model)
            super().__init__(sys=sys_model, backend="mjx", n_frames=skill.decimation_ticks)
            self._mjx_model = mjx_model

        @property
        def observation_size(self) -> int:
            return stacked_obs_dim(history_len)

        @property
        def action_size(self) -> int:
            return ACT_DIM

        def _make_obs_frame(
            self,
            d: mjx.Data,
            prev_act: jax.Array,
            cmd: jax.Array,
            rng: jax.Array,
        ) -> jax.Array:
            quat = d.sensordata[imu_quat_adr : imu_quat_adr + 4]
            gyro = d.sensordata[imu_gyro_adr : imu_gyro_adr + 3]
            grav = quat_to_proj_gravity(quat)
            if domain_rand:
                k_g, k_w = jax.random.split(rng)
                grav = grav + 0.02 * jax.random.normal(k_g, (3,))
                grav = grav / (jp.linalg.norm(grav) + 1e-6)
                gyro = gyro + 0.05 * jax.random.normal(k_w, (3,))
            # Sensor layout: gyro(3) + accel(3) + quat(4) + com(3) = 13, then 28 (pos, vel) pairs.
            sens_q = d.sensordata[13 : 13 + 2 * num_act : 2]
            sens_v = d.sensordata[14 : 13 + 2 * num_act : 2]
            q_err = (sens_q - q_stand)[active_idx]
            q_vel = jp.clip(sens_v[active_idx] / 8.0, -2.0, 2.0)
            return jp.concatenate(
                [
                    grav,
                    jp.clip(gyro / 5.0, -3.0, 3.0),
                    q_err,
                    q_vel,
                    prev_act,
                    cmd,
                ]
            )

        def reset(self, rng: jax.Array) -> State:
            rng, k_yaw, k_rp, k_j, k_cmd, k_obs = jax.random.split(rng, 6)
            d = mjx.make_data(self._mjx_model)

            yaw = jax.random.uniform(k_yaw, minval=-math.pi, maxval=math.pi)
            if skill.name == "lying_to_crawl":
                k_mode, k_rp = jax.random.split(k_rp)
                choice = jax.random.randint(k_mode, (), 0, 4)
                # 0: supine (-pi/2 pitch), 1: prone (+pi/2 pitch), 2: left side (+pi/2 roll), 3: right side (-pi/2 roll)
                base_pitch = jp.where(choice == 0, -0.5 * math.pi, jp.where(choice == 1, 0.5 * math.pi, 0.0))
                base_roll = jp.where(choice == 2, 0.5 * math.pi, jp.where(choice == 3, -0.5 * math.pi, 0.0))
                rp_jit = jax.random.uniform(k_rp, (2,), minval=-0.06, maxval=0.06) if domain_rand else jp.zeros((2,), dtype=jp.float32)
                roll = base_roll + rp_jit[0]
                pitch = base_pitch + rp_jit[1]
            elif domain_rand:
                rp_jit = jax.random.uniform(k_rp, (2,), minval=-0.06, maxval=0.06)
                roll = rp_jit[0]
                pitch = skill.init_pitch_rad + rp_jit[1]
            else:
                roll = jp.array(0.0, dtype=jp.float32)
                pitch = jp.array(skill.init_pitch_rad, dtype=jp.float32)

            cr, sr = jp.cos(roll * 0.5), jp.sin(roll * 0.5)
            cp, sp = jp.cos(pitch * 0.5), jp.sin(pitch * 0.5)
            cy, sy = jp.cos(yaw * 0.5), jp.sin(yaw * 0.5)
            q_root = jp.array(
                [
                    cr * cp * cy + sr * sp * sy,
                    sr * cp * cy - cr * sp * sy,
                    cr * sp * cy + sr * cp * sy,
                    cr * cp * sy - sr * sp * cy,
                ],
                dtype=jp.float32,
            )
            q_init_act = q_base
            if domain_rand:
                q_init_act = jp.clip(
                    q_init_act + jax.random.uniform(k_j, (num_act,), minval=-0.05, maxval=0.05),
                    ctrl_lo,
                    ctrl_hi,
                )

            qpos = d.qpos.at[0:3].set(jp.array([0.0, 0.0, skill.init_root_z_m], dtype=jp.float32))
            qpos = qpos.at[3:7].set(q_root)
            qpos = qpos.at[act_qpos_idx_arr].set(q_init_act)
            d = d.replace(qpos=qpos, qvel=jp.zeros_like(d.qvel), ctrl=q_init_act)
            d = mjx.forward(self._mjx_model, d)

            prev_act = jp.zeros(ACT_DIM, dtype=jp.float32)
            cmd = sample_command(k_cmd)
            obs_frame = self._make_obs_frame(d, prev_act, cmd, k_obs)
            obs_hist = jp.tile(obs_frame[None, :], (history_len, 1))
            obs = obs_hist.reshape(-1)

            com = d.sensordata[com_adr : com_adr + 3]
            quat = d.sensordata[imu_quat_adr : imu_quat_adr + 4]
            grav = quat_to_proj_gravity(quat)
            metrics = {
                "com_z": com[2],
                "upright": -grav[2],
                "vx": jp.array(0.0, dtype=jp.float32),
                "success": jp.array(0.0, dtype=jp.float32),
            }
            info = {
                "rng": rng,
                "prev_act": prev_act,
                "cmd": cmd,
                "obs_hist": obs_hist,
                "feet_air_time": jp.zeros(2, dtype=jp.float32),
                "prev_feet_contact": jp.ones(2, dtype=jp.float32),
                "flight_time": jp.array(0.0, dtype=jp.float32),
                "step": jp.array(0, dtype=jp.int32),
            }
            return State(
                pipeline_state=d,
                obs=obs,
                reward=jp.array(0.0, dtype=jp.float32),
                done=jp.array(0.0, dtype=jp.float32),
                metrics=metrics,
                info=info,
            )

        def step(self, state: State, action: jax.Array) -> State:
            action = jp.clip(action, -1.0, 1.0)
            rng, k_obs, k_push, k_pv, k_cmd = jax.random.split(state.info["rng"], 5)
            step_idx = state.info["step"] + 1

            # Periodically resample command so the policy generalizes across targets.
            new_cmd = sample_command(k_cmd)
            cmd = jp.where((step_idx % CMD_RESAMPLE_STEPS) == 0, new_cmd, state.info["cmd"])

            q_cmd = q_base.at[active_idx].add(action * skill.max_action_rad)
            q_cmd = jp.clip(q_cmd, ctrl_lo, ctrl_hi)

            d = state.pipeline_state
            if domain_rand and terrain.push_enabled:
                do_push = jax.random.uniform(k_push) < push_prob
                push_v = jax.random.uniform(k_pv, (2,), minval=-push_max_dv, maxval=push_max_dv)
                d = d.replace(qvel=d.qvel.at[0:2].add(jp.where(do_push, push_v, jp.zeros(2))))

            def substep(d_cur, _):
                return mjx.step(self._mjx_model, d_cur.replace(ctrl=q_cmd)), None

            d, _ = jax.lax.scan(substep, d, None, length=skill.decimation_ticks)

            quat_n = d.sensordata[imu_quat_adr : imu_quat_adr + 4]
            gyro_n = d.sensordata[imu_gyro_adr : imu_gyro_adr + 3]
            grav_n = quat_to_proj_gravity(quat_n)
            com = d.sensordata[com_adr : com_adr + 3]
            com_z = com[2]
            upright = -grav_n[2]

            vel_body_xy = world_xy_to_body_xy(d.qvel[0:2], quat_n)
            vx_body = vel_body_xy[0]
            vy_body = vel_body_xy[1]
            vyaw = gyro_n[2]

            cmd_vx, cmd_vy, cmd_vyaw, cmd_h = cmd[0], cmd[1], cmd[2], cmd[3]
            r_lin_vel = jp.exp(-(jp.square(vx_body - cmd_vx) + jp.square(vy_body - cmd_vy)) / lin_sigma2)
            r_ang_vel = jp.exp(-jp.square(vyaw - cmd_vyaw) / 0.25)
            r_height = jp.exp(-jp.square(com_z - cmd_h) / h_sigma2)

            # Track per-foot sole clearance, contact, airtime, and double-flight time.
            sole_z_l = jp.minimum(
                d.geom_xpos[foot_l_gid, 2] - FOOT_BOX_HALF_Z_M,
                d.geom_xpos[toe_l_gid, 2] - TOE_BOX_HALF_Z_M,
            )
            sole_z_r = jp.minimum(
                d.geom_xpos[foot_r_gid, 2] - FOOT_BOX_HALF_Z_M,
                d.geom_xpos[toe_r_gid, 2] - TOE_BOX_HALF_Z_M,
            )
            sole_z = jp.array([jp.maximum(0.0, sole_z_l), jp.maximum(0.0, sole_z_r)], dtype=jp.float32)
            feet_contact = (sole_z <= FOOT_CONTACT_THRESHOLD_M).astype(jp.float32)
            prev_contact = state.info["prev_feet_contact"]
            first_contact = ((feet_contact > 0.5) & (prev_contact < 0.5)).astype(jp.float32)
            air_time_prev = state.info["feet_air_time"] + CTRL_DT
            both_airborne = (feet_contact[0] < 0.5) & (feet_contact[1] < 0.5)
            flight_time_cur = jp.where(both_airborne, state.info["flight_time"] + CTRL_DT, jp.array(0.0, dtype=jp.float32))

            r_stance_knee = jp.array(0.0, dtype=jp.float32)
            r_air_time = jp.array(0.0, dtype=jp.float32)
            r_clearance = jp.array(0.0, dtype=jp.float32)
            r_arm_swing = jp.array(0.0, dtype=jp.float32)
            r_flight = jp.array(0.0, dtype=jp.float32)
            r_alt_crawl = jp.array(0.0, dtype=jp.float32)

            if is_crawl:
                r_orient = jp.exp(
                    -(
                        jp.square(grav_n[0] - tgx)
                        + roll_pen_crawl * jp.square(grav_n[1] - tgy)
                        + jp.square(grav_n[2] - tgz)
                    )
                    / 0.25
                )
                if is_military_crawl:
                    sens_q_c = d.sensordata[13 : 13 + 2 * num_act : 2]
                    moving_c = (jp.hypot(cmd_vx, cmd_vy) > 0.02).astype(jp.float32)
                    r_alt_crawl = moving_c * 0.5 * (
                        jp.tanh(jp.abs(sens_q_c[l_sh_idx] - sens_q_c[r_sh_idx]))
                        + jp.tanh(jp.abs(sens_q_c[l_hip_idx] - sens_q_c[r_hip_idx]))
                    )
                    success = (
                        (com_z >= 0.04)
                        & (com_z <= 0.11)
                        & (grav_n[0] > 0.6)
                        & (jp.abs(vx_body - cmd_vx) < 0.09)
                    ).astype(jp.float32)
                else:
                    success = (
                        (com_z >= 0.07)
                        & (com_z <= 0.18)
                        & (grav_n[0] > 0.5)
                        & (jp.abs(vx_body - cmd_vx) < 0.10)
                    ).astype(jp.float32)
            else:
                r_orient = jp.square(jp.clip(0.5 * (upright + 1.0), 0.0, 1.0))
                if is_human_gait:
                    sens_q = d.sensordata[13 : 13 + 2 * num_act : 2]
                    moving = (jp.hypot(cmd_vx, cmd_vy) > 0.05).astype(jp.float32)
                    # Straight-knee stance reward (extended knees 0..knee_limit_rad on stance legs).
                    knees = jp.array([sens_q[l_knee_idx], sens_q[r_knee_idx]], dtype=jp.float32)
                    knee_excess = jp.maximum(0.0, jp.abs(knees) - knee_limit)
                    knee_scores = jp.exp(-jp.square(knee_excess / 0.25))
                    stance_sum = jp.sum(feet_contact)
                    r_stance_knee = jp.where(
                        stance_sum > 0.5,
                        jp.sum(feet_contact * knee_scores) / jp.maximum(stance_sum, 1e-6),
                        jp.array(0.0, dtype=jp.float32),
                    )
                    # Swing-foot airtime reward inside [air_t_min, air_t_max] on touchdown.
                    ramp_up = jp.clip((air_time_prev - 0.08) / max(air_t_min - 0.08, 1e-3), 0.0, 1.0)
                    ramp_dn = jp.exp(-jp.square(jp.maximum(0.0, air_time_prev - air_t_max) / 0.15))
                    air_score = jp.where(
                        air_time_prev < air_t_min,
                        ramp_up,
                        jp.where(air_time_prev <= air_t_max, 1.0, ramp_dn),
                    )
                    r_air_time = moving * jp.sum(air_score * first_contact)
                    # Swing-foot clearance reward mid-swing.
                    r_clearance = moving * jp.sum(
                        (1.0 - feet_contact) * jp.exp(-jp.square((sole_z - clr_target) / 0.025))
                    )
                    # Counter-phase arm swing + low roll wobble.
                    l_arm_err = jp.square(sens_q[l_sh_idx] + sens_q[l_hip_idx])
                    r_arm_err = jp.square(sens_q[r_sh_idx] + sens_q[r_hip_idx])
                    r_arm = 0.5 * (jp.exp(-l_arm_err / 0.25) + jp.exp(-r_arm_err / 0.25))
                    roll_quiet = jp.exp(-jp.square(gyro_n[0]) / 0.50)
                    r_arm_swing = 0.7 * r_arm + 0.3 * roll_quiet
                    if is_flight_gait:
                        r_flight = both_airborne.astype(jp.float32) * jp.exp(
                            -jp.square((flight_time_cur - flt_target) / 0.06)
                        )
                success = (
                    (com_z >= 0.7 * cmd_h)
                    & (upright > 0.80)
                    & (jp.abs(vx_body - cmd_vx) < vx_tol)
                ).astype(jp.float32)

            feet_air_time_next = jp.where(feet_contact > 0.5, jp.zeros(2, dtype=jp.float32), air_time_prev)

            p_action_rate = w_rate * jp.sum(jp.square(action - state.info["prev_act"]))
            p_action_mag = w_mag * jp.sum(jp.square(action))
            p_torque = w_tau * jp.sum(jp.square(d.actuator_force / max(torque_cap_nm, 0.1)))

            reward = (
                w_lin * r_lin_vel
                + w_ang * r_ang_vel
                + w_h * r_height
                + w_ori * r_orient
                + w_knee * r_stance_knee
                + w_air * r_air_time
                + w_clr * r_clearance
                + w_arm * r_arm_swing
                + w_flt * r_flight
                + w_alt * r_alt_crawl
                - p_action_rate
                - p_action_mag
                - p_torque
            )

            obs_frame = self._make_obs_frame(d, action, cmd, k_obs)
            obs_hist = jp.concatenate([state.info["obs_hist"][1:], obs_frame[None, :]], axis=0)
            obs = obs_hist.reshape(-1)

            # Preserve wrapper-added keys in state.metrics and state.info.
            metrics = {
                **state.metrics,
                "com_z": com_z,
                "upright": upright,
                "vx": vx_body,
                "success": success,
            }
            info = {
                **state.info,
                "rng": rng,
                "prev_act": action,
                "cmd": cmd,
                "obs_hist": obs_hist,
                "feet_air_time": feet_air_time_next,
                "prev_feet_contact": feet_contact,
                "flight_time": flight_time_cur,
                "step": step_idx,
            }
            return state.replace(
                pipeline_state=d,
                obs=obs,
                reward=reward,
                done=jp.array(0.0, dtype=jp.float32),
                metrics=metrics,
                info=info,
            )

    return RockyLocomotionEnv()


def train_locomotion(
    args: argparse.Namespace,
    hw_preset: HardwarePreset,
    skill: SkillPreset,
    terrain: TerrainRandConfig,
) -> None:
    """Full MJX/Brax PPO training loop for Rocky Mk1 locomotion skills."""
    import jax  # type: ignore
    from brax.training.agents.ppo import networks as ppo_networks  # type: ignore
    from brax.training.agents.ppo import train as ppo  # type: ignore

    backend = jax.default_backend()
    print(f"JAX backend: {backend} | devices: {jax.devices()}")
    if hw_preset.requires_gpu and backend != "gpu":
        print(
            f"WARNING: Requested GPU preset '{hw_preset.name}', but JAX initialized on '{backend}'. "
            "Training will be VERY slow on CPU."
        )

    meta = json.loads(args.meta.read_text(encoding="utf-8"))
    env = build_locomotion_env(
        args.xml,
        meta,
        skill=skill,
        terrain=terrain,
        torque_cap_nm=args.torque_nm,
        domain_rand=not args.no_dr,
    )

    make_networks = functools.partial(
        ppo_networks.make_ppo_networks,
        policy_hidden_layer_sizes=(skill.hidden_dim, skill.hidden_dim),
        value_hidden_layer_sizes=(128, 128),
    )

    t_start = time.monotonic()

    def progress(num_steps: int, metrics: Dict[str, Any]) -> None:
        elapsed = max(time.monotonic() - t_start, 1e-6)
        sps = num_steps / elapsed
        r = float(metrics.get("eval/episode_reward", float("nan")))
        s = float(metrics.get("eval/episode_success", float("nan")))
        cz = float(metrics.get("eval/episode_com_z", float("nan")))
        up = float(metrics.get("eval/episode_upright", float("nan")))
        vx = float(metrics.get("eval/episode_vx", float("nan")))
        print(format_progress_line(num_steps, r, s, sps, cz, up, vx), flush=True)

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
        _make_inference_fn, params, metrics = ppo.train(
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
                f"CUDA out of memory under preset '{hw_preset.name}' "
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
                "skill": skill.name,
                "skill_id": skill.skill_id,
                "preset": hw_preset.name,
                "scope": hw_preset.scope,
                "torque_cap_nm": args.torque_nm,
                "hidden_dim": skill.hidden_dim,
                "history_len": skill.history_len,
                "obs_dim": stacked_obs_dim(skill.history_len),
                "act_dim": ACT_DIM,
                "max_action_rad": skill.max_action_rad,
                "metrics": {
                    k: float(v)
                    for k, v in metrics.items()
                    if hasattr(v, "item") or isinstance(v, (int, float))
                },
            },
            f,
        )
    print(f"Saved checkpoint to {args.out}")


def build_arg_parser() -> argparse.ArgumentParser:
    preset_choices = ["auto", *PRESETS.keys()]
    parser = argparse.ArgumentParser(
        description="Train Rocky Mk1 blind rough-terrain locomotion skill (DirectPdTarget `.rkskill` v1)"
    )
    parser.add_argument("--skill", choices=list(SKILL_PRESETS.keys()), default="walk_rough")
    parser.add_argument("--preset", choices=preset_choices, default="auto")
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print resolved config and exit without importing JAX/MuJoCo",
    )
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--meta", type=Path, default=DEFAULT_META)
    parser.add_argument("--torque-nm", type=float, default=DEFAULT_TORQUE_NM)
    parser.add_argument("--timesteps", type=int, default=None)
    parser.add_argument("--num-envs", type=int, default=None)
    parser.add_argument("--batch-size", type=int, default=None)
    parser.add_argument("--num-minibatches", type=int, default=None)
    parser.add_argument("--unroll-length", type=int, default=None)
    parser.add_argument("--episode-len", type=int, default=500, help="Policy steps (500 * 0.02s = 10.0s)")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--no-dr", action="store_true", help="Disable domain randomization and random pushes")
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument(
        "--export-rkskill",
        type=Path,
        default=None,
        help="Optional output path to export trained checkpoint as .rkskill",
    )
    return parser


def main() -> None:
    parser = build_arg_parser()
    args = parser.parse_args()

    gpu = detect_nvidia_gpu()
    hw_preset = resolve_preset(args.preset, gpu)
    skill = SKILL_PRESETS[args.skill]
    terrain = effective_terrain_for_skill(skill, TerrainRandConfig())

    if args.timesteps is None:
        args.timesteps = hw_preset.default_timesteps_mixed
    if args.num_envs is None:
        args.num_envs = hw_preset.num_envs
    if args.batch_size is None:
        args.batch_size = hw_preset.batch_size
    if args.num_minibatches is None:
        args.num_minibatches = hw_preset.num_minibatches
    if args.unroll_length is None:
        args.unroll_length = hw_preset.unroll_length
    if args.out is None:
        args.out = default_checkpoint_path(hw_preset, skill)

    xla_env = configure_xla_env(hw_preset)
    print_config_summary(
        hw_preset=hw_preset,
        skill=skill,
        terrain=terrain,
        args=args,
        xla_env=xla_env,
    )

    if args.dry_run:
        print("Dry run complete (no training started).")
        return

    train_locomotion(args, hw_preset, skill, terrain)

    if args.export_rkskill is not None and args.out.exists():
        hdr = export_from_pickle(
            args.out,
            args.export_rkskill,
            name=skill.name,
            skill_id=skill.skill_id,
            mode=skill.mode,
            history_len=skill.history_len,
            decimation_ticks=skill.decimation_ticks,
            max_action_rad=skill.max_action_rad,
            act_dim_override=ACT_DIM,
        )
        print(f"Exported {args.export_rkskill} (crc32={hdr['crc32_hex']})")


if __name__ == "__main__":
    main()
