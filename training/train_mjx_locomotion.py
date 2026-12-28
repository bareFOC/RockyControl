#!/usr/bin/env python3
"""MuJoCo + MJX (JAX) + Brax PPO trainer scaffold for Rocky Mk1 blind rough-terrain locomotion.

Follows the conventions of `training/train_mjx_standup.py` while targeting
`DirectPdTarget` `.rkskill` v1 policies with:
  - Terrain & domain randomization (`TerrainRandConfig`): heightfield bumps,
    slopes ±12°, friction 0.35..1.2, mass/CoM ±15%, torque scale,
    control latency 0–15 ms, random pushes.
  - Observation history stacking (`history_len = 5`).
  - Command conditioning (`[vx, vy, vyaw, target_height]`).
  - Skill presets (`walk_rough`, `crouch`, `crawl`).
"""

from __future__ import annotations

import argparse
import json
import pickle
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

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
    # Command conditioning ranges: [vx (m/s), vy (m/s), vyaw (rad/s), target_height (m)]
    cmd_vx_range: Tuple[float, float] = (-0.25, 0.55)
    cmd_vy_range: Tuple[float, float] = (-0.20, 0.20)
    cmd_vyaw_range: Tuple[float, float] = (-0.60, 0.60)
    cmd_target_height_range: Tuple[float, float] = (0.34, 0.42)
    reward_weights: Tuple[Tuple[str, float], ...] = (
        ("lin_vel_track", 2.0),
        ("ang_vel_track", 1.2),
        ("height_track", 1.0),
        ("upright", 1.5),
        ("foot_clearance", 0.6),
        ("energy", -0.002),
        ("action_rate", -0.04),
    )


SKILL_PRESETS: Dict[str, SkillPreset] = {
    "walk_rough": SkillPreset(
        name="walk_rough",
        skill_id=10,
        description="Blind rough-terrain bipedal walking over bumps and ±12° slopes",
        max_action_rad=0.85,
        cmd_vx_range=(-0.25, 0.55),
        cmd_vy_range=(-0.20, 0.20),
        cmd_vyaw_range=(-0.60, 0.60),
        cmd_target_height_range=(0.36, 0.42),
    ),
    "crouch": SkillPreset(
        name="crouch",
        skill_id=11,
        description="Low-CoM crouched locomotion for tight clearance and high stability",
        max_action_rad=0.90,
        cmd_vx_range=(-0.15, 0.35),
        cmd_vy_range=(-0.15, 0.15),
        cmd_vyaw_range=(-0.45, 0.45),
        cmd_target_height_range=(0.24, 0.32),
        reward_weights=(
            ("lin_vel_track", 1.8),
            ("ang_vel_track", 1.0),
            ("height_track", 2.2),
            ("upright", 1.8),
            ("energy", -0.002),
            ("action_rate", -0.05),
        ),
    ),
    "crawl": SkillPreset(
        name="crawl",
        skill_id=12,
        description="Low wide crawl gait for extreme slopes or degraded stability",
        max_action_rad=1.05,
        cmd_vx_range=(-0.10, 0.25),
        cmd_vy_range=(-0.10, 0.10),
        cmd_vyaw_range=(-0.35, 0.35),
        cmd_target_height_range=(0.14, 0.22),
        reward_weights=(
            ("lin_vel_track", 1.6),
            ("ang_vel_track", 0.8),
            ("height_track", 2.5),
            ("upright", 0.8),
            ("contact_smooth", 0.8),
            ("energy", -0.003),
            ("action_rate", -0.06),
        ),
    ),
}


def stacked_obs_dim(history_len: int = DEFAULT_HISTORY_LEN) -> int:
    return SINGLE_FRAME_OBS_DIM * history_len


def build_command_vector(vx: float, vy: float, vyaw: float, target_height: float) -> List[float]:
    """Pack the 4D locomotion command vector `[vx, vy, vyaw, target_height]`."""
    return [float(vx), float(vy), float(vyaw), float(target_height)]


def default_checkpoint_path(hw_preset: HardwarePreset, skill: SkillPreset) -> Path:
    return CHECKPOINT_ROOT / f"rocky_loco_{skill.name}_{hw_preset.name}.pkl"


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
        "max_action_rad": skill.max_action_rad,
        "hw_preset": hw_preset.name,
        "num_envs": args.num_envs,
        "batch_size": args.batch_size,
        "num_minibatches": args.num_minibatches,
        "unroll_length": args.unroll_length,
        "timesteps": args.timesteps,
        "episode_len": args.episode_len,
        "terrain_rand": asdict(terrain),
        "out_checkpoint": str(args.out),
        "xla_env": xla_env,
    }
    print(json.dumps(summary, indent=2))


def train_locomotion(
    args: argparse.Namespace,
    hw_preset: HardwarePreset,
    skill: SkillPreset,
    terrain: TerrainRandConfig,
) -> None:
    """Scaffolded MJX/Brax PPO training entry point for rough-terrain locomotion."""
    import functools

    import jax  # type: ignore
    import jax.numpy as jp  # type: ignore
    import mujoco  # type: ignore
    from brax.training.agents.ppo import networks as ppo_networks  # type: ignore
    from brax.training.agents.ppo import train as ppo  # type: ignore
    from mujoco import mjx  # type: ignore

    meta = json.loads(args.meta.read_text(encoding="utf-8"))
    mj_model = mujoco.MjModel.from_xml_path(str(args.xml))
    mj_model.opt.timestep = SIM_DT
    mjx_model = mjx.put_model(mj_model)

    print(
        f"Initialized MJX model ({mj_model.nq} qpos, {mj_model.nv} qvel, {mj_model.nu} actuators) "
        f"for skill '{skill.name}' with history_len={skill.history_len} and "
        f"terrain friction={terrain.friction_range}, slope={terrain.slope_deg_range} deg."
    )
    print(f"JAX backend: {jax.default_backend()} ({jax.devices()})")

    # Placeholder hook: wire full heightfield/latency-buffer MJX Env here when training on GPU.
    _ = (mjx_model, jp, ppo_networks, ppo, functools, meta)

    raise SystemExit(
        "train_mjx_locomotion.py scaffold loaded MJX successfully, but the full rough-terrain "
        "MJX Env step/reward loop is pending GPU training integration. Use --dry-run to inspect "
        "resolved configuration."
    )


def main() -> None:
    preset_choices = ["auto", *PRESETS.keys()]
    parser = argparse.ArgumentParser(
        description="Train Rocky Mk1 blind rough-terrain locomotion skill (DirectPdTarget `.rkskill` v1)"
    )
    parser.add_argument("--skill", choices=list(SKILL_PRESETS.keys()), default="walk_rough")
    parser.add_argument("--preset", choices=preset_choices, default="auto")
    parser.add_argument("--dry-run", action="store_true", help="Print resolved config and exit without importing JAX/MuJoCo")
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--meta", type=Path, default=DEFAULT_META)
    parser.add_argument("--timesteps", type=int, default=None)
    parser.add_argument("--num-envs", type=int, default=None)
    parser.add_argument("--batch-size", type=int, default=None)
    parser.add_argument("--num-minibatches", type=int, default=None)
    parser.add_argument("--unroll-length", type=int, default=None)
    parser.add_argument("--episode-len", type=int, default=500, help="Policy steps (500 * 0.02s = 10.0s)")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--export-rkskill", type=Path, default=None, help="Optional output path to export trained checkpoint as .rkskill")
    args = parser.parse_args()

    gpu = detect_nvidia_gpu()
    hw_preset = resolve_preset(args.preset, gpu)
    skill = SKILL_PRESETS[args.skill]
    terrain = TerrainRandConfig()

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
