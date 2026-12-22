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
from pathlib import Path
from typing import Any, Dict, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_XML = REPO_ROOT / "training" / "mujoco" / "humanoid.xml"
DEFAULT_META = REPO_ROOT / "training" / "mujoco" / "humanoid_meta.json"

SIM_DT = 0.005
ACTION_REPEAT = 4  # 50 Hz policy over 200 Hz servo loop
CTRL_DT = SIM_DT * ACTION_REPEAT
STANDUP_DURATION_S = 2.8
RESIDUAL_STANDUP_RAD = 0.35
RESIDUAL_HOLD_RAD = 0.15


def build_mjx_env(
    xml_path: Path,
    meta: dict,
    stage: str = "supine",
    torque_cap_nm: float = 0.90,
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
            sys = mjcf.load(str(xml_path))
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
            else:
                pitch = -0.5 * math.pi
                roll = 0.0
            cr, sr = jp.cos(roll * 0.5), jp.sin(roll * 0.5)
            cp, sp = jp.cos(pitch * 0.5), jp.sin(pitch * 0.5)
            cy, sy = jp.cos(yaw * 0.5), jp.sin(yaw * 0.5)
            q_root = jp.array([
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ])
            qpos = d.qpos.at[0:3].set(jp.array([0.0, 0.0, 0.065]))
            qpos = qpos.at[3:7].set(q_root)
            d = d.replace(qpos=qpos, qvel=jp.zeros_like(d.qvel))
            d = mjx.forward(self._mjx_model, d)

            prev_act = jp.zeros(int(meta["active_residual_dim"]), dtype=jp.float32)
            phase_p = jp.array(0.0, dtype=jp.float32)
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

            p_action_rate = 0.08 * jp.sum(jp.square(action - state.info["prev_act"]))
            p_action_mag = 0.02 * jp.sum(jp.square(action))
            p_torque = 0.015 * jp.sum(jp.square(d.actuator_force / max(torque_cap_nm, 0.1)))
            p_angvel = 0.02 * jp.sum(jp.square(d.qvel[3:6]))

            reward = 2.0 * r_height + 2.5 * r_upright + r_stand_bonus + r_quiet - p_action_rate - p_action_mag - p_torque - p_angvel
            success = ((com_z > 0.185) & (upright > 0.94)).astype(jp.float32)

            obs = self._make_obs(d, action, phase_p, k_obs)
            metrics = {"com_z": com_z, "upright": upright, "success": success}
            return state.replace(
                pipeline_state=d,
                obs=obs,
                reward=reward,
                done=jp.array(0.0),
                metrics=metrics,
                info={"rng": rng, "prev_act": action, "phase_p": phase_p, "step": state.info["step"] + 1},
            )

    return RockyStandUpEnv()


def train(args: argparse.Namespace) -> None:
    import jax
    from brax.training.agents.ppo import networks as ppo_networks
    from brax.training.agents.ppo import train as ppo
    import pickle

    meta = json.loads(args.meta.read_text(encoding="utf-8"))
    print(f"JAX devices: {jax.devices()}")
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

    def progress(num_steps: int, metrics: Dict[str, Any]) -> None:
        r = metrics.get("eval/episode_reward", float("nan"))
        s = metrics.get("eval/episode_success", float("nan"))
        print(f"step={num_steps:9d} | reward={r:8.2f} | success={s:.3f}")

    make_inference_fn, params, metrics = ppo.train(
        environment=env,
        num_timesteps=args.timesteps,
        num_evals=10,
        reward_scaling=1.0,
        episode_length=args.episode_len,
        normalize_observations=True,
        action_repeat=1,
        unroll_length=16,
        num_minibatches=32,
        num_updates_per_batch=4,
        discounting=0.985,
        learning_rate=3e-4,
        entropy_cost=1e-3,
        num_envs=args.num_envs,
        batch_size=args.batch_size,
        network_factory=make_networks,
        seed=args.seed,
        progress_fn=progress,
    )

    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("wb") as f:
        pickle.dump(
            {
                "params": params,
                "meta": meta,
                "stage": args.stage,
                "torque_cap_nm": args.torque_nm,
                "hidden_dim": 64,
                "metrics": {k: float(v) for k, v in metrics.items() if hasattr(v, "item") or isinstance(v, (int, float))},
            },
            f,
        )
    print(f"Saved checkpoint to {args.out}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Train Rocky Mk1 hybrid residual stand-up policy with MuJoCo MJX + Brax PPO")
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--meta", type=Path, default=DEFAULT_META)
    parser.add_argument("--stage", choices=["supine", "mixed"], default="supine")
    parser.add_argument("--torque-nm", type=float, default=0.90)
    parser.add_argument("--timesteps", type=int, default=8_000_000)
    parser.add_argument("--num-envs", type=int, default=2048)
    parser.add_argument("--batch-size", type=int, default=512)
    parser.add_argument("--episode-len", type=int, default=350, help="Policy steps (350 * 0.02s = 7.0s)")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--no-dr", action="store_true")
    parser.add_argument("--out", type=Path, default=REPO_ROOT / "training" / "checkpoints" / "rocky_standup_stage_a.pkl")
    args = parser.parse_args()
    train(args)


if __name__ == "__main__":
    main()
