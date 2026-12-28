#!/usr/bin/env python3
"""Stdlib unit tests for `training/train_mjx_locomotion.py` (no JAX/GPU required)."""

from __future__ import annotations

import json
import re
import subprocess
import sys
import unittest
from pathlib import Path

TRAINING_DIR = Path(__file__).resolve().parent
if str(TRAINING_DIR) not in sys.path:
    sys.path.insert(0, str(TRAINING_DIR))

import train_mjx_locomotion as loco  # noqa: E402

PROGRESS_RE = re.compile(
    r"step=\s*(\d+)\s*\|\s*reward=\s*([+-]?\d+(?:\.\d+)?|nan)\s*\|\s*"
    r"success=\s*([+-]?\d+(?:\.\d+)?|nan)(?:\s*\|\s*(\d+(?:\.\d+)?)\s*steps/s)?",
    re.IGNORECASE,
)


class TestTrainMjxLocomotion(unittest.TestCase):
    def test_cli_defaults_and_flags(self) -> None:
        parser = loco.build_arg_parser()
        args = parser.parse_args(
            [
                "--skill",
                "crawl",
                "--preset",
                "local-3050-8gb",
                "--torque-nm",
                "0.85",
                "--no-dr",
                "--export-rkskill",
                "/tmp/crawl.rkskill",
                "--dry-run",
            ]
        )
        self.assertEqual(args.skill, "crawl")
        self.assertEqual(args.preset, "local-3050-8gb")
        self.assertAlmostEqual(args.torque_nm, 0.85)
        self.assertTrue(args.no_dr)
        self.assertTrue(args.dry_run)
        self.assertEqual(args.export_rkskill, Path("/tmp/crawl.rkskill"))

    def test_dry_run_crawl_outputs_valid_json_without_jax(self) -> None:
        script = TRAINING_DIR / "train_mjx_locomotion.py"
        proc = subprocess.run(
            [
                sys.executable,
                str(script),
                "--skill",
                "crawl",
                "--preset",
                "local-3050-8gb",
                "--export-rkskill",
                "/tmp/test_crawl.rkskill",
                "--dry-run",
            ],
            capture_output=True,
            text=True,
            check=True,
        )
        self.assertIn("Dry run complete", proc.stdout)
        json_part = proc.stdout.split("Dry run complete", 1)[0].strip()
        cfg = json.loads(json_part)
        self.assertEqual(cfg["skill"], "crawl")
        self.assertEqual(cfg["mode"], "DirectPdTarget")
        self.assertEqual(cfg["single_frame_obs_dim"], 76)
        self.assertEqual(cfg["history_len"], 5)
        self.assertEqual(cfg["stacked_obs_dim"], 380)
        self.assertEqual(cfg["act_dim"], 22)
        self.assertAlmostEqual(cfg["init_root_z_m"], 0.10, places=3)
        self.assertEqual(cfg["export_rkskill"], "/tmp/test_crawl.rkskill")

    def test_obs_history_shapes_and_rolling_order(self) -> None:
        self.assertEqual(loco.stacked_obs_dim(5), 5 * loco.SINGLE_FRAME_OBS_DIM)
        f0 = [float(i) for i in range(loco.SINGLE_FRAME_OBS_DIM)]
        hist = loco.init_obs_history(f0, history_len=5)
        self.assertEqual(len(hist), 5)
        self.assertTrue(all(len(r) == loco.SINGLE_FRAME_OBS_DIM for r in hist))

        f1 = [100.0 + float(i) for i in range(loco.SINGLE_FRAME_OBS_DIM)]
        hist2 = loco.update_obs_history(hist, f1)
        self.assertEqual(len(hist2), 5)
        self.assertEqual(hist2[0], f0)
        self.assertEqual(hist2[-1], f1)

        flat = loco.flatten_obs_history(hist2)
        self.assertEqual(len(flat), 380)
        self.assertEqual(flat[-loco.SINGLE_FRAME_OBS_DIM :], f1)

    def test_crawl_reward_prefers_low_level_prone_over_vertical(self) -> None:
        skill = loco.SKILL_PRESETS["crawl"]
        self.assertEqual(skill.cmd_target_height_range, (0.10, 0.16))
        zeros = [0.0] * loco.ACT_DIM
        cmd = loco.build_command_vector(0.15, 0.0, 0.0, 0.12)

        prone_ok = loco.compute_locomotion_reward_py(
            skill=skill,
            grav=(0.96, 0.0, -0.26),
            com_z=0.12,
            vx_body=0.15,
            vy_body=0.0,
            vyaw=0.0,
            cmd=cmd,
            action=zeros,
            prev_action=zeros,
            actuator_force=zeros,
        )
        standing_bad = loco.compute_locomotion_reward_py(
            skill=skill,
            grav=(0.0, 0.0, -1.0),
            com_z=0.22,
            vx_body=0.15,
            vy_body=0.0,
            vyaw=0.0,
            cmd=cmd,
            action=zeros,
            prev_action=zeros,
            actuator_force=zeros,
        )
        rolled_bad = loco.compute_locomotion_reward_py(
            skill=skill,
            grav=(0.2, 0.98, 0.0),
            com_z=0.12,
            vx_body=0.15,
            vy_body=0.0,
            vyaw=0.0,
            cmd=cmd,
            action=zeros,
            prev_action=zeros,
            actuator_force=zeros,
        )

        self.assertEqual(prone_ok["success"], 1.0)
        self.assertEqual(standing_bad["success"], 0.0)
        self.assertGreater(prone_ok["reward"], standing_bad["reward"])
        self.assertGreater(prone_ok["r_orient"], rolled_bad["r_orient"])

    def test_smooth_penalties_are_gentle(self) -> None:
        skill = loco.SKILL_PRESETS["crawl"]
        w = loco.skill_reward_weight_map(skill)
        self.assertGreaterEqual(w["action_rate"], -0.02)
        self.assertGreaterEqual(w["action_mag"], -0.01)
        self.assertGreaterEqual(w["torque"], -0.01)

    def test_walk_rough_rewards_upright(self) -> None:
        skill = loco.SKILL_PRESETS["walk_rough"]
        zeros = [0.0] * loco.ACT_DIM
        cmd = loco.build_command_vector(0.25, 0.0, 0.0, 0.21)
        upright = loco.compute_locomotion_reward_py(
            skill=skill,
            grav=(0.0, 0.0, -1.0),
            com_z=0.21,
            vx_body=0.25,
            vy_body=0.0,
            vyaw=0.0,
            cmd=cmd,
            action=zeros,
            prev_action=zeros,
            actuator_force=zeros,
        )
        fallen = loco.compute_locomotion_reward_py(
            skill=skill,
            grav=(1.0, 0.0, 0.0),
            com_z=0.08,
            vx_body=0.0,
            vy_body=0.0,
            vyaw=0.0,
            cmd=cmd,
            action=zeros,
            prev_action=zeros,
            actuator_force=zeros,
        )
        self.assertEqual(upright["success"], 1.0)
        self.assertEqual(fallen["success"], 0.0)
        self.assertGreater(upright["reward"], fallen["reward"])

    def test_progress_line_matches_training_bridge_regex(self) -> None:
        line = loco.format_progress_line(
            num_steps=123456,
            reward=42.5,
            success=0.75,
            steps_per_s=10300.0,
            com_z=0.123,
            upright=0.28,
            vx=0.14,
        )
        m = PROGRESS_RE.search(line)
        self.assertIsNotNone(m)
        self.assertEqual(m.group(1), "123456")
        self.assertEqual(m.group(2), "42.50")
        self.assertEqual(m.group(3), "0.750")
        self.assertEqual(m.group(4), "10300")
        self.assertIn("com_z=0.123", line)
        self.assertIn("up=0.280", line)
        self.assertIn("vx=+0.140", line)

    def test_nominal_pose_roles_exist_in_humanoid_meta(self) -> None:
        meta_path = TRAINING_DIR / "mujoco" / "humanoid_meta.json"
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        roles = {a["role"] for a in meta["actuators"]}
        for skill_name in loco.SKILL_PRESETS:
            for r_l, r_r, _val in loco.SKILL_NOMINAL_POSES[skill_name]:
                self.assertIn(r_l, roles, f"Missing {r_l} for {skill_name}")
                self.assertIn(r_r, roles, f"Missing {r_r} for {skill_name}")
            for role, _val in loco.SKILL_NOMINAL_SINGLE_JOINTS[skill_name]:
                self.assertIn(role, roles, f"Missing {role} for {skill_name}")

    def test_proven_mjx_fixes_present_in_source(self) -> None:
        src = (TRAINING_DIR / "train_mjx_locomotion.py").read_text(encoding="utf-8")
        self.assertIn("mjcf.load_model(mj_model)", src)
        self.assertNotIn("mjcf.load(", src)
        self.assertIn("mj_model.opt.iterations = 4", src)
        self.assertIn("mj_model.opt.ls_iterations = 4", src)
        self.assertIn("mj_model.geom_contype[g] = 1", src)
        self.assertIn("mj_model.geom_conaffinity[g] = 2", src)
        self.assertIn("mj_model.geom_contype[g] = 2", src)
        self.assertIn("mj_model.geom_conaffinity[g] = 1", src)
        self.assertIn("**state.metrics", src)
        self.assertIn("**state.info", src)
        self.assertIn('"obs_hist"', src)
        self.assertIn('"feet_air_time"', src)
        self.assertIn('"prev_feet_contact"', src)
        self.assertIn('"flight_time"', src)

    def test_jog_and_run_presets_distinct_and_fast(self) -> None:
        ids = [p.skill_id for p in loco.SKILL_PRESETS.values()]
        self.assertEqual(len(ids), len(set(ids)), "skill_id values must be unique")
        walk = loco.SKILL_PRESETS["walk_rough"]
        jog = loco.SKILL_PRESETS["jog"]
        run = loco.SKILL_PRESETS["run"]
        self.assertGreater(jog.cmd_vx_range[1], walk.cmd_vx_range[1])
        self.assertGreater(run.cmd_vx_range[1], jog.cmd_vx_range[1])
        self.assertGreaterEqual(walk.cmd_target_height_range[0], 0.20)
        self.assertGreaterEqual(jog.cmd_target_height_range[0], 0.20)
        self.assertGreaterEqual(run.cmd_target_height_range[0], 0.20)
        self.assertEqual(walk.air_time_range_s, (0.30, 0.50))
        self.assertEqual(jog.air_time_range_s, (0.25, 0.42))
        self.assertEqual(run.air_time_range_s, (0.25, 0.42))

    def test_dry_run_walk_and_run(self) -> None:
        script = TRAINING_DIR / "train_mjx_locomotion.py"
        for skill_name, expect_flight in (("walk_rough", False), ("run", True)):
            proc = subprocess.run(
                [sys.executable, str(script), "--skill", skill_name, "--preset", "local-3050-8gb", "--dry-run"],
                capture_output=True,
                text=True,
                check=True,
            )
            cfg = json.loads(proc.stdout.split("Dry run complete", 1)[0].strip())
            self.assertEqual(cfg["skill"], skill_name)
            self.assertTrue(cfg["human_like_gait"])
            self.assertIsNotNone(cfg["air_time_range_s"])
            if expect_flight:
                self.assertIsNotNone(cfg["flight_time_target_s"])
            else:
                self.assertIsNone(cfg["flight_time_target_s"])

    def test_air_time_reward_kills_tiny_shuffling(self) -> None:
        shuffle = loco.compute_air_time_reward_py((0.06, 0.0), (1.0, 0.0), (0.30, 0.50))
        good_walk = loco.compute_air_time_reward_py((0.38, 0.0), (1.0, 0.0), (0.30, 0.50))
        too_long = loco.compute_air_time_reward_py((0.80, 0.0), (1.0, 0.0), (0.30, 0.50))
        self.assertEqual(shuffle, 0.0)
        self.assertEqual(good_walk, 1.0)
        self.assertLess(too_long, good_walk)

    def test_stance_knee_straight_reward_math(self) -> None:
        straight = loco.compute_stance_knee_straight_py((0.10, 0.12), (1.0, 1.0), 0.20)
        bent = loco.compute_stance_knee_straight_py((0.75, 0.75), (1.0, 1.0), 0.20)
        # Bent swing leg must not penalize straight stance leg.
        swing_bent = loco.compute_stance_knee_straight_py((0.08, 0.85), (1.0, 0.0), 0.20)
        self.assertAlmostEqual(straight, 1.0, places=6)
        self.assertAlmostEqual(swing_bent, 1.0, places=6)
        self.assertLess(bent, 0.05)

    def test_arm_swing_reward_prefers_counter_phase(self) -> None:
        opp = loco.compute_arm_swing_reward_py((0.40, -0.40), (-0.40, 0.40), gyro_x=0.0)
        same = loco.compute_arm_swing_reward_py((0.40, -0.40), (0.40, -0.40), gyro_x=0.0)
        wobbly = loco.compute_arm_swing_reward_py((0.40, -0.40), (-0.40, 0.40), gyro_x=1.5)
        self.assertAlmostEqual(opp, 1.0, places=6)
        self.assertGreater(opp, same)
        self.assertGreater(opp, wobbly)

    def test_flight_phase_and_crawl_crouch_isolation(self) -> None:
        zeros = [0.0] * loco.ACT_DIM
        run_r = loco.compute_locomotion_reward_py(
            skill=loco.SKILL_PRESETS["run"],
            grav=(0.08, 0.0, -0.996),
            com_z=0.22,
            vx_body=1.0,
            vy_body=0.0,
            vyaw=0.0,
            cmd=(1.0, 0.0, 0.0, 0.22),
            action=zeros,
            prev_action=zeros,
            actuator_force=zeros,
            feet_contact=(0.0, 0.0),
            prev_feet_contact=(0.0, 0.0),
            flight_time_s=0.09,
        )
        self.assertAlmostEqual(run_r["r_flight"], 1.0, places=4)

        for name in ("crawl", "crouch"):
            r = loco.compute_locomotion_reward_py(
                skill=loco.SKILL_PRESETS[name],
                grav=(0.96, 0.0, -0.26) if name == "crawl" else (0.0, 0.0, -1.0),
                com_z=0.12 if name == "crawl" else 0.16,
                vx_body=0.15,
                vy_body=0.0,
                vyaw=0.0,
                cmd=(0.15, 0.0, 0.0, 0.12 if name == "crawl" else 0.16),
                action=zeros,
                prev_action=zeros,
                actuator_force=zeros,
                feet_contact=(0.0, 0.0),
                prev_feet_contact=(1.0, 1.0),
                feet_air_time=(0.35, 0.35),
                flight_time_s=0.08,
            )
            self.assertEqual(r["r_stance_knee"], 0.0)
            self.assertEqual(r["r_air_time"], 0.0)
            self.assertEqual(r["r_clearance"], 0.0)
            self.assertEqual(r["r_arm_swing"], 0.0)
            self.assertEqual(r["r_flight"], 0.0)

    def test_phase1_presets_metadata_and_overrides(self) -> None:
        expected_ids = {
            "fight": 15,
            "military_crawl": 16,
            "walk_slippery": 17,
            "sit": 18,
            "squat_hold": 19,
            "stairs_blind": 20,
        }
        base_terrain = loco.TerrainRandConfig()
        for name, sid in expected_ids.items():
            self.assertIn(name, loco.SKILL_PRESETS)
            self.assertEqual(loco.SKILL_PRESETS[name].skill_id, sid)

        fight = loco.SKILL_PRESETS["fight"]
        self.assertEqual(fight.init_root_z_m, 0.175)
        self.assertEqual(fight.cmd_target_height_range, (0.155, 0.19))
        self.assertNotIn("stance_knee_straight", loco.skill_reward_weight_map(fight))
        fight_t = loco.effective_terrain_for_skill(fight, base_terrain)
        self.assertGreater(fight_t.push_max_vel_m_s, base_terrain.push_max_vel_m_s)

        slip = loco.SKILL_PRESETS["walk_slippery"]
        slip_t = loco.effective_terrain_for_skill(slip, base_terrain)
        self.assertEqual(slip_t.friction_range, (0.15, 0.45))
        self.assertEqual(slip.cmd_vx_range, (-0.20, 0.40))

        sit = loco.SKILL_PRESETS["sit"]
        self.assertEqual(sit.init_root_z_m, 0.12)
        self.assertEqual(sit.cmd_vx_range, (0.0, 0.0))

        squat = loco.SKILL_PRESETS["squat_hold"]
        self.assertEqual(squat.init_root_z_m, 0.155)
        self.assertEqual(squat.cmd_vx_range, (0.0, 0.0))

        stairs = loco.SKILL_PRESETS["stairs_blind"]
        self.assertEqual(stairs.cmd_target_height_range, (0.20, 0.24))
        self.assertEqual(stairs.swing_clearance_target_m, 0.055)
        stairs_w = loco.skill_reward_weight_map(stairs)
        self.assertGreaterEqual(stairs_w["foot_clearance"], 2.0)
        self.assertGreaterEqual(stairs_w["feet_air_time"], 2.0)

    def test_phase1_dry_run_all_six(self) -> None:
        script = TRAINING_DIR / "train_mjx_locomotion.py"
        for name in ("fight", "military_crawl", "walk_slippery", "sit", "squat_hold", "stairs_blind"):
            proc = subprocess.run(
                [sys.executable, str(script), "--skill", name, "--preset", "local-3050-8gb", "--dry-run"],
                capture_output=True,
                text=True,
                check=True,
            )
            cfg = json.loads(proc.stdout.split("Dry run complete", 1)[0].strip())
            self.assertEqual(cfg["skill"], name)
            self.assertEqual(cfg["history_len"], 5)
            self.assertEqual(cfg["stacked_obs_dim"], 380)
            if name == "walk_slippery":
                self.assertEqual(cfg["terrain_rand"]["friction_range"], [0.15, 0.45])

    def test_military_crawl_alternating_motion_and_isolation(self) -> None:
        zeros = [0.0] * loco.ACT_DIM
        mc = loco.SKILL_PRESETS["military_crawl"]
        alt_r = loco.compute_locomotion_reward_py(
            skill=mc,
            grav=(0.99, 0.0, -0.10),
            com_z=0.065,
            vx_body=0.12,
            vy_body=0.0,
            vyaw=0.0,
            cmd=(0.12, 0.0, 0.0, 0.065),
            action=zeros,
            prev_action=zeros,
            actuator_force=zeros,
            shoulder_pitch=(-1.6, -0.9),
            hip_pitch=(-0.8, -0.1),
            feet_contact=(0.0, 0.0),
            flight_time_s=0.08,
        )
        sym_r = loco.compute_locomotion_reward_py(
            skill=mc,
            grav=(0.99, 0.0, -0.10),
            com_z=0.065,
            vx_body=0.12,
            vy_body=0.0,
            vyaw=0.0,
            cmd=(0.12, 0.0, 0.0, 0.065),
            action=zeros,
            prev_action=zeros,
            actuator_force=zeros,
            shoulder_pitch=(-1.2, -1.2),
            hip_pitch=(-0.4, -0.4),
        )
        self.assertEqual(alt_r["success"], 1.0)
        self.assertGreater(alt_r["r_alt_crawl"], sym_r["r_alt_crawl"])
        self.assertEqual(alt_r["r_stance_knee"], 0.0)
        self.assertEqual(alt_r["r_flight"], 0.0)

        for name in ("fight", "sit", "squat_hold"):
            r = loco.compute_locomotion_reward_py(
                skill=loco.SKILL_PRESETS[name],
                grav=(0.0, 0.0, -1.0),
                com_z=loco.SKILL_PRESETS[name].init_root_z_m,
                vx_body=0.0,
                vy_body=0.0,
                vyaw=0.0,
                cmd=(0.0, 0.0, 0.0, loco.SKILL_PRESETS[name].init_root_z_m),
                action=zeros,
                prev_action=zeros,
                actuator_force=zeros,
                feet_contact=(0.0, 0.0),
                flight_time_s=0.08,
            )
            self.assertEqual(r["r_stance_knee"], 0.0)
            self.assertEqual(r["r_air_time"], 0.0)
            self.assertEqual(r["r_flight"], 0.0)


if __name__ == "__main__":
    unittest.main()
