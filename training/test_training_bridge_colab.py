#!/usr/bin/env python3
"""Unit tests for the google-colab-cli backend in training/training_bridge.py.

All subprocess invocations are mocked — no network or live Colab session calls.
"""

from __future__ import annotations

import io
import json
import subprocess
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest import mock
from urllib.error import HTTPError
from urllib.request import Request, urlopen

TRAINING_DIR = Path(__file__).resolve().parent
if str(TRAINING_DIR) not in sys.path:
    sys.path.insert(0, str(TRAINING_DIR))

import training_bridge as tb  # noqa: E402


class FakeProc:
    """Minimal fake Popen supporting stdout iteration, poll(), wait(), send_signal()."""

    def __init__(self, lines: list[str], returncode: int = 0) -> None:
        self.stdout = io.StringIO("\n".join(lines) + ("\n" if lines else ""))
        self._rc = returncode
        self._done = threading.Event()
        self.signals: list[int] = []

    def poll(self):
        return self._rc if self._done.is_set() else None

    def wait(self, timeout: float | None = None) -> int:
        self._done.set()
        return self._rc

    def send_signal(self, sig: int) -> None:
        self.signals.append(sig)
        self._done.set()

    def terminate(self) -> None:
        self._done.set()

    def kill(self) -> None:
        self._done.set()


class ValidationTests(unittest.TestCase):
    def test_validate_backend(self) -> None:
        self.assertTrue(tb.validate_backend("local"))
        self.assertTrue(tb.validate_backend("colab"))
        self.assertFalse(tb.validate_backend("docker"))
        self.assertFalse(tb.validate_backend(""))

    def test_validate_session_name(self) -> None:
        self.assertTrue(tb.validate_session_name("rocky-train"))
        self.assertTrue(tb.validate_session_name("train_01"))
        self.assertFalse(tb.validate_session_name("bad;rm -rf /"))
        self.assertFalse(tb.validate_session_name("has space"))
        self.assertFalse(tb.validate_session_name(""))
        self.assertFalse(tb.validate_session_name("a" * 65))

    def test_validate_endpoint_id(self) -> None:
        self.assertTrue(tb.validate_endpoint_id("gpu-t4-s-abc123_XYZ"))
        self.assertTrue(tb.validate_endpoint_id("a" * 96))
        self.assertFalse(tb.validate_endpoint_id("a" * 97))
        self.assertFalse(tb.validate_endpoint_id("bad$(id)"))

    def test_validate_accelerator(self) -> None:
        for accel in ("T4", "L4", "G4", "H100", "A100", "t4"):
            self.assertTrue(tb.validate_accelerator(accel))
        self.assertFalse(tb.validate_accelerator("RTX3050"))
        self.assertFalse(tb.validate_accelerator("T4;echo"))

    def test_validate_trainer_and_skill(self) -> None:
        self.assertTrue(tb.validate_trainer("standup"))
        self.assertTrue(tb.validate_trainer("locomotion"))
        self.assertFalse(tb.validate_trainer("unknown"))
        self.assertIn("crawl", tb.ALLOWED_STAGES)
        for skill in ("lying_to_crawl", "crawl", "walk_rough", "military_crawl", "fight", "walk_slippery"):
            self.assertTrue(tb.validate_skill(skill), msg=f"Expected skill '{skill}' to be allowed")
        self.assertFalse(tb.validate_skill("walk_rough;rm -rf /"))
        self.assertFalse(tb.validate_skill("nonexistent_skill"))


class ParsingTests(unittest.TestCase):
    def test_parse_colab_whoami(self) -> None:
        ok, email = tb.parse_colab_whoami("Email: alice@example.com\nScopes: drive\n")
        self.assertTrue(ok)
        self.assertEqual(email, "alice@example.com")

        ok, email = tb.parse_colab_whoami("Not logged in")
        self.assertFalse(ok)
        self.assertIsNone(email)

    def test_parse_colab_sessions_named_and_orphaned(self) -> None:
        sample = "\n".join(
            [
                "Name          Endpoint         Hardware  Variant",
                "rocky-train   gpu-t4-s-12345   T4   GPU",
                "[?]           gpu-t4-s-99999   T4   GPU",
                "│ [backup] gpu-a100-s-555 A100 GPU │",
            ]
        )
        sessions = tb.parse_colab_sessions(sample)
        self.assertEqual(len(sessions), 3)

        self.assertEqual(sessions[0]["name"], "rocky-train")
        self.assertEqual(sessions[0]["endpoint"], "gpu-t4-s-12345")
        self.assertEqual(sessions[0]["hardware"], "T4")
        self.assertEqual(sessions[0]["variant"], "GPU")
        self.assertFalse(sessions[0]["orphaned"])

        self.assertIsNone(sessions[1]["name"])
        self.assertEqual(sessions[1]["endpoint"], "gpu-t4-s-99999")
        self.assertTrue(sessions[1]["orphaned"])

        self.assertEqual(sessions[2]["name"], "backup")
        self.assertEqual(sessions[2]["hardware"], "A100")
        self.assertFalse(sessions[2]["orphaned"])

    def test_parse_colab_usage(self) -> None:
        sample = "Balance: 42.50 compute units\nUsage rate: 1.32/hr\nActive assignments: 1\n"
        usage = tb.parse_colab_usage(sample)
        self.assertIsNotNone(usage)
        assert usage is not None
        self.assertAlmostEqual(usage["balance"], 42.50)
        self.assertAlmostEqual(usage["rate_per_hr"], 1.32)
        self.assertEqual(usage["active_assignments"], 1)

        self.assertIsNone(tb.parse_colab_usage(""))

    def test_parse_progress_line_standup_and_locomotion(self) -> None:
        legacy = tb.parse_progress_line("step=  1024 | reward=  42.5 | success=0.35 |  1234.0 steps/s", elapsed_s=1.234)
        self.assertIsNotNone(legacy)
        assert legacy is not None
        self.assertEqual(legacy["step"], 1024)
        self.assertAlmostEqual(legacy["reward"], 42.5)
        self.assertAlmostEqual(legacy["success"], 0.35)
        self.assertAlmostEqual(legacy["steps_per_sec"], 1234.0)
        self.assertAlmostEqual(legacy["elapsed_s"], 1.23)
        self.assertNotIn("com_z", legacy)
        self.assertNotIn("upright", legacy)
        self.assertNotIn("vx", legacy)

        standup = tb.parse_progress_line(
            "step=  409600 | reward=  180.25 | success=0.812 |    15200 steps/s | com_z=0.198 | up=0.941"
        )
        assert standup is not None
        self.assertAlmostEqual(standup["com_z"], 0.198)
        self.assertAlmostEqual(standup["upright"], 0.941)
        self.assertNotIn("vx", standup)

        loco = tb.parse_progress_line(
            "step=   2048 | reward=   55.10 | success=0.625 |     9800 steps/s | com_z=0.132 | up=0.880 | vx=+0.175"
        )
        assert loco is not None
        self.assertEqual(loco["step"], 2048)
        self.assertAlmostEqual(loco["com_z"], 0.132)
        self.assertAlmostEqual(loco["upright"], 0.880)
        self.assertAlmostEqual(loco["vx"], 0.175)

        with_nan = tb.parse_progress_line(
            "step=   100 | reward=     nan | success=nan |      100 steps/s | com_z=nan | up=0.500 | vx=-0.050"
        )
        assert with_nan is not None
        self.assertEqual(with_nan["reward"], 0.0)
        self.assertEqual(with_nan["success"], 0.0)
        self.assertNotIn("com_z", with_nan)
        self.assertAlmostEqual(with_nan["upright"], 0.500)
        self.assertAlmostEqual(with_nan["vx"], -0.050)


class ScriptAndProbeTests(unittest.TestCase):
    def test_build_colab_exec_script(self) -> None:
        script = tb.build_colab_exec_script(
            preset="cloud-t4",
            stage="supine",
            torque_nm=0.90,
            timesteps=1024,
            seed=7,
            no_dr=True,
            dry_run=True,
            remote_out_path="/content/RockyControl/training/checkpoints/cloud/rocky_standup_stage_a.pkl",
        )
        self.assertIn("PYTHONUNBUFFERED", script)
        self.assertIn("https://github.com/bareFOC/RockyControl.git", script)
        self.assertIn("train_mjx_standup.py", script)
        self.assertIn("--preset", script)
        self.assertIn("cloud-t4", script)
        self.assertIn("--no-dr", script)
        self.assertIn("--dry-run", script)
        self.assertIn("rocky_standup_stage_a.pkl", script)

    def test_build_colab_exec_script_locomotion(self) -> None:
        script = tb.build_colab_exec_script(
            trainer="locomotion",
            skill="lying_to_crawl",
            preset="cloud-t4",
            stage="supine",
            torque_nm=0.40,
            timesteps=4096,
            seed=11,
            no_dr=False,
            dry_run=True,
            episode_len=500,
            remote_out_path="/content/RockyControl/training/checkpoints/cloud/rocky_loco_lying_to_crawl_cloud-t4.pkl",
        )
        self.assertIn("train_mjx_locomotion.py", script)
        self.assertIn("--skill", script)
        self.assertIn("lying_to_crawl", script)
        self.assertIn("--episode-len", script)
        self.assertIn("500", script)
        self.assertIn("rocky_loco_lying_to_crawl_cloud-t4.pkl", script)

        with self.assertRaises(ValueError):
            tb.build_colab_exec_script(
                trainer="locomotion",
                skill="bad_skill",
                preset="cloud-t4",
                stage="supine",
                torque_nm=0.40,
                timesteps=1024,
                seed=1,
                no_dr=False,
                dry_run=True,
                remote_out_path="/tmp/out.pkl",
            )

    def test_probe_colab_status_unauthenticated(self) -> None:
        who_fail = subprocess.CompletedProcess(
            args=["colab", "whoami"],
            returncode=1,
            stdout="",
            stderr="No cached credentials",
        )
        with mock.patch("training_bridge.subprocess.run", return_value=who_fail) as mrun:
            status = tb.probe_colab_status(colab_bin="/usr/bin/colab")
            self.assertTrue(status["available"])
            self.assertFalse(status["authenticated"])
            self.assertIn("colab whoami", status["error"])
            kwargs = mrun.call_args.kwargs
            self.assertEqual(kwargs.get("stdin"), subprocess.DEVNULL)
            self.assertFalse(kwargs.get("shell", True))

    def test_probe_colab_status_missing_binary(self) -> None:
        with mock.patch("training_bridge.find_colab_binary", return_value=None):
            status = tb.probe_colab_status()
            self.assertFalse(status["available"])
            self.assertFalse(status["authenticated"])


class BridgeStateAndHttpTests(unittest.TestCase):
    def _make_state(self) -> tb.BridgeState:
        return tb.BridgeState(check_jax_on_boot=False, default_backend="local")

    def test_colab_session_new_adopts_orphan_on_412(self) -> None:
        state = self._make_state()
        fail_412 = subprocess.CompletedProcess(
            args=["colab", "new"],
            returncode=1,
            stdout="",
            stderr="HTTP 412 Precondition Failed",
        )
        with (
            mock.patch("training_bridge.find_colab_binary", return_value="/usr/bin/colab"),
            mock.patch("training_bridge.subprocess.run", return_value=fail_412) as mrun,
            mock.patch("training_bridge._adopt_orphan_assignment", return_value=(True, "gpu-t4-s-abc")),
            mock.patch(
                "training_bridge.probe_colab_status",
                return_value={
                    "available": True,
                    "authenticated": True,
                    "auth_email": "alice@example.com",
                    "sessions": [
                        {
                            "name": "rocky-train",
                            "endpoint": "gpu-t4-s-abc",
                            "hardware": "T4",
                            "variant": "GPU",
                            "orphaned": False,
                        }
                    ],
                    "usage": None,
                    "allowed_accelerators": tb.ALLOWED_ACCELERATORS,
                    "default_session": "rocky-train",
                    "error": None,
                },
            ),
        ):
            code, payload = state.colab_session_new({"session": "rocky-train", "gpu": "T4"})
            self.assertEqual(code, 200)
            self.assertTrue(payload["adopted"])
            self.assertEqual(payload["session"], "rocky-train")
            self.assertEqual(mrun.call_args.kwargs["env"]["COLAB_CLI_REQUEST_TIMEOUT"], "300")
            self.assertFalse(mrun.call_args.kwargs["shell"])

    def test_colab_session_new_rejects_bad_inputs(self) -> None:
        state = self._make_state()
        code, _ = state.colab_session_new({"session": "bad;name", "gpu": "T4"})
        self.assertEqual(code, 400)
        code, _ = state.colab_session_new({"session": "rocky-train", "gpu": "V100"})
        self.assertEqual(code, 400)

    def test_colab_session_stop(self) -> None:
        state = self._make_state()
        ok = subprocess.CompletedProcess(args=["colab", "stop"], returncode=0, stdout="stopped", stderr="")
        with (
            mock.patch("training_bridge.find_colab_binary", return_value="/usr/bin/colab"),
            mock.patch("training_bridge.subprocess.run", return_value=ok) as mrun,
            mock.patch(
                "training_bridge.probe_colab_status",
                return_value={
                    "available": True,
                    "authenticated": True,
                    "auth_email": "alice@example.com",
                    "sessions": [],
                    "usage": None,
                    "allowed_accelerators": tb.ALLOWED_ACCELERATORS,
                    "default_session": "rocky-train",
                    "error": None,
                },
            ),
        ):
            code, payload = state.colab_session_stop({"endpoint": "gpu-t4-s-99999"})
            self.assertEqual(code, 200)
            self.assertEqual(payload["stopped"], "gpu-t4-s-99999")
            self.assertEqual(mrun.call_args.args[0], ["/usr/bin/colab", "stop", "-s", "gpu-t4-s-99999"])
            self.assertFalse(mrun.call_args.kwargs["shell"])

    def test_colab_training_streams_metrics_and_downloads(self) -> None:
        state = self._make_state()
        fake = FakeProc(
            [
                "[colab] Launching...",
                "step=  1024 | reward=  42.5 | success=0.35 |  1234.0 steps/s",
                "step=  2048 | reward=  88.0 | success=0.75 |  2400.0 steps/s",
            ],
            returncode=0,
        )
        dl_ok = subprocess.CompletedProcess(args=["colab", "download"], returncode=0, stdout="", stderr="")
        with (
            mock.patch("training_bridge.find_colab_binary", return_value="/usr/bin/colab"),
            mock.patch("training_bridge.subprocess.Popen", return_value=fake) as mpopen,
            mock.patch("training_bridge.subprocess.run", return_value=dl_ok) as mrun,
        ):
            code, payload = state.start_training(
                {
                    "backend": "colab",
                    "session": "rocky-train",
                    "accelerator": "T4",
                    "preset": "auto",
                    "stage": "supine",
                    "timesteps": 2048,
                }
            )
            self.assertEqual(code, 202)
            self.assertEqual(payload["active_config"]["backend"], "colab")
            self.assertEqual(payload["active_config"]["preset"], "cloud-t4")
            self.assertFalse(mpopen.call_args.kwargs["shell"])

            # Wait for watcher thread to finish parsing & downloading.
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                st = state.status_payload()
                if st["job_state"] == "succeeded" and st["active_config"]["downloaded_path"]:
                    break
                time.sleep(0.02)

            st = state.status_payload()
            self.assertEqual(st["job_state"], "succeeded")
            self.assertEqual(len(st["metrics"]), 2)
            self.assertEqual(st["metrics"][1]["step"], 2048)
            self.assertAlmostEqual(st["metrics"][1]["reward"], 88.0)
            self.assertAlmostEqual(st["metrics"][1]["success"], 0.75)
            self.assertIsNotNone(st["active_config"]["downloaded_path"])
            self.assertEqual(mrun.call_args.args[0][0:3], ["/usr/bin/colab", "download", "-s"])

    def test_stop_colab_training_restarts_kernel(self) -> None:
        state = self._make_state()
        fake = FakeProc(["step= 100 | reward= 1.0 | success=0.1 | 500 steps/s"], returncode=0)
        state.proc = fake  # type: ignore[assignment]
        state.job_state = "running"
        state.active_backend = "colab"
        state.active_colab_session = "rocky-train"

        restart_ok = subprocess.CompletedProcess(
            args=["colab", "restart-kernel"], returncode=0, stdout="", stderr=""
        )
        with (
            mock.patch("training_bridge.find_colab_binary", return_value="/usr/bin/colab"),
            mock.patch("training_bridge.subprocess.run", return_value=restart_ok) as mrun,
        ):
            code, payload = state.stop_training()
            self.assertEqual(code, 200)
            self.assertEqual(payload["job_state"], "stopped")
            self.assertEqual(
                mrun.call_args.args[0],
                ["/usr/bin/colab", "restart-kernel", "-s", "rocky-train"],
            )
            self.assertFalse(mrun.call_args.kwargs["shell"])

    def test_http_handler_validation_and_409(self) -> None:
        state = self._make_state()
        server = tb.ThreadingHTTPServer(("127.0.0.1", 0), tb.make_handler(state))
        port = server.server_address[1]
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with mock.patch(
                "training_bridge.probe_colab_status",
                return_value={
                    "available": False,
                    "authenticated": False,
                    "auth_email": None,
                    "sessions": [],
                    "usage": None,
                    "allowed_accelerators": tb.ALLOWED_ACCELERATORS,
                    "default_session": "rocky-train",
                    "error": "colab CLI not found on PATH.",
                },
            ):
                with urlopen(f"http://127.0.0.1:{port}/health", timeout=5) as resp:
                    self.assertEqual(resp.status, 200)
                    data = json.loads(resp.read().decode("utf-8"))
                    self.assertTrue(data["ok"])
                    self.assertIn("colab", data)
                    self.assertFalse(data["colab"]["available"])
                    self.assertIn("crawl", data["allowed_stages"])
                    self.assertEqual(data["allowed_trainers"], ["standup", "locomotion"])
                    self.assertIn("lying_to_crawl", data["allowed_skills"])

            def post_json(path: str, body: dict) -> tuple[int, dict]:
                req = Request(
                    f"http://127.0.0.1:{port}{path}",
                    data=json.dumps(body).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                try:
                    with urlopen(req, timeout=5) as resp:
                        return resp.status, json.loads(resp.read().decode("utf-8"))
                except HTTPError as err:
                    try:
                        return err.code, json.loads(err.read().decode("utf-8"))
                    finally:
                        err.close()

            code, _ = post_json("/train/start", {"backend": "invalid"})
            self.assertEqual(code, 400)

            code, _ = post_json("/colab/session/new", {"session": "bad name", "gpu": "T4"})
            self.assertEqual(code, 400)

            code, _ = post_json("/colab/session/new", {"session": "ok-name", "gpu": "BAD"})
            self.assertEqual(code, 400)

            # Simulate an active running job -> HTTP 409.
            active_proc = FakeProc([], returncode=0)
            state.job_state = "running"
            state.proc = active_proc  # type: ignore[assignment]
            code, _ = post_json("/train/start", {"backend": "local"})
            self.assertEqual(code, 409)
        finally:
            server.shutdown()
            server.server_close()

    def test_local_standup_crawl_stage_and_backward_compat(self) -> None:
        state = self._make_state()
        fake = FakeProc(
            ["step=   512 | reward=  12.00 | success=0.250 |    400 steps/s | com_z=0.115 | up=0.720"],
            returncode=0,
        )
        with mock.patch("training_bridge.subprocess.Popen", return_value=fake) as mpopen:
            code, payload = state.start_training(
                {
                    "backend": "local",
                    "preset": "cpu-smoke",
                    "stage": "crawl",
                    "timesteps": 512,
                    "dry_run": True,
                }
            )
            self.assertEqual(code, 202)
            self.assertEqual(payload["active_config"]["trainer"], "standup")
            self.assertIsNone(payload["active_config"]["skill"])
            self.assertEqual(payload["active_config"]["stage"], "crawl")
            cmd = mpopen.call_args.args[0]
            self.assertIn(str(tb.TRAINER_SCRIPT), cmd)
            self.assertIn("--stage", cmd)
            self.assertIn("crawl", cmd)
            self.assertFalse(mpopen.call_args.kwargs["shell"])

            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                if state.status_payload()["job_state"] == "succeeded":
                    break
                time.sleep(0.02)
            st = state.status_payload()
            self.assertEqual(st["job_state"], "succeeded")
            self.assertEqual(len(st["metrics"]), 1)
            self.assertAlmostEqual(st["metrics"][0]["com_z"], 0.115)
            self.assertAlmostEqual(st["metrics"][0]["upright"], 0.720)

    def test_local_locomotion_launch_and_validation(self) -> None:
        state = self._make_state()
        # Reject unknown trainer, unknown skill, skill with standup, bad episode_len
        code, _ = state.start_training({"backend": "local", "trainer": "bogus"})
        self.assertEqual(code, 400)
        code, _ = state.start_training({"backend": "local", "trainer": "locomotion", "skill": "teleport"})
        self.assertEqual(code, 400)
        code, _ = state.start_training({"backend": "local", "trainer": "standup", "skill": "crawl"})
        self.assertEqual(code, 400)
        code, _ = state.start_training({"backend": "local", "trainer": "locomotion", "skill": "crawl", "episode_len": 5})
        self.assertEqual(code, 400)

        fake = FakeProc(
            ["step=  1024 | reward=  34.50 | success=0.500 |   1500 steps/s | com_z=0.125 | up=0.810 | vx=+0.110"],
            returncode=0,
        )
        with mock.patch("training_bridge.subprocess.Popen", return_value=fake) as mpopen:
            # Omit `trainer` — should infer locomotion from `skill`.
            code, payload = state.start_training(
                {
                    "backend": "local",
                    "preset": "cpu-smoke",
                    "skill": "lying_to_crawl",
                    "timesteps": 1024,
                    "episode_len": 500,
                    "dry_run": True,
                }
            )
            self.assertEqual(code, 202)
            cfg = payload["active_config"]
            self.assertEqual(cfg["trainer"], "locomotion")
            self.assertEqual(cfg["skill"], "lying_to_crawl")
            self.assertEqual(cfg["stage"], "lying_to_crawl")
            self.assertEqual(cfg["episode_len"], 500)
            cmd = mpopen.call_args.args[0]
            self.assertIn(str(tb.LOCO_TRAINER_SCRIPT), cmd)
            self.assertIn("--skill", cmd)
            self.assertIn("lying_to_crawl", cmd)
            self.assertIn("--episode-len", cmd)
            self.assertIn("500", cmd)
            self.assertNotIn("--stage", cmd)
            self.assertFalse(mpopen.call_args.kwargs["shell"])

            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                if state.status_payload()["job_state"] == "succeeded":
                    break
                time.sleep(0.02)
            st = state.status_payload()
            self.assertEqual(st["job_state"], "succeeded")
            self.assertEqual(len(st["metrics"]), 1)
            self.assertAlmostEqual(st["metrics"][0]["com_z"], 0.125)
            self.assertAlmostEqual(st["metrics"][0]["upright"], 0.810)
            self.assertAlmostEqual(st["metrics"][0]["vx"], 0.110)


if __name__ == "__main__":
    unittest.main()
