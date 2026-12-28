#!/usr/bin/env python3
"""Zero-dependency loopback HTTP bridge for Rocky Studio's dedicated Train tab.

Runs on the user's Fedora NVIDIA GPU machine (inside the same `.venv` as JAX/MuJoCo)
so Rocky Studio's browser/desktop UI can:
  - Detect NVIDIA GPU model, VRAM, driver, and JAX CUDA status (`GET /health`)
  - Launch/stop `training/train_mjx_standup.py` safely with allow-listed args (`POST /train/start`, `/train/stop`)
  - Poll live parsed progress metrics and bounded console logs (`GET /status`)
  - Run `training/audit_torque.py` and return the structured report (`POST /audit`)

Security invariants:
  - Binds strictly to loopback (`127.0.0.1:7799` by default)
  - Never executes shell strings (`shell=False` with strict allow-list validation)
  - Single concurrent training job (returns HTTP 409 if already running)
  - Adds CORS + Chrome Private Network Access headers for browser loopback access
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import re
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional

REPO_ROOT = Path(__file__).resolve().parent.parent
TRAINING_DIR = REPO_ROOT / "training"
TRAINER_SCRIPT = TRAINING_DIR / "train_mjx_standup.py"
AUDIT_SCRIPT = TRAINING_DIR / "audit_torque.py"
AUDIT_OUT = TRAINING_DIR / "torque_audit_report.json"

sys.path.insert(0, str(TRAINING_DIR))
import train_mjx_standup as trainer_cfg  # noqa: E402

ALLOWED_PRESETS = ["auto", *trainer_cfg.PRESETS.keys()]
ALLOWED_STAGES = ["supine", "mixed"]
MAX_LOG_LINES = 200
MAX_METRIC_POINTS = 240

PROGRESS_RE = re.compile(
    r"step=\s*(\d+)\s*\|\s*reward=\s*([+-]?\d+(?:\.\d+)?|nan)\s*\|\s*success=\s*([+-]?\d+(?:\.\d+)?|nan)(?:\s*\|\s*(\d+(?:\.\d+)?)\s*steps/s)?",
    re.IGNORECASE,
)


def probe_jax_status() -> Dict[str, Any]:
    """Quickly inspect whether JAX is installed and sees CUDA without crashing the server."""
    try:
        proc = subprocess.run(
            [
                sys.executable,
                "-c",
                "import json, jax; print(json.dumps({'version': jax.__version__, 'backend': jax.default_backend(), 'devices': [str(d) for d in jax.devices()]}))",
            ],
            capture_output=True,
            text=True,
            timeout=15,
            check=False,
        )
        if proc.returncode == 0:
            lines = [ln.strip() for ln in proc.stdout.splitlines() if ln.strip()]
            if lines:
                info = json.loads(lines[-1])
                info["installed"] = True
                return info
    except (OSError, subprocess.SubprocessError, json.JSONDecodeError):
        pass
    return {"installed": False, "backend": None, "version": None, "devices": []}


class BridgeState:
    def __init__(self, check_jax_on_boot: bool = True) -> None:
        self._lock = threading.Lock()
        self.os_name, self.is_fedora = trainer_cfg.detect_os_summary()
        self.gpu = trainer_cfg.detect_nvidia_gpu()
        self.recommended_preset = trainer_cfg.auto_select_preset_name(self.gpu)
        self.jax_info = (
            probe_jax_status()
            if check_jax_on_boot
            else {"installed": False, "backend": None, "version": None, "devices": []}
        )

        self.job_state: str = "idle"  # idle | running | succeeded | failed | stopped
        self.active_config: Optional[Dict[str, Any]] = None
        self.started_at: Optional[float] = None
        self.finished_at: Optional[float] = None
        self.exit_code: Optional[int] = None
        self.error_message: Optional[str] = None
        self.proc: Optional[subprocess.Popen[str]] = None
        self.stop_requested: bool = False
        self.logs: Deque[str] = deque(maxlen=MAX_LOG_LINES)
        self.metrics: Deque[Dict[str, Any]] = deque(maxlen=MAX_METRIC_POINTS)
        self.audit_report: Optional[Dict[str, Any]] = self._load_existing_audit()
        self.audit_running: bool = False

    def _load_existing_audit(self) -> Optional[Dict[str, Any]]:
        if AUDIT_OUT.exists():
            try:
                return json.loads(AUDIT_OUT.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                return None
        return None

    def health_payload(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "ok": True,
                "service": "rocky-training-bridge",
                "python": platform.python_version(),
                "os": self.os_name,
                "is_fedora": self.is_fedora,
                "gpu": (
                    {
                        "name": self.gpu.name,
                        "vram_mb": self.gpu.vram_mb,
                        "driver_version": self.gpu.driver_version,
                    }
                    if self.gpu is not None
                    else None
                ),
                "recommended_preset": self.recommended_preset,
                "jax": self.jax_info,
                "job_state": self.job_state,
                "audit_running": self.audit_running,
                "allowed_presets": ALLOWED_PRESETS,
                "allowed_stages": ALLOWED_STAGES,
            }

    def status_payload(self) -> Dict[str, Any]:
        with self._lock:
            elapsed = 0.0
            if self.started_at is not None:
                end = self.finished_at if self.finished_at is not None else time.monotonic()
                elapsed = max(0.0, end - self.started_at)
            return {
                "job_state": self.job_state,
                "active_config": self.active_config,
                "elapsed_s": round(elapsed, 2),
                "exit_code": self.exit_code,
                "error_message": self.error_message,
                "metrics": list(self.metrics),
                "logs": list(self.logs),
                "audit_running": self.audit_running,
                "audit_report": self.audit_report,
            }

    def start_training(self, raw: Dict[str, Any]) -> tuple[int, Dict[str, Any]]:
        preset = str(raw.get("preset", "auto"))
        if preset not in ALLOWED_PRESETS:
            return 400, {"error": f"Invalid preset '{preset}'. Allowed: {ALLOWED_PRESETS}"}
        stage = str(raw.get("stage", "supine"))
        if stage not in ALLOWED_STAGES:
            return 400, {"error": f"Invalid stage '{stage}'. Allowed: {ALLOWED_STAGES}"}

        try:
            torque_nm = float(raw.get("torque_nm", 0.90))
            timesteps = int(raw.get("timesteps", 0))
            seed = int(raw.get("seed", 42))
        except (TypeError, ValueError):
            return 400, {"error": "torque_nm, timesteps, and seed must be numeric."}

        if not (0.05 <= torque_nm <= 5.0):
            return 400, {"error": "torque_nm must be in [0.05, 5.0]."}
        if timesteps != 0 and not (100 <= timesteps <= 100_000_000):
            return 400, {"error": "timesteps must be 0 (preset default) or in [100, 100_000_000]."}
        if not (0 <= seed <= 2_147_483_647):
            return 400, {"error": "seed must be in [0, 2147483647]."}
        no_dr = bool(raw.get("no_dr", False))
        dry_run = bool(raw.get("dry_run", False))

        resolved = trainer_cfg.resolve_preset(preset, self.gpu)
        effective_steps = (
            timesteps
            if timesteps > 0
            else (resolved.default_timesteps_supine if stage == "supine" else resolved.default_timesteps_mixed)
        )
        out_path = trainer_cfg.default_checkpoint_path(resolved, stage)

        cmd = [
            sys.executable,
            "-u",
            str(TRAINER_SCRIPT),
            "--preset",
            preset,
            "--stage",
            stage,
            "--torque-nm",
            f"{torque_nm:.3f}",
            "--timesteps",
            str(effective_steps),
            "--seed",
            str(seed),
            "--out",
            str(out_path),
        ]
        if no_dr:
            cmd.append("--no-dr")
        if dry_run:
            cmd.append("--dry-run")

        with self._lock:
            if self.job_state == "running" and self.proc is not None and self.proc.poll() is None:
                return 409, {"error": "A training job is already running. Stop it first."}
            self.logs.clear()
            self.metrics.clear()
            self.stop_requested = False
            self.exit_code = None
            self.error_message = None
            self.started_at = time.monotonic()
            self.finished_at = None
            self.job_state = "running"
            self.active_config = {
                "preset": resolved.name,
                "requested_preset": preset,
                "scope": resolved.scope,
                "stage": stage,
                "torque_nm": torque_nm,
                "timesteps": effective_steps,
                "seed": seed,
                "no_dr": no_dr,
                "dry_run": dry_run,
                "out_path": str(out_path),
            }
            env = os.environ.copy()
            env["PYTHONUNBUFFERED"] = "1"
            try:
                self.proc = subprocess.Popen(
                    cmd,
                    cwd=str(REPO_ROOT),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    env=env,
                    shell=False,
                )
            except OSError as exc:
                self.job_state = "failed"
                self.finished_at = time.monotonic()
                self.error_message = f"Failed to launch trainer: {exc}"
                return 500, {"error": self.error_message}

        t = threading.Thread(target=self._watch_training_proc, args=(self.proc,), daemon=True)
        t.start()
        return 202, {"ok": True, "active_config": self.active_config}

    def _watch_training_proc(self, proc: subprocess.Popen[str]) -> None:
        assert proc.stdout is not None
        for raw_line in proc.stdout:
            line = raw_line.rstrip("\r\n")
            with self._lock:
                self.logs.append(line)
                m = PROGRESS_RE.search(line)
                if m is not None:
                    elapsed = max(0.0, time.monotonic() - (self.started_at or time.monotonic()))
                    step = int(m.group(1))
                    reward = float(m.group(2)) if m.group(2).lower() != "nan" else 0.0
                    success = float(m.group(3)) if m.group(3).lower() != "nan" else 0.0
                    sps = float(m.group(4)) if m.group(4) is not None else 0.0
                    self.metrics.append(
                        {
                            "step": step,
                            "reward": reward,
                            "success": success,
                            "steps_per_sec": sps,
                            "elapsed_s": round(elapsed, 2),
                        }
                    )
        code = proc.wait()
        with self._lock:
            self.exit_code = code
            self.finished_at = time.monotonic()
            if self.stop_requested:
                self.job_state = "stopped"
            elif code == 0:
                self.job_state = "succeeded"
            else:
                self.job_state = "failed"
                tail = self.logs[-1] if self.logs else f"Exited with status {code}"
                self.error_message = tail
            self.proc = None

    def stop_training(self) -> tuple[int, Dict[str, Any]]:
        with self._lock:
            proc = self.proc
            if proc is None or proc.poll() is not None:
                return 200, {"ok": True, "job_state": self.job_state}
            self.stop_requested = True
            self.logs.append("[bridge] Stop requested — sending SIGINT...")

        try:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            with self._lock:
                self.logs.append("[bridge] Process did not exit — sending SIGTERM...")
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()
        except OSError:
            pass
        return 200, {"ok": True, "job_state": "stopped"}

    def run_audit(self, analytic_only: bool = False) -> tuple[int, Dict[str, Any]]:
        with self._lock:
            if self.audit_running:
                return 409, {"error": "Torque audit is already running."}
            self.audit_running = True
        try:
            cmd = [sys.executable, str(AUDIT_SCRIPT)]
            if analytic_only:
                cmd.append("--analytic")
            proc = subprocess.run(
                cmd,
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                timeout=120,
                check=False,
                shell=False,
            )
            if proc.returncode != 0:
                return 500, {"error": (proc.stderr or proc.stdout).strip()[:400]}
            report = json.loads(AUDIT_OUT.read_text(encoding="utf-8"))
            with self._lock:
                self.audit_report = report
            return 200, {"ok": True, "report": report}
        except (OSError, subprocess.SubprocessError, json.JSONDecodeError) as exc:
            return 500, {"error": f"Torque audit failed: {exc}"}
        finally:
            with self._lock:
                self.audit_running = False


def make_handler(state: BridgeState):
    class TrainingBridgeHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_cors(self) -> None:
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Private-Network", "true")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")

        def _send_json(self, code: int, payload: Dict[str, Any]) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self._send_cors()
            self.end_headers()
            self.wfile.write(body)

        def _read_json(self) -> Dict[str, Any]:
            length_str = self.headers.get("Content-Length", "0")
            try:
                length = max(0, min(65536, int(length_str)))
            except ValueError:
                return {}
            if length == 0:
                return {}
            raw = self.rfile.read(length)
            try:
                data = json.loads(raw.decode("utf-8"))
                return data if isinstance(data, dict) else {}
            except (UnicodeDecodeError, json.JSONDecodeError):
                return {}

        def do_OPTIONS(self) -> None:  # noqa: N802
            self.send_response(204)
            self._send_cors()
            self.end_headers()

        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path == "/health":
                self._send_json(200, state.health_payload())
            elif path == "/status":
                self._send_json(200, state.status_payload())
            else:
                self._send_json(404, {"error": f"Unknown endpoint '{path}'"})

        def do_POST(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            body = self._read_json()
            if path == "/train/start":
                code, payload = state.start_training(body)
                self._send_json(code, payload)
            elif path == "/train/stop":
                code, payload = state.stop_training()
                self._send_json(code, payload)
            elif path == "/audit":
                analytic = bool(body.get("analytic", False))
                code, payload = state.run_audit(analytic_only=analytic)
                self._send_json(code, payload)
            else:
                self._send_json(404, {"error": f"Unknown endpoint '{path}'"})

    return TrainingBridgeHandler


def main() -> None:
    parser = argparse.ArgumentParser(description="Loopback HTTP bridge for Rocky Studio's Train tab")
    parser.add_argument("--host", default="127.0.0.1", help="Loopback bind address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=7799, help="HTTP port (default: 7799)")
    parser.add_argument("--skip-jax-probe", action="store_true")
    args = parser.parse_args()

    state = BridgeState(check_jax_on_boot=not args.skip_jax_probe)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(state))
    gpu_desc = f"{state.gpu.name} ({state.gpu.vram_mb} MB)" if state.gpu else "CPU only"
    print(f"Rocky Training Bridge listening on http://{args.host}:{args.port}")
    print(f"  OS: {state.os_name} | GPU: {gpu_desc} | Recommended: {state.recommended_preset}")
    print("  Press Ctrl+C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        state.stop_training()
        server.shutdown()


if __name__ == "__main__":
    main()
