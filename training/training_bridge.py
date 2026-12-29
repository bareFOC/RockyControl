#!/usr/bin/env python3
"""Zero-dependency loopback HTTP bridge for Rocky Studio's dedicated Train tab.

Runs on the user's Fedora NVIDIA GPU machine (inside the same `.venv` as JAX/MuJoCo)
so Rocky Studio's browser/desktop UI can:
  - Detect NVIDIA GPU model, VRAM, driver, JAX CUDA status, and non-interactive
    `google-colab-cli` session/usage status (`GET /health`)
  - Launch/stop `training/train_mjx_standup.py` or `training/train_mjx_locomotion.py`
    safely with allow-listed args on either the `local` or `colab` backend
    (`POST /train/start`, `/train/stop`)
  - Manage named Google Colab GPU sessions (`POST /colab/session/new`, `/colab/session/stop`)
  - Poll live parsed progress metrics and bounded console logs (`GET /status`)
  - Run `training/audit_torque.py` and return the structured report (`POST /audit`)

Security invariants:
  - Binds strictly to loopback (`127.0.0.1:7799` by default)
  - Never executes shell strings (`shell=False` with strict allow-list validation)
  - Single concurrent training job (returns HTTP 409 if already running)
  - Never triggers interactive OAuth2 prompts inside the HTTP server
  - Adds CORS + Chrome Private Network Access headers for browser loopback access
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
TRAINING_DIR = REPO_ROOT / "training"
TRAINER_SCRIPT = TRAINING_DIR / "train_mjx_standup.py"
LOCO_TRAINER_SCRIPT = TRAINING_DIR / "train_mjx_locomotion.py"
AUDIT_SCRIPT = TRAINING_DIR / "audit_torque.py"
AUDIT_OUT = TRAINING_DIR / "torque_audit_report.json"

sys.path.insert(0, str(TRAINING_DIR))
import train_mjx_standup as trainer_cfg  # noqa: E402
import train_mjx_locomotion as loco_cfg  # noqa: E402

ALLOWED_PRESETS = ["auto", *trainer_cfg.PRESETS.keys()]
ALLOWED_TRAINERS = ["standup", "locomotion"]
ALLOWED_STAGES = ["squat", "seated", "crawl", "supine", "mixed"]
ALLOWED_SKILLS = list(loco_cfg.SKILL_PRESETS.keys())
ALLOWED_BACKENDS = ["local", "colab"]
ALLOWED_ACCELERATORS = ["T4", "L4", "G4", "H100", "A100"]
DEFAULT_COLAB_SESSION = "rocky-train"
REMOTE_REPO_DIR = "/content/RockyControl"
REMOTE_REPO_URL = "https://github.com/bareFOC/RockyControl.git"
MAX_LOG_LINES = 200
MAX_METRIC_POINTS = 240

SESSION_NAME_RE = re.compile(r"^[a-zA-Z0-9_-]{1,64}$")
ENDPOINT_ID_RE = re.compile(r"^[a-zA-Z0-9_-]{1,96}$")
EMAIL_RE = re.compile(r"([a-zA-Z0-9._%+-]+@[a-zA-Z0-9.-]+\.[a-zA-Z]{2,})")
FLOAT_RE = re.compile(r"([+-]?\d+(?:\.\d+)?)")
INT_RE = re.compile(r"(\d+)")
HARDWARE_RE = re.compile(r"\b(T4|L4|G4|H100|A100|V5E1|V6E1|CPU)\b", re.IGNORECASE)
VARIANT_RE = re.compile(r"\b(GPU|TPU|CPU)\b", re.IGNORECASE)

PROGRESS_RE = re.compile(
    r"step=\s*(\d+)\s*\|\s*reward=\s*([+-]?\d+(?:\.\d+)?|nan)\s*\|\s*success=\s*([+-]?\d+(?:\.\d+)?|nan)"
    r"(?:\s*\|\s*(\d+(?:\.\d+)?)\s*steps/s)?"
    r"(?:\s*\|\s*com_z=\s*([+-]?\d+(?:\.\d+)?|nan))?"
    r"(?:\s*\|\s*up=\s*([+-]?\d+(?:\.\d+)?|nan))?"
    r"(?:\s*\|\s*vx=\s*([+-]?\d+(?:\.\d+)?|nan))?",
    re.IGNORECASE,
)


def _parse_optional_float(raw: Optional[str]) -> Optional[float]:
    if raw is None or raw.lower() == "nan":
        return None
    return float(raw)


def parse_progress_line(line: str, elapsed_s: float = 0.0) -> Optional[Dict[str, Any]]:
    """Parse a progress line from `train_mjx_standup.py` or `train_mjx_locomotion.py`."""
    m = PROGRESS_RE.search(line)
    if m is None:
        return None
    step = int(m.group(1))
    reward = float(m.group(2)) if m.group(2).lower() != "nan" else 0.0
    success = float(m.group(3)) if m.group(3).lower() != "nan" else 0.0
    sps = float(m.group(4)) if m.group(4) is not None else 0.0
    point: Dict[str, Any] = {
        "step": step,
        "reward": reward,
        "success": success,
        "steps_per_sec": sps,
        "elapsed_s": round(elapsed_s, 2),
    }
    com_z = _parse_optional_float(m.group(5))
    upright = _parse_optional_float(m.group(6))
    vx = _parse_optional_float(m.group(7))
    if com_z is not None:
        point["com_z"] = com_z
    if upright is not None:
        point["upright"] = upright
    if vx is not None:
        point["vx"] = vx
    return point


def validate_trainer(trainer: str) -> bool:
    return isinstance(trainer, str) and trainer in ALLOWED_TRAINERS


def validate_skill(skill: str) -> bool:
    return isinstance(skill, str) and skill in ALLOWED_SKILLS


def validate_backend(backend: str) -> bool:
    return backend in ALLOWED_BACKENDS


def validate_session_name(name: str) -> bool:
    return isinstance(name, str) and bool(SESSION_NAME_RE.match(name))


def validate_endpoint_id(endpoint_id: str) -> bool:
    return isinstance(endpoint_id, str) and bool(ENDPOINT_ID_RE.match(endpoint_id))


def validate_accelerator(accelerator: str) -> bool:
    return isinstance(accelerator, str) and accelerator.upper() in ALLOWED_ACCELERATORS


def find_colab_binary() -> Optional[str]:
    return shutil.which("colab")


def _colab_python_executable(colab_bin: str) -> Optional[str]:
    """Resolve the Python interpreter inside `colab`'s own virtualenv if possible."""
    try:
        resolved = Path(colab_bin).resolve()
        candidate = resolved.parent / "python3"
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
        with resolved.open("r", encoding="utf-8", errors="ignore") as fh:
            first_line = fh.readline().strip()
        if first_line.startswith("#!"):
            parts = shlex.split(first_line[2:].strip())
            if parts:
                exe = parts[0]
                if os.path.isfile(exe) and os.access(exe, os.X_OK):
                    return exe
    except OSError:
        pass
    return None


def parse_colab_whoami(output: str) -> Tuple[bool, Optional[str]]:
    """Parse `colab whoami` output for authentication identity."""
    if not output:
        return False, None
    for line in output.splitlines():
        if "email" in line.lower():
            m = EMAIL_RE.search(line)
            if m:
                return True, m.group(1)
    m = EMAIL_RE.search(output)
    if m:
        return True, m.group(1)
    return False, None


def parse_colab_sessions(output: str) -> List[Dict[str, Any]]:
    """Parse `colab sessions` output, including orphaned `[?]` assignments."""
    sessions: List[Dict[str, Any]] = []
    for raw_line in output.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        low = line.lower()
        if (
            low.startswith("[colab]")
            or low.startswith("no active sessions")
            or low.startswith("no sessions")
            or low.startswith("---")
            or low.startswith("===")
            or low.startswith("name ")
            or low.startswith("session ")
            or line.startswith("╭")
            or line.startswith("╰")
            or line.startswith("─")
        ):
            continue
        # Strip box-drawing borders if Rich tables are emitted.
        cleaned = line.strip("│| ").strip()
        if not cleaned:
            continue
        clean_low = cleaned.lower()
        if clean_low.startswith("name ") or clean_low.startswith("session "):
            continue

        orphaned = False
        name: Optional[str] = None
        endpoint = ""

        if cleaned.startswith("[?]"):
            orphaned = True
            rest = cleaned[3:].strip()
            tokens = rest.split()
            if tokens:
                endpoint = tokens[0].strip("()[],")
        elif cleaned.startswith("[") and "]" in cleaned:
            end_idx = cleaned.index("]")
            tag = cleaned[1:end_idx].strip()
            rest = cleaned[end_idx + 1 :].strip()
            if tag == "?":
                orphaned = True
            else:
                name = tag
            tokens = rest.split()
            if tokens:
                endpoint = tokens[0].strip("()[],")
        else:
            # Handle whitespace- or pipe-delimited lines.
            if "|" in cleaned or "│" in cleaned:
                parts = [p.strip() for p in re.split(r"[|│]", cleaned) if p.strip()]
            else:
                parts = cleaned.split()
            if not parts:
                continue
            first = parts[0]
            if first in ("[?]", "?"):
                orphaned = True
                endpoint = parts[1].strip("()[],") if len(parts) > 1 else ""
            else:
                name = first.strip("()[],")
                endpoint = parts[1].strip("()[],") if len(parts) > 1 else ""

        if not name and not endpoint:
            continue

        hw_match = HARDWARE_RE.search(cleaned)
        hardware = hw_match.group(1).upper() if hw_match else "UNKNOWN"
        var_match = VARIANT_RE.search(cleaned)
        if var_match:
            variant = var_match.group(1).upper()
        elif hardware in ("T4", "L4", "G4", "H100", "A100"):
            variant = "GPU"
        elif hardware in ("V5E1", "V6E1"):
            variant = "TPU"
        else:
            variant = "CPU"

        sessions.append(
            {
                "name": name,
                "endpoint": endpoint,
                "hardware": hardware,
                "variant": variant,
                "orphaned": orphaned,
            }
        )
    return sessions


def parse_colab_usage(output: str) -> Optional[Dict[str, Any]]:
    """Parse `colab usage` output into structured compute-unit metrics."""
    if not output or not output.strip():
        return None
    balance: Optional[float] = None
    rate_per_hr: Optional[float] = None
    active_assignments: Optional[int] = None

    for raw_line in output.splitlines():
        line = raw_line.strip()
        low = line.lower()
        if "balance" in low and balance is None:
            m = FLOAT_RE.search(line.split(":", 1)[-1] if ":" in line else line)
            if m:
                balance = float(m.group(1))
        elif ("rate" in low or "/hr" in low or "per hour" in low) and rate_per_hr is None:
            m = FLOAT_RE.search(line.split(":", 1)[-1] if ":" in line else line)
            if m:
                rate_per_hr = float(m.group(1))
        elif "assignment" in low and active_assignments is None:
            m = INT_RE.search(line.split(":", 1)[-1] if ":" in line else line)
            if m:
                active_assignments = int(m.group(1))

    if balance is None and rate_per_hr is None and active_assignments is None:
        return None
    return {
        "balance": balance if balance is not None else 0.0,
        "rate_per_hr": rate_per_hr if rate_per_hr is not None else 0.0,
        "active_assignments": active_assignments if active_assignments is not None else 0,
    }


def probe_colab_status(
    default_session: str = DEFAULT_COLAB_SESSION,
    colab_bin: Optional[str] = None,
) -> Dict[str, Any]:
    """Inspect `colab` CLI availability, cached auth, sessions, and usage non-interactively."""
    base: Dict[str, Any] = {
        "available": False,
        "authenticated": False,
        "auth_email": None,
        "sessions": [],
        "usage": None,
        "allowed_accelerators": list(ALLOWED_ACCELERATORS),
        "default_session": default_session,
        "error": None,
    }
    binary = colab_bin if colab_bin is not None else find_colab_binary()
    if not binary:
        base["error"] = "colab CLI not found on PATH."
        return base

    base["available"] = True
    try:
        who = subprocess.run(
            [binary, "whoami"],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
            shell=False,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        base["error"] = f"Failed to run `colab whoami`: {exc}"
        return base

    who_out = f"{who.stdout}\n{who.stderr}"
    authed, email = parse_colab_whoami(who_out)
    if who.returncode != 0 or not authed:
        base["error"] = "Colab CLI is not authenticated. Run `colab whoami` in a terminal."
        return base

    base["authenticated"] = True
    base["auth_email"] = email

    try:
        sess_proc = subprocess.run(
            [binary, "sessions"],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
            shell=False,
        )
        if sess_proc.returncode == 0:
            base["sessions"] = parse_colab_sessions(sess_proc.stdout)
    except (OSError, subprocess.SubprocessError):
        pass

    try:
        usage_proc = subprocess.run(
            [binary, "usage"],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
            shell=False,
        )
        if usage_proc.returncode == 0:
            base["usage"] = parse_colab_usage(usage_proc.stdout)
    except (OSError, subprocess.SubprocessError):
        pass

    return base


def _adopt_orphan_assignment(colab_bin: str, session: str, gpu: str) -> Tuple[bool, str]:
    """Attempt to adopt a live server-side GPU assignment into `colab-cli`'s SessionStore.

    Works around the `google-colab-cli 0.8.1` slow-assign / HTTP 412 quirk where
    the backend finishes allocating a GPU after the client request times out.
    """
    py_exe = _colab_python_executable(colab_bin)
    if not py_exe:
        return False, "Could not locate colab-cli Python interpreter for orphan adoption."

    snippet = (
        "import json, sys\n"
        "from colab_cli.common import state\n"
        "session_name = sys.argv[1]\n"
        "gpu_want = sys.argv[2].upper()\n"
        "assignments = list(state.client.list_assignments() or [])\n"
        "if not assignments:\n"
        "    print(json.dumps({'adopted': False, 'reason': 'no_assignments'}))\n"
        "    sys.exit(0)\n"
        "chosen = None\n"
        "for a in assignments:\n"
        "    accel = str(getattr(a, 'accelerator', '') or '').upper()\n"
        "    if gpu_want in accel or accel == gpu_want:\n"
        "        chosen = a\n"
        "        break\n"
        "if chosen is None:\n"
        "    chosen = assignments[0]\n"
        "endpoint = getattr(chosen, 'endpoint', None) or getattr(chosen, 'runtime_proxy_info', None)\n"
        "if not isinstance(endpoint, str):\n"
        "    endpoint = str(getattr(chosen, 'endpoint', '') or '')\n"
        "store = getattr(state, 'store', None) or getattr(state, 'sessions', None)\n"
        "if store is not None and hasattr(store, 'save'):\n"
        "    store.save(session_name, chosen)\n"
        "    print(json.dumps({'adopted': True, 'endpoint': endpoint}))\n"
        "elif store is not None and hasattr(store, 'add'):\n"
        "    store.add(session_name, chosen)\n"
        "    print(json.dumps({'adopted': True, 'endpoint': endpoint}))\n"
        "else:\n"
        "    print(json.dumps({'adopted': False, 'endpoint': endpoint, 'reason': 'unsupported_store'}))\n"
    )
    try:
        proc = subprocess.run(
            [py_exe, "-c", snippet, session, gpu],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
            shell=False,
        )
        if proc.returncode == 0:
            lines = [ln.strip() for ln in proc.stdout.splitlines() if ln.strip()]
            if lines:
                info = json.loads(lines[-1])
                if info.get("adopted"):
                    return True, str(info.get("endpoint") or "")
                return False, str(info.get("reason") or "not_adopted")
        return False, (proc.stderr or proc.stdout).strip()[:200]
    except (OSError, subprocess.SubprocessError, json.JSONDecodeError) as exc:
        return False, str(exc)


def resolve_colab_preset(preset: str, accelerator: str) -> str:
    """Resolve `auto` preset to an appropriate cloud preset for Colab accelerators."""
    if preset == "auto":
        return "cloud-a100" if accelerator.upper() in ("A100", "H100", "L4") else "cloud-t4"
    return preset


def cloud_checkpoint_filename(
    stage: str,
    *,
    trainer: str = "standup",
    skill: Optional[str] = None,
    preset: Optional[str] = None,
) -> str:
    if trainer == "locomotion":
        if not skill:
            raise ValueError("skill is required when trainer='locomotion'")
        if preset:
            return f"rocky_loco_{skill}_{preset}.pkl"
        return f"rocky_loco_{skill}.pkl"
    return "rocky_standup_stage_a.pkl" if stage == "supine" else "rocky_standup_stage_b.pkl"


def build_colab_exec_script(
    *,
    preset: str,
    stage: str,
    torque_nm: float,
    timesteps: int,
    seed: int,
    no_dr: bool,
    dry_run: bool,
    remote_out_path: str,
    trainer: str = "standup",
    skill: Optional[str] = None,
    episode_len: Optional[int] = None,
) -> str:
    """Generate the self-contained Python script executed on Colab via `colab exec -f`."""
    if not validate_trainer(trainer):
        raise ValueError(f"Invalid trainer '{trainer}'. Allowed: {ALLOWED_TRAINERS}")
    if trainer == "locomotion":
        if not skill or not validate_skill(skill):
            raise ValueError(f"Invalid skill '{skill}'. Allowed: {ALLOWED_SKILLS}")
        script_name = "train_mjx_locomotion.py"
        trainer_args = [
            "--skill",
            skill,
            "--preset",
            preset,
            "--torque-nm",
            f"{torque_nm:.3f}",
            "--timesteps",
            str(timesteps),
            "--seed",
            str(seed),
            "--out",
            remote_out_path,
        ]
    else:
        if stage not in ALLOWED_STAGES:
            raise ValueError(f"Invalid stage '{stage}'. Allowed: {ALLOWED_STAGES}")
        script_name = "train_mjx_standup.py"
        trainer_args = [
            "--preset",
            preset,
            "--stage",
            stage,
            "--torque-nm",
            f"{torque_nm:.3f}",
            "--timesteps",
            str(timesteps),
            "--seed",
            str(seed),
            "--out",
            remote_out_path,
        ]
    if episode_len is not None:
        trainer_args.extend(["--episode-len", str(episode_len)])
    if no_dr:
        trainer_args.append("--no-dr")
    if dry_run:
        trainer_args.append("--dry-run")

    args_json = json.dumps(trainer_args)
    return f"""import os
import subprocess
import sys

os.environ["PYTHONUNBUFFERED"] = "1"
REPO_DIR = {REMOTE_REPO_DIR!r}
REPO_URL = {REMOTE_REPO_URL!r}

if not os.path.isdir(REPO_DIR):
    print(f"[colab] Cloning {{REPO_URL}} into {{REPO_DIR}}...", flush=True)
    subprocess.run(["git", "clone", "--depth", "1", REPO_URL, REPO_DIR], check=True)

try:
    import jax, mujoco, brax  # noqa: F401
except ImportError:
    print("[colab] Installing JAX CUDA + MuJoCo MJX + Brax dependencies...", flush=True)
    subprocess.run(
        [
            sys.executable,
            "-m",
            "pip",
            "install",
            "-q",
            "jax[cuda12]",
            "mujoco",
            "mujoco-mjx",
            "brax",
            "flax",
            "optax",
            "mediapy",
            "numpy",
        ],
        check=True,
    )

trainer_script = os.path.join(REPO_DIR, "training", {script_name!r})
cmd = [sys.executable, "-u", trainer_script] + {args_json}
print(f"[colab] Launching: {{' '.join(cmd)}}", flush=True)

env = os.environ.copy()
env["PYTHONUNBUFFERED"] = "1"
proc = subprocess.Popen(
    cmd,
    cwd=REPO_DIR,
    stdout=subprocess.PIPE,
    stderr=subprocess.STDOUT,
    text=True,
    bufsize=1,
    env=env,
)
assert proc.stdout is not None
for line in proc.stdout:
    sys.stdout.write(line)
    sys.stdout.flush()

rc = proc.wait()
if rc != 0:
    raise SystemExit(rc)
"""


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
    def __init__(
        self,
        check_jax_on_boot: bool = True,
        default_backend: str = "local",
        default_colab_session: str = DEFAULT_COLAB_SESSION,
    ) -> None:
        if not validate_backend(default_backend):
            raise ValueError(f"Unsupported backend: {default_backend}")
        if not validate_session_name(default_colab_session):
            raise ValueError(f"Invalid default colab session: {default_colab_session}")

        self._lock = threading.Lock()
        self.default_backend = default_backend
        self.default_colab_session = default_colab_session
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
        self.active_backend: Optional[str] = None
        self.active_colab_session: Optional[str] = None
        self.active_temp_script: Optional[str] = None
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
        colab_info = probe_colab_status(default_session=self.default_colab_session)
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
                "default_backend": self.default_backend,
                "jax": self.jax_info,
                "colab": colab_info,
                "job_state": self.job_state,
                "audit_running": self.audit_running,
                "allowed_presets": ALLOWED_PRESETS,
                "allowed_trainers": ALLOWED_TRAINERS,
                "allowed_stages": ALLOWED_STAGES,
                "allowed_skills": ALLOWED_SKILLS,
                "allowed_backends": ALLOWED_BACKENDS,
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

    def colab_session_new(self, raw: Dict[str, Any]) -> Tuple[int, Dict[str, Any]]:
        session = str(raw.get("session", self.default_colab_session))
        if not validate_session_name(session):
            return 400, {
                "error": f"Invalid session name '{session}'. Must match {SESSION_NAME_RE.pattern}."
            }
        accel_raw = raw.get("gpu", raw.get("accelerator", "T4"))
        gpu = str(accel_raw).upper()
        if not validate_accelerator(gpu):
            return 400, {
                "error": f"Invalid accelerator '{gpu}'. Allowed: {ALLOWED_ACCELERATORS}"
            }

        colab_bin = find_colab_binary()
        if not colab_bin:
            return 503, {"error": "colab CLI not found on PATH."}

        env = os.environ.copy()
        env["COLAB_CLI_REQUEST_TIMEOUT"] = "300"

        timed_out = False
        stdout = ""
        stderr = ""
        returncode = -1
        try:
            proc = subprocess.run(
                [colab_bin, "new", "-s", session, "--gpu", gpu],
                stdin=subprocess.DEVNULL,
                capture_output=True,
                text=True,
                timeout=315,
                env=env,
                check=False,
                shell=False,
            )
            stdout = proc.stdout or ""
            stderr = proc.stderr or ""
            returncode = proc.returncode
        except subprocess.TimeoutExpired as exc:
            timed_out = True
            stdout = exc.stdout if isinstance(exc.stdout, str) else ""
            stderr = exc.stderr if isinstance(exc.stderr, str) else ""
        except OSError as exc:
            return 500, {"error": f"Failed to execute `colab new`: {exc}"}

        if returncode == 0:
            colab_info = probe_colab_status(
                default_session=self.default_colab_session, colab_bin=colab_bin
            )
            matched = next(
                (s for s in colab_info["sessions"] if s.get("name") == session), None
            )
            return 200, {
                "ok": True,
                "session": session,
                "gpu": gpu,
                "adopted": False,
                "session_info": matched,
                "colab": colab_info,
            }

        combined = f"{stdout}\n{stderr}".lower()
        should_try_adopt = (
            timed_out
            or "412" in combined
            or "precondition" in combined
            or "timeout" in combined
            or "already" in combined
        )
        if should_try_adopt:
            adopted, detail = _adopt_orphan_assignment(colab_bin, session, gpu)
            colab_info = probe_colab_status(
                default_session=self.default_colab_session, colab_bin=colab_bin
            )
            if adopted:
                matched = next(
                    (s for s in colab_info["sessions"] if s.get("name") == session),
                    {
                        "name": session,
                        "endpoint": detail,
                        "hardware": gpu,
                        "variant": "GPU",
                        "orphaned": False,
                    },
                )
                return 200, {
                    "ok": True,
                    "session": session,
                    "gpu": gpu,
                    "adopted": True,
                    "session_info": matched,
                    "colab": colab_info,
                }
            return 502, {
                "error": f"Colab session allocation failed ({'timeout' if timed_out else returncode}); orphan adoption failed: {detail}",
                "colab": colab_info,
            }

        err_tail = (stderr or stdout).strip()[:400] or f"colab new exited with {returncode}"
        return 502, {"error": err_tail}

    def colab_session_stop(self, raw: Dict[str, Any]) -> Tuple[int, Dict[str, Any]]:
        target = raw.get("session") or raw.get("endpoint") or raw.get("id")
        if not target or not isinstance(target, str):
            return 400, {"error": "Missing required 'session' or 'endpoint' field."}
        if not validate_endpoint_id(target):
            return 400, {
                "error": f"Invalid session/endpoint '{target}'. Must match {ENDPOINT_ID_RE.pattern}."
            }

        colab_bin = find_colab_binary()
        if not colab_bin:
            return 503, {"error": "colab CLI not found on PATH."}

        try:
            proc = subprocess.run(
                [colab_bin, "stop", "-s", target],
                stdin=subprocess.DEVNULL,
                capture_output=True,
                text=True,
                timeout=60,
                check=False,
                shell=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            return 502, {"error": f"Failed to run `colab stop`: {exc}"}

        colab_info = probe_colab_status(
            default_session=self.default_colab_session, colab_bin=colab_bin
        )
        if proc.returncode != 0:
            err_tail = (proc.stderr or proc.stdout).strip()[:400] or f"colab stop exited with {proc.returncode}"
            return 502, {"error": err_tail, "colab": colab_info}
        return 200, {"ok": True, "stopped": target, "colab": colab_info}

    def start_training(self, raw: Dict[str, Any]) -> Tuple[int, Dict[str, Any]]:
        backend = str(raw.get("backend", self.default_backend))
        if not validate_backend(backend):
            return 400, {"error": f"Invalid backend '{backend}'. Allowed: {ALLOWED_BACKENDS}"}

        preset = str(raw.get("preset", "auto"))
        if preset not in ALLOWED_PRESETS:
            return 400, {"error": f"Invalid preset '{preset}'. Allowed: {ALLOWED_PRESETS}"}

        raw_trainer = raw.get("trainer")
        raw_skill = raw.get("skill")
        if raw_trainer is None:
            trainer = "locomotion" if raw_skill is not None else "standup"
        else:
            trainer = str(raw_trainer)
        if not validate_trainer(trainer):
            return 400, {"error": f"Invalid trainer '{trainer}'. Allowed: {ALLOWED_TRAINERS}"}

        skill: Optional[str] = None
        if trainer == "locomotion":
            skill = str(raw_skill) if raw_skill is not None else "walk_rough"
            if not validate_skill(skill):
                return 400, {"error": f"Invalid skill '{skill}'. Allowed: {ALLOWED_SKILLS}"}
        elif raw_skill is not None:
            return 400, {"error": "Field 'skill' is only valid when trainer='locomotion'."}

        stage = str(raw.get("stage", "supine"))
        if trainer == "standup" and stage not in ALLOWED_STAGES:
            return 400, {"error": f"Invalid stage '{stage}'. Allowed: {ALLOWED_STAGES}"}

        try:
            torque_nm = float(raw.get("torque_nm", 0.20))
            timesteps = int(raw.get("timesteps", 0))
            seed = int(raw.get("seed", 42))
        except (TypeError, ValueError):
            return 400, {"error": "torque_nm, timesteps, and seed must be numeric."}

        raw_episode_len = raw.get("episode_len")
        episode_len: Optional[int] = None
        if raw_episode_len is not None:
            try:
                episode_len = int(raw_episode_len)
            except (TypeError, ValueError):
                return 400, {"error": "episode_len must be an integer."}
            if not (10 <= episode_len <= 10_000):
                return 400, {"error": "episode_len must be in [10, 10000]."}

        if not (0.05 <= torque_nm <= 5.0):
            return 400, {"error": "torque_nm must be in [0.05, 5.0]."}
        if timesteps != 0 and not (100 <= timesteps <= 100_000_000):
            return 400, {"error": "timesteps must be 0 (preset default) or in [100, 100_000_000]."}
        if not (0 <= seed <= 2_147_483_647):
            return 400, {"error": "seed must be in [0, 2147483647]."}
        no_dr = bool(raw.get("no_dr", False))
        dry_run = bool(raw.get("dry_run", False))

        display_stage = skill if trainer == "locomotion" and skill is not None else stage

        if backend == "colab":
            session = str(raw.get("session", self.default_colab_session))
            if not validate_session_name(session):
                return 400, {
                    "error": f"Invalid session name '{session}'. Must match {SESSION_NAME_RE.pattern}."
                }
            accelerator = str(raw.get("accelerator", raw.get("gpu", "T4"))).upper()
            if not validate_accelerator(accelerator):
                return 400, {
                    "error": f"Invalid accelerator '{accelerator}'. Allowed: {ALLOWED_ACCELERATORS}"
                }
            colab_bin = find_colab_binary()
            if not colab_bin:
                return 503, {"error": "colab CLI not found on PATH."}
            effective_preset = resolve_colab_preset(preset, accelerator)
            resolved = trainer_cfg.resolve_preset(effective_preset, None)
            effective_steps = (
                timesteps
                if timesteps > 0
                else (
                    resolved.default_timesteps_supine
                    if (trainer == "standup" and stage == "supine")
                    else resolved.default_timesteps_mixed
                )
            )
            ckpt_name = cloud_checkpoint_filename(
                stage,
                trainer=trainer,
                skill=skill,
                preset=resolved.name if trainer == "locomotion" else None,
            )
            out_path = TRAINING_DIR / "checkpoints" / "cloud" / ckpt_name
            remote_out_path = f"{REMOTE_REPO_DIR}/training/checkpoints/cloud/{ckpt_name}"
            script_src = build_colab_exec_script(
                preset=effective_preset,
                stage=stage,
                torque_nm=torque_nm,
                timesteps=effective_steps,
                seed=seed,
                no_dr=no_dr,
                dry_run=dry_run,
                remote_out_path=remote_out_path,
                trainer=trainer,
                skill=skill,
                episode_len=episode_len,
            )
            active_config: Dict[str, Any] = {
                "backend": "colab",
                "trainer": trainer,
                "skill": skill,
                "session": session,
                "accelerator": accelerator,
                "preset": resolved.name,
                "requested_preset": preset,
                "scope": "cloud",
                "stage": display_stage,
                "torque_nm": torque_nm,
                "timesteps": effective_steps,
                "seed": seed,
                "no_dr": no_dr,
                "dry_run": dry_run,
                "out_path": str(out_path),
                "remote_out_path": remote_out_path,
                "downloaded_path": None,
            }
            if episode_len is not None:
                active_config["episode_len"] = episode_len
            temp_script_path: Optional[str] = None
            with self._lock:
                if self.job_state == "running" and self.proc is not None and self.proc.poll() is None:
                    return 409, {"error": "A training job is already running. Stop it first."}
                fd, temp_script_path = tempfile.mkstemp(prefix="rocky_colab_", suffix=".py")
                try:
                    with os.fdopen(fd, "w", encoding="utf-8") as fh:
                        fh.write(script_src)
                except OSError as exc:
                    return 500, {"error": f"Failed to write temporary colab script: {exc}"}

                cmd = [colab_bin, "exec", "-s", session, "--timeout", "0", "-f", temp_script_path]
                self._reset_job_state(active_config, backend="colab", session=session, temp_script=temp_script_path)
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
                    self.error_message = f"Failed to launch colab exec: {exc}"
                    self._cleanup_temp_script(temp_script_path)
                    self.active_temp_script = None
                    return 500, {"error": self.error_message}

            t = threading.Thread(target=self._watch_training_proc, args=(self.proc,), daemon=True)
            t.start()
            return 202, {"ok": True, "active_config": active_config}

        # Local backend
        resolved = trainer_cfg.resolve_preset(preset, self.gpu)
        effective_steps = (
            timesteps
            if timesteps > 0
            else (
                resolved.default_timesteps_supine
                if (trainer == "standup" and stage == "supine")
                else resolved.default_timesteps_mixed
            )
        )
        if trainer == "locomotion":
            assert skill is not None
            out_path = loco_cfg.default_checkpoint_path(resolved, loco_cfg.SKILL_PRESETS[skill])
            cmd = [
                sys.executable,
                "-u",
                str(LOCO_TRAINER_SCRIPT),
                "--skill",
                skill,
                "--preset",
                preset,
                "--torque-nm",
                f"{torque_nm:.3f}",
                "--timesteps",
                str(effective_steps),
                "--seed",
                str(seed),
                "--out",
                str(out_path),
            ]
        else:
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
        if episode_len is not None:
            cmd.extend(["--episode-len", str(episode_len)])
        if no_dr:
            cmd.append("--no-dr")
        if dry_run:
            cmd.append("--dry-run")

        active_config = {
            "backend": "local",
            "trainer": trainer,
            "skill": skill,
            "preset": resolved.name,
            "requested_preset": preset,
            "scope": resolved.scope,
            "stage": display_stage,
            "torque_nm": torque_nm,
            "timesteps": effective_steps,
            "seed": seed,
            "no_dr": no_dr,
            "dry_run": dry_run,
            "out_path": str(out_path),
        }
        if episode_len is not None:
            active_config["episode_len"] = episode_len

        with self._lock:
            if self.job_state == "running" and self.proc is not None and self.proc.poll() is None:
                return 409, {"error": "A training job is already running. Stop it first."}
            self._reset_job_state(active_config, backend="local", session=None, temp_script=None)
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
        return 202, {"ok": True, "active_config": active_config}

    def _reset_job_state(
        self,
        active_config: Dict[str, Any],
        *,
        backend: str,
        session: Optional[str],
        temp_script: Optional[str],
    ) -> None:
        self.logs.clear()
        self.metrics.clear()
        self.stop_requested = False
        self.exit_code = None
        self.error_message = None
        self.started_at = time.monotonic()
        self.finished_at = None
        self.job_state = "running"
        self.active_config = active_config
        self.active_backend = backend
        self.active_colab_session = session
        self.active_temp_script = temp_script

    @staticmethod
    def _cleanup_temp_script(path: Optional[str]) -> None:
        if path:
            try:
                os.unlink(path)
            except OSError:
                pass

    def _download_colab_checkpoint(self, session: str, remote_path: str, local_path: str) -> None:
        colab_bin = find_colab_binary()
        if not colab_bin:
            with self._lock:
                self.logs.append("[bridge] Skipping checkpoint download: colab CLI not found.")
            return
        Path(local_path).parent.mkdir(parents=True, exist_ok=True)
        with self._lock:
            self.logs.append(f"[bridge] Downloading {remote_path} -> {local_path}")
        try:
            proc = subprocess.run(
                [colab_bin, "download", "-s", session, remote_path, local_path],
                stdin=subprocess.DEVNULL,
                capture_output=True,
                text=True,
                timeout=180,
                check=False,
                shell=False,
            )
            with self._lock:
                if proc.returncode == 0:
                    if self.active_config is not None:
                        self.active_config["downloaded_path"] = local_path
                    self.logs.append(f"[bridge] Downloaded checkpoint to {local_path}")
                else:
                    detail = (proc.stderr or proc.stdout).strip()[:240]
                    self.logs.append(f"[bridge] Checkpoint download failed ({proc.returncode}): {detail}")
        except (OSError, subprocess.SubprocessError) as exc:
            with self._lock:
                self.logs.append(f"[bridge] Checkpoint download failed: {exc}")

    def _watch_training_proc(self, proc: subprocess.Popen[str]) -> None:
        assert proc.stdout is not None
        for raw_line in proc.stdout:
            line = raw_line.rstrip("\r\n")
            with self._lock:
                self.logs.append(line)
                elapsed = max(0.0, time.monotonic() - (self.started_at or time.monotonic()))
                point = parse_progress_line(line, elapsed_s=elapsed)
                if point is not None:
                    self.metrics.append(point)
        code = proc.wait()

        download_args: Optional[Tuple[str, str, str]] = None
        temp_script: Optional[str] = None
        with self._lock:
            self.exit_code = code
            self.finished_at = time.monotonic()
            temp_script = self.active_temp_script
            self.active_temp_script = None
            if self.stop_requested:
                self.job_state = "stopped"
            elif code == 0:
                self.job_state = "succeeded"
                if (
                    self.active_backend == "colab"
                    and self.active_colab_session
                    and self.active_config is not None
                    and not self.active_config.get("dry_run", False)
                ):
                    remote_p = str(self.active_config.get("remote_out_path") or "")
                    local_p = str(self.active_config.get("out_path") or "")
                    if remote_p and local_p:
                        download_args = (self.active_colab_session, remote_p, local_p)
            else:
                self.job_state = "failed"
                tail = self.logs[-1] if self.logs else f"Exited with status {code}"
                self.error_message = tail
            self.proc = None

        self._cleanup_temp_script(temp_script)
        if download_args is not None:
            self._download_colab_checkpoint(*download_args)

    def stop_training(self) -> Tuple[int, Dict[str, Any]]:
        with self._lock:
            proc = self.proc
            backend = self.active_backend
            session = self.active_colab_session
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

        if backend == "colab" and session:
            colab_bin = find_colab_binary()
            if colab_bin:
                with self._lock:
                    self.logs.append(f"[bridge] Restarting kernel on Colab session '{session}' (keeping VM warm)...")
                try:
                    subprocess.run(
                        [colab_bin, "restart-kernel", "-s", session],
                        stdin=subprocess.DEVNULL,
                        capture_output=True,
                        text=True,
                        timeout=30,
                        check=False,
                        shell=False,
                    )
                except (OSError, subprocess.SubprocessError) as exc:
                    with self._lock:
                        self.logs.append(f"[bridge] Warning: restart-kernel failed: {exc}")

        return 200, {"ok": True, "job_state": "stopped"}

    def run_audit(self, analytic_only: bool = False) -> Tuple[int, Dict[str, Any]]:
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
            elif path == "/colab/session/new":
                code, payload = state.colab_session_new(body)
                self._send_json(code, payload)
            elif path == "/colab/session/stop":
                code, payload = state.colab_session_stop(body)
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
    parser.add_argument(
        "--backend",
        choices=ALLOWED_BACKENDS,
        default="local",
        help="Default training execution backend (default: local)",
    )
    parser.add_argument(
        "--colab-session",
        default=DEFAULT_COLAB_SESSION,
        help=f"Default Colab session name (default: {DEFAULT_COLAB_SESSION})",
    )
    parser.add_argument("--skip-jax-probe", action="store_true")
    args = parser.parse_args()

    state = BridgeState(
        check_jax_on_boot=not args.skip_jax_probe,
        default_backend=args.backend,
        default_colab_session=args.colab_session,
    )
    server = ThreadingHTTPServer((args.host, args.port), make_handler(state))
    gpu_desc = f"{state.gpu.name} ({state.gpu.vram_mb} MB)" if state.gpu else "CPU only"
    print(f"Rocky Training Bridge listening on http://{args.host}:{args.port}")
    print(
        f"  OS: {state.os_name} | GPU: {gpu_desc} | Recommended: {state.recommended_preset} | Backend: {state.default_backend}"
    )
    print("  Press Ctrl+C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        state.stop_training()
        server.shutdown()


if __name__ == "__main__":
    main()
