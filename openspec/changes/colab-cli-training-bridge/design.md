# Design: colab-cli Training Bridge

## Context

`training/training_bridge.py` is a zero-dependency loopback HTTP server (`127.0.0.1:7799`) that spawns `training/train_mjx_standup.py` locally, parses stdout with `PROGRESS_RE`, and serves `/health`, `/status`, `/train/start`, `/train/stop`, and `/audit`. `crates/rk-ui/src/train_screen.rs` renders the `Train` tab and parses `/health` and `/status` (currently with a `wasm32`-only fetch client).

During live testing with `google-colab-cli 0.8.1`, we observed an upstream quirk: `POST /tun/m/assign` allocates a free-tier T4 GPU on Google Colab's backend, can hang until the HTTP client times out (120s default), and then the automatic retry receives HTTP `412 Precondition Failed` because the server already holds the active assignment. The live assignment appears immediately in `colab sessions` as `[?] <endpoint>` and can be adopted into `colab-cli`'s `SessionStore` using `state.client.list_assignments()`.

## Goals / Non-Goals

**Goals:**
- Keep `training_bridge.py` zero-dependency (Python stdlib only; `google-colab-cli` is invoked as an external CLI binary on `$PATH`).
- Keep `/status` metric and log schemas identical across `local` and `colab` backends so plotting code stays single-source-of-truth.
- Preserve all security invariants: `127.0.0.1` bind only, `shell=False`, strict allow-list validation, single concurrent training job (`HTTP 409`), and never hanging on interactive OAuth2.
- Handle the `google-colab-cli 0.8.1` slow-assign/`412` orphan quirk automatically inside `POST /colab/session/new`.

**Non-Goals:**
- Embedding OAuth2 login flows or storing Google credentials inside Rocky Studio or `training_bridge.py`.
- Adding native HTTP client support in `rk-desktop` (can be done as a separate follow-up change).
- Replacing `training/colab_train_rocky_mjx.ipynb`.

## Decisions

### 1. Zero-dependency subprocess wrapper around `colab` CLI
Instead of importing `colab_cli` directly into `training_bridge.py` (which lives in its own `uv tool` virtualenv), invoke the `colab` binary via `subprocess.run` / `subprocess.Popen` with `shell=False`. For the orphan-adoption fallback only, invoke `colab`'s own interpreter (resolved relative to `shutil.which("colab")`) or fall back cleanly with the orphan endpoint ID so the operator can stop/retry.

### 2. Two-tier stop semantics (`POST /train/stop` vs `POST /colab/session/stop`)
- `POST /train/stop` stops the active training **job** (local `colab exec` process + `colab restart-kernel -s <name>`), keeping the GPU VM warm so iterating on reward parameters does not pay the 1–2 minute cold-start allocation penalty.
- `POST /colab/session/stop` terminates the **VM assignment** (`colab stop -s <name_or_endpoint>`) so compute units are freed when done.

### 3. Remote repo bootstrap & artifact sync
- Before executing `train_mjx_standup.py` on a Colab session, the remote script checks for `/content/RockyControl`, clones `https://github.com/bareFOC/RockyControl.git` (`--depth 1`) if absent, and installs `jax[cuda12] mujoco mujoco-mjx brax flax optax mediapy numpy` only if `import jax, mujoco, brax` fails.
- Trainer stdout is streamed line-by-line from `colab exec -s <name> --timeout 0` straight into the existing `PROGRESS_RE` parser.
- On exit code `0`, `colab download` pulls the cloud checkpoint from `/content/RockyControl/training/checkpoints/cloud/<file>` into the local `training/checkpoints/cloud/<file>`.

### 4. Backward-compatible `/health` extension
- Keep all existing top-level keys in `/health`. Add an optional `"colab"` dict:
  ```json
  {
    "available": true,
    "authenticated": true,
    "auth_email": "user@example.com",
    "sessions": [{"name": "rocky-train", "endpoint": "gpu-t4-...", "hardware": "T4", "variant": "GPU", "orphaned": false}],
    "usage": {"balance": 0.0, "rate_per_hr": 1.32, "active_assignments": 1},
    "allowed_accelerators": ["T4", "L4", "G4", "H100", "A100"],
    "default_session": "rocky-train",
    "error": null
  }
  ```
- In `crates/rk-ui/src/train_screen.rs`, parse `colab` as `Option<BridgeColabStatus>` so older bridges remain compatible.

### 5. Validation rules
- Session names: `^[a-zA-Z0-9_-]{1,64}$`
- Accelerators: `{"T4", "L4", "G4", "H100", "A100"}`
- Orphan endpoint IDs for `stop`: `^[a-zA-Z0-9_-]{1,96}$`
- Non-interactive auth check: pass `stdin=subprocess.DEVNULL` and a short timeout (e.g. `5s`) to `colab whoami` so an unauthenticated CLI exits immediately rather than waiting for an OAuth code.

## Risks / Trade-offs

- **`colab exec` output buffering:** Setting `PYTHONUNBUFFERED=1` and flushing stdout in the remote wrapper ensures `PROGRESS_RE` lines arrive promptly.
- **Colab free-tier idle disconnects:** If the VM is reclaimed mid-run, `colab exec` exits non-zero, `job_state` transitions to `"failed"`, and the bridge surfaces the tail log plus updated `colab sessions` state.
- **Dirty local edits not on GitHub:** Document clearly that the remote clone tracks `origin/main`; optional local script upload via `colab upload` is supported in the task list for `train_mjx_standup.py` when requested.
