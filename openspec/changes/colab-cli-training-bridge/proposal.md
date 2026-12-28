# Proposal

## Why

Rocky Studio's **Train** tab currently talks only to `training/training_bridge.py` running locally, while Google Colab training requires manually opening `training/colab_train_rocky_mjx.ipynb` in a browser and downloading exported artifacts by hand. Extending `training_bridge.py` with a `google-colab-cli` backend lets operators drive Colab GPU sessions (provision, train, stream live reward/success metrics, stop, and download checkpoints/weights) directly from the loopback bridge and Rocky Studio UI without browser automation.

## What Changes

- Add a pluggable backend layer (`local` and `colab`) to `training/training_bridge.py`, selectable via `--backend {local,colab}` CLI flag or per-request `"backend"` on `POST /train/start` (default: `local`).
- Add `colab-cli` session management endpoints on the loopback HTTP bridge:
  - `POST /colab/session/new` — provisions a named Colab runtime with allow-listed accelerator (`T4`, `L4`, `G4`, `H100`, `A100`) and handles the `google-colab-cli 0.8.1` slow-assign/`412` orphan quirk by checking `list_assignments()` and adopting a live assignment when appropriate.
  - `POST /colab/session/stop` — stops a named session or orphaned `[?]` endpoint by ID.
  - Extend `GET /health` with non-interactive Colab status (`available`, `auth_email`, `sessions`, `usage`, `allowed_accelerators`). Never trigger interactive OAuth2 inside the HTTP server.
- Run `training/train_mjx_standup.py` remotely via `colab exec -s <name> --timeout 0` (with `shell=False` and the same allow-listed arg validation), piping stdout into the existing `PROGRESS_RE` metric parser and bounded log buffer so live plots work identically to local runs.
- On `POST /train/stop`, terminate the local `colab exec` process and run `colab restart-kernel -s <name>` to keep the GPU VM warm for retries without leaking compute units.
- On successful completion (exit code `0`), automatically download the cloud checkpoint (`training/checkpoints/cloud/*.pkl`) and optionally export/download `crates/rk-control/src/residual_policy_weights.rs` and `training/parity_fixture.json`.
- Update `crates/rk-ui/src/train_screen.rs` with a **Local / Colab** backend selector, accelerator dropdown, session status indicator, orphan warning, and **Start Session / Stop Session** controls (plus optional documentation note in `training/README.md`).

## Capabilities

### New Capabilities
- `colab-training-bridge`: Loopback training bridge integration with `google-colab-cli` for provisioning Colab GPU sessions, executing offline MJX training jobs with live metric streaming, handling orphan recovery, stopping sessions safely, and downloading trained artifacts.

### Modified Capabilities
<!-- None: no existing OpenSpec capability covers the training bridge or Train tab. -->

## Impact

- **Python tooling:** `training/training_bridge.py`, new unit tests `training/test_training_bridge_colab.py`, `training/README.md`.
- **UI:** `crates/rk-ui/src/train_screen.rs` (backend selector, Colab session status & controls, JSON parsing for extended `/health` payload).
- **External dependency:** Optional runtime dependency on `google-colab-cli` (`colab` on `$PATH`); zero new Rust crate dependencies or Python pip dependencies required by `training_bridge.py` itself.
- **Security:** Preserves strict loopback binding (`127.0.0.1`), `shell=False`, single concurrent training job (`HTTP 409`), and strict allow-list validation on accelerators, session names, and trainer arguments.
