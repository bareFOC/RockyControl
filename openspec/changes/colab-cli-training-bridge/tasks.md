# Tasks

## 1. Python Training Bridge (`training/training_bridge.py`)
- [x] 1.1 Add allow-list validators for backend (`local`, `colab`), Colab session names (`^[a-zA-Z0-9_-]{1,64}$`), orphan endpoint IDs (`^[a-zA-Z0-9_-]{1,96}$`), and accelerators (`T4`, `L4`, `G4`, `H100`, `A100`).
- [x] 1.2 Implement non-interactive Colab discovery helper (`which colab`, `colab whoami` with `DEVNULL` stdin + short timeout, `colab sessions` parsing including `[?]` orphan detection, and `colab usage` parsing) and expose it under `GET /health` `"colab"`.
- [x] 1.3 Implement `POST /colab/session/new` (setting `COLAB_CLI_REQUEST_TIMEOUT=300` and adding orphan adoption fallback via `colab-cli`'s `list_assignments()` when allocation times out or hits `412` while a live GPU assignment exists) and `POST /colab/session/stop` (stopping named session or orphan endpoint).
- [x] 1.4 Extend `POST /train/start` to accept `"backend": "local" | "colab"` (plus optional `"session"` and `"accelerator"`), running `train_mjx_standup.py` on Colab via `colab exec -s <name> --timeout 0` with one-time repo clone/dependency bootstrap, streaming output into `PROGRESS_RE` and `self.logs`.
- [x] 1.5 Update `POST /train/stop` for the `colab` backend to terminate local `colab exec` and invoke `colab restart-kernel -s <name>`, keeping the VM warm.
- [x] 1.6 Automatically run `colab download` on exit code `0` for `colab` training runs to pull the checkpoint into `training/checkpoints/cloud/`, recording the downloaded path in `active_config` / `GET /status`.
- [x] 1.7 Add `--backend {local,colab}` CLI flag defaulting to `local`.

## 2. Unit Tests & Documentation
- [x] 2.1 Create `training/test_training_bridge_colab.py` (stdlib `unittest`) covering: allow-list validation, `colab sessions` / `[?]` orphan parsing, `colab usage` parsing, `colab exec` script generation, `PROGRESS_RE` streaming, and HTTP handler validation (`400` on invalid backend/session/accelerator, `409` on concurrent job, backward-compatible `/health`).
- [x] 2.2 Update `training/README.md` with a brief section documenting `--backend colab` and the `/colab/session/*` endpoints.

## 3. Rocky Studio UI (`crates/rk-ui/src/train_screen.rs`)
- [x] 3.1 Add `TrainBackend` (`Local`, `Colab`), `ColabAccelerator`, `BridgeColabSession`, and `BridgeColabStatus` types and extend `parse_bridge_health` backward-compatibly (`colab` optional).
- [x] 3.2 Add a **Local / Colab** backend selector, accelerator picker, Colab session/orphan status display, and **Start Session / Stop Session** controls (sending `POST /colab/session/new` / `POST /colab/session/stop` on WASM and including `"backend"` in `POST /train/start`).
- [x] 3.3 Add Rust unit tests in `crates/rk-ui/src/train_screen.rs` verifying `parse_bridge_health` with and without the `"colab"` object and orphan flag parsing.

## 4. Verification
- [x] 4.1 Run `python3 -m unittest training/test_training_bridge_colab.py` and confirm all tests pass.
- [~] 4.2 Run `cargo test -p rk-ui` and `cargo check -p rk-desktop` and confirm they pass with no new errors. (`cargo check -p rk-desktop` passed; all 4 `train_screen::tests::*` passed; 5 pre-existing unrelated `rk-ui` tests failed.)
