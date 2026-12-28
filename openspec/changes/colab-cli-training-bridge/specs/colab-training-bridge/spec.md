# Delta Spec: colab-training-bridge

## ADDED Requirements

### Requirement: Pluggable training bridge backend selection
The loopback training bridge (`training/training_bridge.py`) SHALL support both `local` and `colab` execution backends, selected via `--backend {local,colab}` on startup or per-request `"backend"` in `POST /train/start`, defaulting to `local`.

#### Scenario: Start request defaults to local backend
- **WHEN** a client sends `POST /train/start` without a `"backend"` field on a bridge started with default flags
- **THEN** the bridge executes `training/train_mjx_standup.py` using the local Python subprocess backend.

#### Scenario: Invalid backend rejected
- **WHEN** a client sends `POST /train/start` with an unsupported `"backend"` value
- **THEN** the bridge responds with HTTP `400` and does not launch any process or remote job.

### Requirement: Non-interactive Colab health and discovery
The bridge SHALL extend `GET /health` with a `colab` status object reporting CLI availability, cached authentication identity, active and orphaned `[?]` sessions, and compute-unit usage without ever triggering interactive OAuth2 prompts.

#### Scenario: Unauthenticated Colab CLI
- **WHEN** `colab` is installed but has no cached credentials and a client requests `GET /health`
- **THEN** `GET /health` returns HTTP `200` with `colab.available = true`, `colab.authenticated = false`, and an actionable message instructing the operator to run `colab whoami` in a terminal.

#### Scenario: Orphaned server assignment reported
- **WHEN** `colab sessions` reports an assignment with no local session name (`[?]`)
- **THEN** `GET /health` includes it in `colab.sessions` with `orphaned = true` and its endpoint identifier so the UI can warn the operator or stop it.

### Requirement: Allow-listed Colab session lifecycle endpoints
The bridge SHALL expose `POST /colab/session/new` and `POST /colab/session/stop` to provision and release named Colab runtimes using `shell=False` and strict allow-list validation of session names (`^[a-zA-Z0-9_-]+$`) and accelerators (`T4`, `L4`, `G4`, `H100`, `A100`).

#### Scenario: Provision T4 GPU with timeout/412 orphan recovery
- **WHEN** a client sends `POST /colab/session/new` with `{"session": "rocky-train", "gpu": "T4"}` and `colab new` times out or fails with HTTP `412` while a live GPU assignment exists on the server
- **THEN** the bridge checks server-side assignments via `colab-cli`'s `list_assignments()`, adopts the newly created matching assignment into local session state if present, and returns HTTP `200` with the session metadata.

#### Scenario: Stop session or orphan endpoint
- **WHEN** a client sends `POST /colab/session/stop` with a valid session name or orphan endpoint ID
- **THEN** the bridge invokes `colab stop -s <id>` with `shell=False` and returns the updated session status.

#### Scenario: Unsafe session name or accelerator rejected
- **WHEN** a client sends `POST /colab/session/new` with a session name containing shell metacharacters or an unsupported accelerator
- **THEN** the bridge rejects the request with HTTP `400` without spawning any subprocess.

### Requirement: Remote Colab training execution with live metric streaming
When running on the `colab` backend, `POST /train/start` SHALL execute `training/train_mjx_standup.py` on the target Colab session via `colab exec -s <name> --timeout 0` (with `shell=False` and the same allow-listed trainer arguments), streaming stdout lines into `PROGRESS_RE` metric parsing and the bounded log ring buffer.

#### Scenario: Live reward and success metrics streamed from Colab
- **WHEN** the remote `train_mjx_standup.py` process emits progress lines matching `PROGRESS_RE`
- **THEN** `GET /status` returns parsed metric points (`step`, `reward`, `success`, `steps_per_sec`, `elapsed_s`) and bounded console log lines identical in schema to the `local` backend.

#### Scenario: Stop keeps VM warm
- **WHEN** a client sends `POST /train/stop` while a `colab` training job is running
- **THEN** the bridge terminates the local `colab exec` process and invokes `colab restart-kernel -s <name>` without deleting the VM assignment.

#### Scenario: Automatic artifact download on success
- **WHEN** a `colab` training job exits with status `0`
- **THEN** the bridge downloads the resulting checkpoint file (`training/checkpoints/cloud/*.pkl`) via `colab download` into the local workspace and records the downloaded path in `GET /status`.

### Requirement: Train tab Colab backend controls
Rocky Studio's **Train** tab (`crates/rk-ui/src/train_screen.rs`) SHALL allow operators to select between `Local` and `Colab` backends, pick a Colab accelerator, inspect Colab session/orphan status, and trigger session start/stop actions through the bridge.

#### Scenario: Extended health payload backward-compatible in UI parser
- **WHEN** `parse_bridge_health` parses a `/health` payload from an older bridge that omits the `colab` object
- **THEN** parsing succeeds with `colab` defaulting to `None`.
