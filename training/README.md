# Rocky Mk1 Offline Training (MuJoCo + MJX)

Non-Isaac offline RL pipeline using **MuJoCo + MJX (JAX)** and **Brax PPO** to train a compact hybrid residual stand-up and balance policy deployed directly into `rk-control` (`no_std`, `f32`, RP2350 Cortex-M33F).

One trainer (`training/train_mjx_standup.py`) supports both **local Fedora Linux NVIDIA GPUs (RTX 3050)** and **cloud GPUs (Colab, Kaggle, RunPod)** via `--preset`, while keeping local and cloud checkpoints completely separate.

## Hardware Presets

| Preset | Target Hardware | Envs | Batch | Minibatches | Unroll | Default Checkpoint Folder |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `cpu-smoke` | No GPU / sanity check | 4 | 4 | 2 | 8 | `training/checkpoints/local/` |
| `local-3050-4gb` | RTX 3050 Laptop (4 GB) | 256 | 128 | 16 | 10 | `training/checkpoints/local/` |
| `local-3050-8gb` | RTX 3050 Desktop (6–8 GB) | 512 | 256 | 16 | 12 | `training/checkpoints/local/` |
| `cloud-t4` | Colab / Kaggle T4 (16 GB) | 2048 | 512 | 32 | 16 | `training/checkpoints/cloud/` |
| `cloud-a100` | RunPod / L4 / A100 (24–80 GB) | 4096 | 1024 | 32 | 16 | `training/checkpoints/cloud/` |
| `auto` | Auto-selected from VRAM | — | — | — | — | Matches detected preset |

Local presets automatically disable JAX's default 75% upfront VRAM grab (`XLA_PYTHON_CLIENT_PREALLOCATE=false`) so your Fedora desktop stays responsive, cap VRAM (`0.75` for 4 GB, `0.80` for 6–8 GB), and enable an on-disk XLA compilation cache under `training/.jax_cache/`.

## Common Prep (Any Machine)

1. **Generate MJCF from URDF + robot profile (pure Python stdlib):**
   ```sh
   python3 training/convert_urdf_to_mjcf.py
   ```
   Emits `training/mujoco/humanoid.xml` (36 links, 28 actuators, 4 coupled dual-joint knee/elbow `<equality>` constraints, 22 CAD-fitted primitive collision proxies) and `training/mujoco/humanoid_meta.json`.

2. **Run the torque feasibility audit:**
   ```sh
   # Analytic static lever-arm check (no MuJoCo required):
   python3 training/audit_torque.py --analytic

   # Full rigid-body MuJoCo sweep (once mujoco is installed):
   python3 training/audit_torque.py --caps 0.25 0.50 0.90 1.20
   ```

## Option A: Local Training on Fedora (NVIDIA RTX 3050)

1. **Verify your NVIDIA driver (`>= 525` recommended):**
   ```sh
   nvidia-smi
   ```
   If `nvidia-smi` is missing on Fedora, enable RPM Fusion nonfree and install the driver, then reboot:
   ```sh
   sudo dnf install akmod-nvidia xorg-x11-drv-nvidia-cuda
   ```

2. **Create a Python virtual environment and install CUDA JAX + MuJoCo:**
   ```sh
   python3 -m venv .venv
   source .venv/bin/activate
   pip install -U pip
   pip install -U "jax[cuda12]" -r training/requirements.txt
   ```

3. **Run the GPU preflight check and dry-run:**
   ```sh
   python3 training/train_mjx_standup.py --check-gpu
   python3 training/train_mjx_standup.py --preset auto --dry-run
   ```

4. **Train locally (outputs saved under `training/checkpoints/local/`):**
   ```sh
   # Stage A: supine -> stand + upright hold
   python3 training/train_mjx_standup.py --preset auto --stage supine --torque-nm 0.90

   # Stage B: mixed supine / prone / side + shoves
   python3 training/train_mjx_standup.py --preset auto --stage mixed --torque-nm 0.90
   ```
   Use `--preset local-3050-4gb` if your RTX 3050 has 4 GB VRAM or if you hit an OOM error. Expect roughly 2–4x slower throughput on an RTX 3050 than on a cloud T4 (so local runs are great for fast checks, reward tuning, and Stage A; cloud GPUs excel at long Stage B sweeps).

5. **Optional — connect Rocky Studio's dedicated `Train` tab live:**
   ```sh
   source .venv/bin/activate
   python3 training/training_bridge.py --port 7799
   ```
   Then open the **`Train`** tab in Rocky Studio's top bar (`Train | Teach | Drive`) and click **Connect Bridge** to view GPU status, start/stop runs, stream reward/success plots, and run torque audits live.

## Option B: Cloud GPU Training (Colab / Kaggle / RunPod)

Open `training/colab_train_rocky_mjx.ipynb`, select a GPU runtime (T4/L4/A100), and run cells 1–7. Stage A and Stage B use `--preset cloud-t4` (switch to `cloud-a100` on L4/A100) and write independently to `training/checkpoints/cloud/`.

### Option B2: Drive Google Colab via `training_bridge.py` (`google-colab-cli`)

If `google-colab-cli` (`colab`) is installed and authenticated (`colab whoami` in a terminal), you can drive Colab GPU sessions directly from the loopback bridge and Rocky Studio's **Train** tab:

```sh
python3 training/training_bridge.py --port 7799 --backend colab
```

- `GET /health` includes a non-interactive `colab` object (`available`, `authenticated`, `auth_email`, active & orphaned `[?]` `sessions`, compute-unit `usage`, `allowed_accelerators`).
- `POST /colab/session/new` — provisions a named session with allow-listed accelerator (`T4`, `L4`, `G4`, `H100`, `A100`) and automatically attempts orphan adoption on slow-assign/`412` timeouts.
- `POST /colab/session/stop` — terminates a named session or orphaned endpoint ID (`colab stop -s <id>`).
- `POST /train/start` — accepts `"backend": "local" | "colab"` (plus optional `"session"` and `"accelerator"`). On `colab`, it executes `train_mjx_standup.py` remotely via `colab exec -s <name> --timeout 0`, streams `PROGRESS_RE` metrics into `GET /status`, and downloads the resulting `training/checkpoints/cloud/*.pkl` checkpoint on exit code `0`.
- `POST /train/stop` — stops the local `colab exec` process and runs `colab restart-kernel -s <name>`, keeping the GPU VM warm for retries.

> **Note:** The remote Colab bootstrap clones `origin/main` from `https://github.com/bareFOC/RockyControl.git` into `/content/RockyControl` if absent; uncommitted local edits are not automatically pushed.

## Exporting Weights to Firmware

Export either a local or cloud checkpoint into `rk-control` and verify single-precision parity:
```sh
python3 training/export_policy_to_rust.py \
  --checkpoint training/checkpoints/local/rocky_standup_stage_b.pkl \
  --out-rs crates/rk-control/src/residual_policy_weights.rs \
  --parity-json training/parity_fixture.json
```
Replace `local` with `cloud` for cloud-trained checkpoints, then run `cargo test -p rk-control` to verify Python/Rust `f32` parity within `1e-5`.

## Hardware Contract (1:1 Firmware Parity)
- **Control tick**: 200 Hz (`5 ms`); **policy inference**: 50 Hz (every 4th tick, linear hold)
- **Observation (`74` dims)**: projected gravity `(3)`, IMU gyro `(3)`, 22 active joint pos errors, 22 active joint velocities, 22 previous residual actions, `[standup_progress, is_stand_mode]` `(2)`
- **Action (`22` dims)**: bounded residual offset added to baseline UVC targets (`±0.35 rad` during stand-up, `±0.15 rad` during upright hold)
- **Footprint**: `74 -> 64 -> 64 -> 22` (`tanh`) = **10,390** weights + **148** norm stats = **10,538** `f32` values (`~41 KB` flash, `< 200 µs` Cortex-M33F)
