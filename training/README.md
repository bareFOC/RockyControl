# Rocky Mk1 Offline Training (MuJoCo + MJX)

Non-Isaac offline RL pipeline using **MuJoCo + MJX (JAX)** and **Brax PPO** on cloud GPUs (Google Colab, Kaggle, or RunPod) to train a compact hybrid residual stand-up and balance policy deployed directly into `rk-control` (`no_std`, `f32`, RP2350 Cortex-M33F).

## Quickstart

1. **Generate MJCF from URDF + robot profile (pure Python stdlib, no deps):**
   ```sh
   python3 training/convert_urdf_to_mjcf.py
   ```
   Emits `training/mujoco/humanoid.xml` (36 links, 28 actuators, 4 coupled dual-joint knee/elbow `<equality>` constraints, 22 CAD-fitted primitive collision proxies) and `training/mujoco/humanoid_meta.json`.

2. **Run the torque feasibility audit:**
   ```sh
   # Analytic static lever-arm check (no MuJoCo required):
   python3 training/audit_torque.py --analytic

   # Full rigid-body MuJoCo sweep (on Colab or local machine with mujoco):
   python3 training/audit_torque.py --caps 0.25 0.50 0.90 1.20
   ```

3. **Train on a Cloud GPU (Colab / Kaggle / RunPod):**
   Open `training/colab_train_rocky_mjx.ipynb`, select a GPU runtime (T4/L4/A100), and run cells 1–7 to execute Stage A (`supine`) and Stage B (`mixed` supine/prone/side + shoves).

4. **Export weights to `rk-control` and verify parity:**
   ```sh
   python3 training/export_policy_to_rust.py \
     --checkpoint training/checkpoints/rocky_standup_stage_b.pkl \
     --out-rs crates/rk-control/src/residual_policy_weights.rs \
     --parity-json training/parity_fixture.json
   ```
   Then run `cargo test -p rk-control` to verify single-precision `f32` inference matches Python/JAX within `1e-5`.

## Hardware Contract (1:1 Firmware Parity)
- **Control tick**: 200 Hz (`5 ms`); **policy inference**: 50 Hz (every 4th tick, linear hold)
- **Observation (`74` dims)**: projected gravity `(3)`, IMU gyro `(3)`, 22 active joint pos errors, 22 active joint velocities, 22 previous residual actions, `[standup_progress, is_stand_mode]` `(2)`
- **Action (`22` dims)**: bounded residual offset added to baseline UVC targets (`±0.35 rad` during stand-up, `±0.15 rad` during upright hold)
- **Footprint**: `74 -> 64 -> 64 -> 22` (`tanh`) = **10,390** weights + **148** norm stats = **10,538** `f32` values (`~41 KB` flash, `< 200 µs` Cortex-M33F)
