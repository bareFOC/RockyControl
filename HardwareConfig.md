# RockyControl — Hardware Configuration & Joint Map

> Living reference for the humanoid robot's FishyServo (`STM32H503KB`) boards, TMAG5273 sensor slots, joint names, planes, zero offsets, and recovery notes.
> Last updated: **2026-12-31**

---

## 1. Bus & Sensor Conventions

- **Host Bridge**: ESP32-S3 USB-to-I2C passthrough (`host_bus`: `I2C2` on `PB3`/`PB4`, static 7-bit node addresses `0x20..=0x28`).
- **Sensor Bus**: `I2C1` on `PB6` (SCL) / `PB7` (SDA) running at **`100,000 Hz`** (`MB_SENSOR_BUS_FREQ_HZ` `0x021C`).
- **TMAG5273 Slot Ordering Convention** (consistent across all boards):
  - **`S0`** = TMAG5273 **A** (`0x35`)
  - **`S1`** = TMAG5273 **B** (`0x22`)
  - **`S2`** = TMAG5273 **C** (`0x78`)
  - **`S3`** = unused (`0x00`)
- **Angle Plane Selector** (`REG_SENSOR_ANGLE_PLANES` `0x0368`, indexed by sensor slot `[S0, S1, S2, S3]`):
  - `0` = `XY`, `1` = `YZ`, `2` = `XZ`
- **Active Firmware** (**8/8 online boards unified on guarded build — 2027-01-01!**):
  - **`0x21..=0x28` (all 8 online app boards)**: `fishyservo_latest_guarded.bin` (`78,360` bytes, `+11,752 B` headroom under `90,112 B`, built with `--no-default-features --features stm32h5,multibus,bootloader,kinematics-2dof,sensor-lut`). Includes `is_valid_i2c_sensor_addr` guard in `sensor_slot_config_hook` (`barefoc-comms` `bc8ce73`, `barefoc-hal` `ccabc89`), all 5 `ControlTable` overlap fixes, `sensor-lut`, `drv.params_mut().voltage_limit` 9 V fix (`max_voltage: 9.6`, `calib_max_voltage: 9.0`, `voltage_limit: 8.4`), `mag_slots()` fix, `clear_stuck_sda()` fix, `joint_names` sidecar, `REG_CALIBRATION_VALID = 0x28`, and `CMD_SET_ZERO` `0x03E4`.
  - **Host Bridge (`rk-esp32s3`)**: Flashed with **`bareboot-passthrough` v2** (`268,416 B`, `--features usb-cdc,i2c-servo-bus,passthrough`).
  - **Note**: `0x20` (`R_UpperLeg`) is still in BareBoot (`0x0503`) pending SWD recovery — passthrough writes time out deterministically at `0x08007FC0`.
  - **Post-Flash Check (2027-01-01)**: **8/8 online boards (`0x21..=0x28`)** flashed & CRC-verified on attempt 1 at **`7.27–7.37 V`**, **19/19 sensors live** (after fixing stale `0x28 S2=0x02 → 0x78`).

---

## 2. Board Inventory

| Addr | Board Name | FW Status | Sensors (`S0, S1, S2`) | `MB_SENSOR_MAP` (`0x0378`) | `PLANES` (`0x0368`) |
| :---: | :--- | :--- | :--- | :--- | :--- |
| `0x20` | `R_UpperLeg` | BareBoot (`0x0503`) — pending SWD | `0x35`, `0x22`, `0x78` | `[1, 0, 2, 255]` | `[0, 0, 0, 0]` |
| `0x21` | `R_LowerLeg` | `bareFOC` (`9V fix`) | `0x35`, `0x22`, — | `[0, 1, 255, 255]` | `[0, 0, 0, 0]` |
| `0x22` | `Chest` | `bareFOC` (`9V fix`) | `0x35`, `0x22`, — | `[0, 1, 255, 255]` | `[2, 2, 0, 0]` |
| `0x23` | `Hip` | `bareFOC` (`sensor-lut+9V`) | `0x35`, `0x22`, `0x78` | `[2, 1, 0, 255]` | `[2, 2, 1, 0]` |
| `0x24` | `L_UpperLeg` | `bareFOC` (`sensor-lut+9V`) | `0x35`, `0x22`, `0x78` | `[0, 2, 1, 255]` | `[0, 0, 0, 0]` |
| `0x25` | `R_UpperArm` | `bareFOC` (`0x0004`) | `0x35`, `0x22`, `0x78` | `[0, 2, 1, 255]` | `[2, 0, 2, 0]` |
| `0x26` | `Abdomen` | `bareFOC` (`0x0004`) | `0x35`, —, — | `[255, 0, 0, 255]` (`COUPLING=0x04`) | `[0, 0, 0, 0]` |
| `0x27` | `L_LowerLeg` | `bareFOC` (`9V fix`) | `0x35`, `0x22`, — | `[0, 1, 255, 255]` | `[0, 0, 0, 0]` |
| `0x28` | `L_UpperArm` | `bareFOC` (`0x0004`) | `0x35`, `0x22`, `0x78` | `[2, 0, 1, 255]` | `[0, 0, 0, 0]` |

---

## 3. Verified Joint-to-Sensor Mapping

### Upper Body (Verified 2026-12-30 & Saved to NVM)

| Board | Motor | Sensor Slot | Sensor Addr (Variant) | Joint Name (`REG_JOINTn_NAME`) | Observed Plane | Peak `\|ΔXYZ\|` |
| :--- | :---: | :---: | :--- | :--- | :---: | :---: |
| **`Chest` (`0x22`)** | `M0` | `S0` | `0x35` (A) | **`L_sh_pitch`** (`0x0338`) | `XZ` (`2`) | `43.49 mT` (**`MIN = -4.943`, `MAX = +0.620 rad`, `318.7°`**, `@7.4V` full-rail host-calib saved to NVM) |
| **`Chest` (`0x22`)** | `M1` | `S1` | `0x22` (B) | **`R_sh_pitch`** (`0x0344`) | `XZ` (`2`) | `51.46 mT` (moved `+3.665 → -2.599 rad`, `vbus_min = 7.13 V`; `1.1°` span in pass 2) |
| **`R_UpperArm` (`0x25`)** | `M0` | `S0` | `0x35` (A) | **`R_sh_roll`** (`0x0338`) | — | `71.69 mT` (**`MIN = -1.631`, `MAX = +0.576 rad`, `126.4°`**, `@9V` full-rail host-calib saved to NVM) |
| **`R_UpperArm` (`0x25`)** | `M1` | `S2` | `0x78` (C) | **`R_arm_yaw`** (`0x0344`) | — | `42.24 mT` (**`MIN = -0.998`, `MAX = +0.981 rad`, `113.4°`**, `@9V` full-rail host-calib saved to NVM) |
| **`R_UpperArm` (`0x25`)** | `M2` | `S1` | `0x22` (B) | **`R_elbow`** (`0x0350`) | `XY` (`0`) | `30.14 mT` (moved `-0.407 → -1.572 rad`, `0.1°` span in latest pass) |
| **`L_UpperArm` (`0x28`)** | `M0` | `S2` | `0x78` (C) | **`L_arm_yaw`** (`0x0338`) | — | `42.38 mT` (strong `8.91 → 7.42 V` surge, `raw = -0.191`, sensor bus needs check) |
| **`L_UpperArm` (`0x28`)** | `M1` | `S0` | `0x35` (A) | **`L_sh_roll`** (`0x0344`) | — | `65.65 mT` (**`MIN = -0.408`, `MAX = +1.422 rad`, `104.9°`**, `@8.4V` saved; strong `8.91 → 7.32 V` surge) |
| **`L_UpperArm` (`0x28`)** | `M2` | `S1` | `0x22` (B) | **`L_elbow`** (`0x0350`) | `XY` (`0`) | `22.78 mT` (`8.91 → 8.62 V` surge, `S1` reading `0.0 mT` — check sensor) |

### Torso & Lower Body (Pending Movement Verification)

| Board | Sensor Slot | Sensor Addr (Variant) | Status |
| :--- | :---: | :--- | :--- |
| **`Abdomen` (`0x26`)** | `S0` | `0x35` (A) | **2-DOF verified & swept**: **`M1`** (`PA8`/`PB15`) + **`M2`** (`PA6`/`PA7`), `COUPLING=0x04`, `SENSOR_MAP=[255,0,0,255]`, `M0`/`M3` unused & removed. Both `M1±` and `M2±` verified bidirectional. Full 2-DOF `auto_sweep` envelope: `Bx ∈ [-33.6, +32.7] mT`, `By ∈ [-21.5, +29.6] mT`, `Bz ∈ [+17.8, +87.1] mT`, `|B| ∈ [27.5, 87.1] mT` (`Vbus = 7.28–7.38 V`, `Iq ≈ 10–126 mA`). |
| **`Hip` (`0x23`)** | `S0, S1, S2` | `0x35`, `0x22`, `0x78` | **3/3 sensors LIVE (`44.7 / 43.4 / 49.1 mT`)**. **`M0 = Hip_Rot/waist_yaw → S2 (0x78 C, YZ)`**: **5-knot `SensorLut1D` verified & saved** (`-90.0° ↔ +90.0°`, `len=5`). **`M2 → S0 (0x35 A)`**: **`MIN = -0.207`, `MAX = +3.124 rad` (`190.9°`)** saved to NVM. **`M1 → S1 (0x22 B)`**: live (`raw = -3.022 ↔ -3.123 rad`, `5.8°` at `6.4 V` — needs higher voltage or free range). |
| **`R_UpperLeg` (`0x20`)** | `S0, S1, S2` | `0x35`, `0x22`, `0x78` | Pending SWD recovery & mapping |
| **`L_UpperLeg` (`0x24`)** | `S0, S1, S2` | `0x35`, `0x22`, `0x78` | **`SMAP=[0,2,1,255]` saved (`fishyservo_sensor_lut_latest.bin`, `78,264 B`)**. **`M0 = L_hip_roll → S0 (0x35 A, XY)`**: **`MIN = -3.858`, `MAX = -2.674 rad` (`67.9°`)** saved to NVM. **`M1 = L_hip_yaw → S2 (0x78 C)`**: `S2` read `0.0` (`vbus_min = 6.06 V`). **`M2 = L_knee → S1 (0x22 B, XY)`**: **`MIN = -1.959`, `MAX = -0.435 rad` (`87.3°`)** (`@7.4V` full sweep, saved to NVM). |
| **`R_LowerLeg` (`0x21`)** | `S0, S1` | `0x35`, `0x22` | **`S0 (0x35 A)` = `R_ankle` (2-DOF)** (`M0` `6.89 mT`, `M1` `9.61 mT`); **`S1 (0x22 B, XY)` = `R_toe`** (`128.51 mT` manual; motor `M2` disconnected — `M3` unused) |
| **`L_LowerLeg` (`0x27`)** | `S0, S1` | `0x35`, `0x22` | **`S0 (0x35 A)` = `L_ankle` (2-DOF)** (`M0` `1.75 mT` + `M2` `37 mA`); **`S1 (0x22 B, XY)` = `L_toe`** (`196.07 mT` manual, **`M1`** confirmed `192.44 mT`, `SMAP=[0,1,255,255]` saved) |

---

## 4. Key MultiBus Control & Recovery Registers

| Register | Offset | Type | Purpose |
| :--- | :---: | :--- | :--- |
| `MB_ANGLE` | `0x001C` | `f32` RO | Active angle (rad) after `SensorLut1D` & `zero_offset` |
| `MB_RAW_ANGLE` | `0x03CC` | `f32` RO | Unlinearized raw angle (rad) before LUT & `zero_offset` |
| `MB_ZERO_OFFSET` | `0x012C` | `f32` RW | Mechanical zero offset (rad) for `MB_MOTOR_SELECT` |
| `MB_MIN_POSITION_LIMIT` | `0x0108` | `f32` RW | Soft lower limit (rad) |
| `MB_MAX_POSITION_LIMIT` | `0x010C` | `f32` RW | Soft upper limit (rad) |
| `MB_MOTOR_SELECT` | `0x0158` | `u8` RW | Active motor slot (`0..3`) |
| `MB_SENSOR_BUS_FREQ_HZ` | `0x021C` | `u32` RW | Sensor I2C clock (`100000`) |
| `MB_SENSOR0..3_TYPE` | `0x0248 + 4*i` | `u8` RW | Sensor IC type (`2 = TMAG5273`) |
| `MB_SENSOR0..3_BUS_ADDR` | `0x0258 + 4*i` | `u8` RW | 7-bit I2C addr (`0x35`, `0x22`, `0x78`) |
| `REG_BOARD_NAME` | `0x0328` | `16B` RW | ASCII board name (15 chars + NUL) |
| `REG_JOINT0..3_NAME` | `0x0338 + 12*i` | `12B` RW | ASCII joint name (11 chars + NUL) |
| `REG_SENSOR_ANGLE_PLANES` | `0x0368` | `4B` RW | Per-slot plane (`0=XY`, `1=YZ`, `2=XZ`) |
| `MB_SAVE_CONFIG` | `0x0370` | `u8` WO | Write `0x55` to persist to Flash Sector 15 |
| `MB_SENSOR_MAP` | `0x0378` | `4B` RW | Motor→sensor slot map `[M0, M1, M2, M3]` |
| `REG_REBOOT_APP` | `0x03D0` | `u8` WO | Write `0xA5` for app soft-reset |
| `REG_I2C_PROXY_*` | `0x03D4..0x03E3` | RW | Direct downstream I2C sensor passthrough |
| `MB_CURRENT_Q` | `0x0068` | `f32` RO | Measured DC motor current (**mA**, `get_current_magnitude() * 1000.0`) |
| `MB_PRESENT_BUS_VOLTAGE` | `0x0118` | `f32` RO | Supply bus voltage (V) |
| `MB_CALIB_CMD` | `0x0208` | `u8` RW | `2 = Abort`, `9 = 2-DOF auto_sweep` (requires `calib-2d` feature) |
| `MB_CALIB_PROBE_LIMIT` | `0x020C` | `f32` RW | Calibration probe voltage/current ceiling |
| `MB_CALIB_2D_RAY_PROGRESS` | `0x02AC` | `u8` RO | `sweep_populated_count()` (polar sectors filled during 2-DOF sweep) |
| `MB_MAG_SLOT0..3` | `0x0380..0x03BF` | `f32[4]` RO | Physical sensor slot `S0..S3` `[Bx, By, Bz, |B|]` mT (fixed in `fishyservo_diet.bin`) |
| `REG_SET_ZERO_CMD` | `0x03E4` | `u8` WO | `1 = Manual Zero Here`, `2 = Midpoint Between Limits` |
