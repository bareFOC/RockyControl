# FishyServo Hardware, Addressing & Kinematic Reference (`RockyControl/firmware-humanoid`)

This document captures the FishyServo (`STM32H503KBU6`) servo controller hardware specification, host bus addressing architecture (`I2C2` / `I3C2`), and Rocky humanoid joint/kinematic mappings.

---

## 1. Board Hardware Specification (`FishyServo`)

- **MCU**: `STM32H503KBU6` (Arm Cortex-M33, up to 250 MHz, 128 KB Flash, 32 KB SRAM, UFQFPN-32)
- **Motor Drivers**: Dual TI `DRV8411ARTE` (4 independent H-bridge channels `A`, `B`, `C`, `D` with integrated low-side current sense)
  - `ripropi_ohms = 1000.0`, `vbus_adc_pin = PB1` (`ADC1_INP1`, `10 kΩ / 2.7 kΩ` divider, `vbus_divider_scale = 4.703704`)
  - Channel mapping (`barefoc.cfg` / `HARDWARE.md`):
    - Motor 0 (`Channel D`): `PA9` / `PB0`, current ADC `PA5`
    - Motor 1 (`Channel B`): `PA8` / `PB15`, current ADC `PA3`
    - Motor 2 (`Channel C`): `PA6` / `PA7`, current ADC `PA4`
    - Motor 3 (`Channel A`): `PA15` / `PB5`, current ADC `PA2`
- **Local Sensor Bus (`I2C1`)**: `PB6` (`I2C1_SCL`, AF4) / `PB7` (`I2C1_SDA`, AF4), `2.7 kΩ` external pull-ups to `3.3 V`, `TMAG5273` 3D Hall magnetic sensors (`s0..s2` / `s3`).
- **Status LEDs**: `PA0` (`LED_B`, active low), `PA1` (`LED_R`, active low).
- **Debug / UART**: `PA13` (`SWDIO`), `PA14` (`SWCLK`); `PA11` (`USART1_RX` TP2), `PA12` (`USART1_TX` TP1).
- **Host Communication Bus (`PB3` / `PB4`)**:
  - `PB3` = Host `SCL`: **`I2C2_SCL` (AF8)** and **`I3C2_SCL` (AF3)**
  - `PB4` = Host `SDA`: **`I2C2_SDA` (AF8)** and **`I3C2_SDA` (AF3)**
  - Both `I2C2` and `I3C2` share the exact same physical `PB3`/`PB4` pins on the PCB.

---

## 2. How Boards Are Addressed (`BareBoot` + `BareFOC`)

### 2.1 Memory & Bootloader Handoff
- **Flash Layout (`STM32H503KB`)**:
  - `BareBoot` bootloader: `0x0800_0000 .. 0x0800_3FFF` (Sectors 0–1, 16 KB)
  - `BareFOC` application: `0x0800_4000` (`APP_BASE`, Sector 2+)
- **Cross-Reset Mailbox (`0x2000_7FE0`)**:
  - `SoftResetMailbox` passes `dynamic_node_id` and `bus_type` across soft resets between `BareBoot` and `BareFOC`.
  - Sending `0xF0` (1-byte I3C strobe / `0xF000` write) to an active `BareFOC` node writes `SoftResetMailbox` with the node's active address and resets into `BareBoot`.
- **3-Tier Node ID Resolution in `BareFOC`** (`bareFOC/src/runners/dc/mod.rs`):
  1. **Tier 1 (`SoftResetMailbox` @ `0x2000_7FE0`)**: If valid (`0x08..=0x77`), adopts `dynamic_node_id` and persists it to `NVM FlashStorage`.
  2. **Tier 2 (`NVM FlashStorage`)**: On cold boot / brownout, loads `boot_table.node_id()` from flash.
  3. **Tier 3 (`derive_uid_node_id`)**: Deterministic fallback from the 96-bit STM32 UID.

### 2.2 Bus Modes
- **Pure I2C Static Mode (`I2C2` on `PB3/PB4` AF8, or `I3C2` with `DAVAL=0` + `static_addr`)**:
  - Each servo stores its persistent 7-bit address (`0x08..=0x77`) in flash.
  - On cold boot or brownout recovery, the node immediately responds at its static address without `ENTDAA` or `RSTDAA`.
- **I3C Dynamic Mode (`I3C2` on `PB3/PB4` AF3)**:
  - Cold-boot `BareFOC` (`!mailbox_valid`) starts with `I3C2_DEVR0.DAVAL = 0` and waits for `ENTDAA` (`0x07`) from the controller.
  - Note: `STM32H503` `I3C2_EPIDR` (`0x4400_30D4`) only has **4 writable bits (`[15:12]`)** (`16` unique PIDs), so `ENTDAA` on `>16` nodes on one bus causes PID collisions; use **static I2C (`I2C2`)** or **`SETDASA` (`0x87`)** when scaling to 28–30 nodes.

---

## 3. Rocky Humanoid Bus & Address Map

### 3.1 Recommended 2-Bus Static I2C Split (28 Active Joints: Upper vs. Lower Body)
Splitting into **Bus 0 (Lower Body, 14 joints)** and **Bus 1 (Upper Body, 14 joints)** uses globally unique 7-bit addresses (`0x10..=0x53`, avoiding `0x00..=0x07`, `0x78..=0x7F`, and `0x3E/0x5E/0x6E/0x76`):

| Bus | Subsystem | 7-Bit Addr | Joint Name (`humanoid.rs` Index) |
| :--- | :--- | :--- | :--- |
| **Bus 0** (Lower Body) | **Right Leg (7)** | `0x20 – 0x26` | `0x20` `r_hip_pitch` (1), `0x21` `r_hip_roll` (2), `0x22` `r_hip_yaw` (3), `0x23` `r_knee_pitch` (4), `0x24` `r_ankle_roll` (5), `0x25` `r_ankle_pitch` (6), `0x26` `r_toe_pitch` (7) |
| **Bus 0** (Lower Body) | **Left Leg (7)** | `0x10 – 0x16` | `0x10` `l_hip_pitch` (8), `0x11` `l_hip_roll` (9), `0x12` `l_hip_yaw` (10), `0x13` `l_knee_pitch` (11), `0x14` `l_ankle_roll` (12), `0x15` `l_ankle_pitch` (13), `0x16` `l_toe_pitch` (14) |
| **Bus 1** (Upper Body) | **Waist (3)** | `0x30 – 0x32` | `0x30` `waist_yaw` (0), `0x31` `waist_roll` (15), `0x32` `waist_pitch` (16) |
| **Bus 1** (Upper Body) | **Head (3)** | `0x34 – 0x36` | `0x34` `head_roll` (17), `0x35` `head_pitch` (18), `0x36` `head_yaw` (19) |
| **Bus 1** (Upper Body) | **Right Arm (4)** | `0x40 – 0x43` | `0x40` `r_shoulder_pitch` (20), `0x41` `r_shoulder_roll` (21), `0x42` `r_shoulder_yaw` (22), `0x43` `r_elbow_pitch` (23) |
| **Bus 1** (Upper Body) | **Left Arm (4)** | `0x50 – 0x53` | `0x50` `l_shoulder_pitch` (24), `0x51` `l_shoulder_roll` (25), `0x52` `l_shoulder_yaw` (26), `0x53` `l_elbow_pitch` (27) |

### 3.2 Legacy 4-Bus `SERVO_ENDPOINTS` (`crates/rk-robot-profile/src/generated/humanoid.rs`)
The generated humanoid profile currently maps indices `0..=27` across `bus_id 0..=3` using `0x20..=0x27` (plus spare indices `28..=35` on `bus_id 0` at `0x3C..=0x43`):
- `bus_id: 0`: `0x20` (idx 0 `waist_yaw`), `0x21..=0x25` (idx `15..=19` waist/head), `0x3C..=0x43` (idx `28..=35` spare)
- `bus_id: 1`: `0x20..=0x26` (idx `1..=7` right leg)
- `bus_id: 2`: `0x20..=0x26` (idx `8..=14` left leg)
- `bus_id: 3`: `0x20..=0x27` (idx `20..=27` right & left arms)

---

## 4. Kinematic Information

### 4.1 On-Board Servo Kinematics (`barefoc.cfg`)
Each FishyServo board supports 4 independent `1dof` kinematic channels (`j0..j3` mapped 1:1 to `motor 0..3` and `sensor 0..3`), with default safety limits `max_voltage = 6.0 V`, `max_current = 2.0 A`, `max_velocity_rad = 50.0 rad/s`.

### 4.2 Rocky Humanoid Joint Kinematics (`crates/rk-robot-profile/src/generated/humanoid.rs`)
`JOINT_KIN` defines **36 kinematic entries** driven by **28 actuators (`0..=27`)**. Several knee and elbow joints use `mimic_scale = 0.5` / `-0.5` (4-bar / differential linkage coupling):

| Actuator Idx | Joint Name | `JOINT_KIN` Idx | Axis `[x, y, z]` | Origin `[x, y, z]` (m) | `MOTOR_TO_JOINT_RATIO` | `mimic_scale` |
|---:|:---|---:|:---|:---|---:|---:|
| `0` | `waist_yaw` | `1` | `[0, 0, 1]` | `[0.000, 0.000, 0.300]` | `1.0` | `1.0` |
| `1` | `r_hip_pitch` | `3` | `[0, 1, 0]` | `[0.000, 0.000, -0.080]` | `1.0` | `1.0` |
| `2` | `r_hip_roll` | `6` | `[1, 0, 0]` | `[0.000, -0.026, 0.000]` | `1.0` | `1.0` |
| `3` | `r_hip_yaw` | `11` | `[0, 0, 1]` | `[0.000, 0.000, 0.000]` | `1.0` | `1.0` |
| `4` | `r_knee_pitch` | `16`, `21` | `[0, 1, 0]` / `[0, -1, 0]` | `[0, 0, -0.088]` / `[0, 0, -0.020]` | `0.5` | `0.5` / `-0.5` |
| `5` | `r_ankle_roll` | `26` | `[1, 0, 0]` | `[0.003, 0.000, -0.090]` | `1.0` | `1.0` |
| `6` | `r_ankle_pitch` | `30` | `[0, 1, 0]` | `[-0.003, 0.000, 0.000]` | `1.0` | `1.0` |
| `7` | `r_toe_pitch` | `34` | `[0, 1, 0]` | `[0.029, 0.013, -0.016]` | `1.0` | `1.0` |
| `8` | `l_hip_pitch` | `4` | `[0, 1, 0]` | `[0.000, 0.000, -0.080]` | `1.0` | `1.0` |
| `9` | `l_hip_roll` | `7` | `[1, 0, 0]` | `[0.000, 0.026, 0.000]` | `1.0` | `1.0` |
| `10` | `l_hip_yaw` | `12` | `[0, 0, -1]` | `[0.000, 0.000, 0.000]` | `1.0` | `1.0` |
| `11` | `l_knee_pitch` | `17`, `22` | `[0, 1, 0]` / `[0, -1, 0]` | `[0, 0, -0.088]` / `[0, 0, -0.020]` | `0.5` | `0.5` / `-0.5` |
| `12` | `l_ankle_roll` | `27` | `[1, 0, 0]` | `[0.003, 0.000, -0.090]` | `1.0` | `1.0` |
| `13` | `l_ankle_pitch` | `31` | `[0, 1, 0]` | `[-0.003, 0.000, 0.000]` | `1.0` | `1.0` |
| `14` | `l_toe_pitch` | `35` | `[0, 1, 0]` | `[0.029, -0.013, -0.016]` | `1.0` | `1.0` |
| `15` | `waist_roll` | `2` | `[1, 0, 0]` | `[0.000, 0.000, 0.300]` | `1.0` | `1.0` |
| `16` | `waist_pitch` | `5` | `[0, 1, 0]` | `[0.000, 0.000, 0.000]` | `1.0` | `1.0` |
| `17` | `head_roll` | `13` | `[1, 0, 0]` | `[0.000, 0.000, 0.036]` | `1.0` | `1.0` |
| `18` | `head_pitch` | `18` | `[0, 1, 0]` | `[0.000, 0.000, 0.000]` | `1.0` | `1.0` |
| `19` | `head_yaw` | `23` | `[0, 0, 1]` | `[0.000, 0.000, 0.000]` | `1.0` | `1.0` |
| `20` | `r_shoulder_pitch` | `9` | `[0, 1, 0]` | `[0.000, 0.000, 0.044]` | `1.0` | `1.0` |
| `21` | `r_shoulder_roll` | `14` | `[1, 0, 0]` | `[0.000, -0.046, 0.000]` | `1.0` | `1.0` |
| `22` | `r_shoulder_yaw` | `19` | `[0, 0, 1]` | `[0.000, 0.000, 0.000]` | `1.0` | `1.0` |
| `23` | `r_elbow_pitch` | `24`, `28` | `[0, 1, 0]` | `[0, 0, -0.064]` / `[0, 0, -0.020]` | `0.5` | `0.5` / `0.5` |
| `24` | `l_shoulder_pitch` | `10` | `[0, 1, 0]` | `[0.000, 0.000, 0.044]` | `1.0` | `1.0` |
| `25` | `l_shoulder_roll` | `15` | `[1, 0, 0]` | `[0.000, 0.046, 0.000]` | `1.0` | `1.0` |
| `26` | `l_shoulder_yaw` | `20` | `[0, 0, -1]` | `[0.000, 0.000, 0.000]` | `1.0` | `1.0` |
| `27` | `l_elbow_pitch` | `25`, `29` | `[0, 1, 0]` | `[0, 0, -0.064]` / `[0, 0, -0.020]` | `0.5` | `0.5` / `0.5` |

- **Unactuated / Fixed `JOINT_KIN` entries (`actuator_index: None`)**: indices `0`, `8`, `32`, `33`.
- **Per-Joint Electrical & Mechanical Limits (`humanoid.rs`)**:
  - Active joints `0..=27`: `NM_PER_AMP = 0.25 N·m/A`, `MAX_TORQUE_NM = 0.25 N·m`, `MAX_VELOCITY_RAD_S = 8.0 rad/s`.
  - Spare slots `28..=35`: `NM_PER_AMP = 0.9 N·m/A`, `MAX_TORQUE_NM = 1.8 N·m`, `MAX_VELOCITY_RAD_S = 8.0 rad/s`.

---

## 5. Right Lower Leg (`0x21`) Bench Mapping & NVM Recovery Settings

Verified on hardware (`I2C2` static address `0x21`, `PB6` SCL / `PB7` SDA sensor bus):

### 5.1 Motor & Sensor Mapping (`0x21`)
| Motor Channel | Joint | Mapped Sensor (`TMAG5273`) | Notes |
| :--- | :--- | :--- | :--- |
| **Motor 0** | 2-DOF Ankle (Axis A) | `0x35` (`Sensor1`) | Coupled with Motor 2 (`CouplingMask = 0x08`); 3D sphere `||B|| = [8.13, 35.36] mT` |
| **Motor 1** | **1-DOF Toe Joint** | **`0x22` (`Sensor0`)** | Verified via `±4.8 V` sweep (`160.63 deg` travel) |
| **Motor 2** | 2-DOF Ankle (Axis B) | `0x35` (`Sensor1`) | Coupled with Motor 0 on 2-DOF ankle (`CouplingMask = 0x08`) |
| **Motor 3** | Unused | — | No motor connected (`0.0 mA`) |

### 5.2 Saved `BareFOC` NVM Settings (`0x21`)
If `BareFOC` NVM (Sector 15) is reset/erased on `0x21`, restore these MultiBus registers and trigger `SaveConfig` (`0x02E8 = 0x55`):
- **`Sensor0BusAddr`:** `0x22`
- **`Sensor1BusAddr`:** `0x35`
- **`SensorMap` (4 bytes):** `[1, 0, 1, 3]` (`Motor 0 → Sensor 1`, `Motor 1 → Sensor 0`, `Motor 2 → Sensor 1`, `Motor 3 → Sensor 3`)
- **`CouplingMask` (`0x02EC`):** `0x08` (2-DOF coupled pair: Motors 0 & 2)
- **`BoundaryEnabled` (`0x0290`):** `1` (2-DOF `BoundaryLut2D` populated via `CalibCommand = 9`)

### 5.3 1-DOF Toe Joint Calibration (`Motor 1 ↔ 0x22`)
- **Topmost (`+4.8 V`):** `-3.3227 rad` (`-190.37 deg`)
- **Center:** `-4.7244 rad` (`-270.69 deg`)
- **Lowermost (`-4.8 V`):** `-6.1261 rad` (`-351.00 deg`)
- **Total travel:** `2.8034 rad` (`160.63 deg`)

### 5.4 2-DOF Ankle Joint Calibration (`Motors 0 & 2 ↔ 0x35`)
Calibrated via `CalibCommand = 9` (`prog = 16/16`, `BoundaryEnabled = 1`, `margin = 0.0200 rad`):
- **Center:** `(+137.01, -123.99) deg`
- **Swept Range:** `alpha = [+59.66, +161.95] deg` (span `102.30 deg`), `beta = [-149.17, -58.83] deg` (span `90.34 deg`)
- **Magnetic Field Magnitude:** `||B|| = [8.13, 35.36] mT`

### 5.5 2-DOF Closed-Loop Control, Slew Limiting & Recovery Notes (`0x21`)
- **Native Joint Slew-Rate Limiter (`step_2dof_pair`):** Controlled via `OuterPidAlpha_Lim` (`0x01B4`) and `OuterPidBeta_Lim` (`0x01C8`) in `rad/s` (`0.0` disables slew limiting; `1.50 rad/s` used for half-speed endurance testing).
- **Brushed DC Stiction & Deadband (`ControlMode = 2`):** `foc.rs` configures `joint_deadband = 0.04 rad` and `stiction_ff = 3.2 V` to overcome the `~3.8 V` geared-motor breakaway threshold outside the deadband while coasting inside it.
- **Software Overcurrent Trip:** Scaled to `(CurrentLimit * 1000.0).max(600.0) mA` via register `0x00F0` (`CurrentLimit`).
- **Soft-Reboot `TMAG5273` I2C Lockup Note:** Soft-rebooting `0x21` via BareBoot (`0x0063 = 0xF0` followed by `COMPLETE 0x15`) can leave the internal `TMAG5273` I2C sensor bus (`0x22` / `0x35`) unresponsive (`B = (0.000, 0.000, 0.000) mT`, `||B|| = 0.000 mT`). Power-cycle `0x21` to recover sensor readings before running closed-loop control.

### 5.6 Manual Ground-Truth Reference Data (`0x21`, 2026-12-22)
Manually positioned with motors disarmed (`Sensor0BusAddr = 0x35`, `Sensor1BusAddr = 0x22`, `SensorMap = [0, 1, 0, 0]`, 10–12 valid `TMAG5273` samples averaged per pose):

| Pose | `alpha` (`α`) | `beta` (`β`) | `B = (Bx, By, Bz)` (mT) | `||B||` (mT) | `n` |
| :--- | ---: | ---: | :--- | ---: | ---: |
| **`Center`** | `+93.61 deg` | `-94.82 deg` | `(+14.42, -10.78, -0.91)` | `18.02` | `10` |
| **`PitchForward`** | `+66.34 deg` | `-72.41 deg` | `(+5.71, -8.18, +2.73)` | `10.35` | `11` |
| **`PitchBackward`** | `+105.19 deg` | `-173.99 deg` | `(+22.53, -0.97, -6.17)` | `23.38` | `12` |
| **`RollRight`** | `+173.54 deg` | `-141.13 deg` | `(+3.00, -21.36, -26.50)` | `34.17` | `12` |
| **`RollLeft`** | `+80.45 deg` | `-72.49 deg` | `(+9.74, -4.94, +1.62)` | `11.04` | `12` |

- **Ground-Truth Bounds:** `alpha = [+66.34, +173.54] deg` (span `107.21 deg`), `beta = [-173.99, -72.41] deg` (span `101.58 deg`).
- **Bounding-Box Midpoint:** `alpha = +119.94 deg`, `beta = -123.20 deg` (note: physical neutral `Center` sits near `Bz = -0.91 mT`, skewed from the midpoint due to `atan2` projection nonlinearity).
- **1-DOF Toe Verified Endpoints (`Motor 1 ↔ 0x22`, `±4.5 V`):** `min = -6.2308 rad` (`-357.00 deg`, `566.4 mA`), `max = -3.4143 rad` (`-195.63 deg`, `214.4 mA`), total span `2.8165 rad` (`161.37 deg`), center `-4.8226 rad` (`-276.31 deg`).

#### Auto-Calib Verification (`autonomous_2d.rs` Fixes, `task-6413` & `task-6420`)
After fixing `StarPullIn` (closed-loop toward `star_center` via `perim_inv`), `.max(r_cur)` sector binning, `2.5 s` `StarProbe` timeout, and bounding-box midpoint recentering (`barefoc-core/src/kinematics/calibration/autonomous_2d.rs`, `89,816 B` image):
- **Auto LUT Center:** `(+121.52, -104.80) deg` (vs. manual midpoint `(+119.94, -123.20) deg`, error `(+1.6, +18.4) deg`).
- **Auto 16-Ray LUT (deg):** `[66.7, 66.7, 66.7, 66.7, 66.7, 66.7, 58.0, 58.0, 58.0, 58.0, 58.0, 58.0, 58.0, 58.0, 69.1, 66.7]`.
- **vs. Manual 5-Pose Reference:** `PitchForward` `-5.9 deg`, `PitchBackward` `-13.0 deg`, `RollRight` `+5.6 deg`, `RollLeft` `+5.8 deg`.
- **vs. Manual 3-Rotation Trace (`493` samples, rays `11–14`):** Ray `11` (`154` hits) `-16.3 deg`, Ray `12` (`79` hits) `-5.8 deg`, Ray `13` (`168` hits) `-7.8 deg`, Ray `14` (`68` hits) **`-0.2 deg`**.

---

## 6. Torso 2-DOF (`0x26`) & Hip/Bottom (`0x25`) Bring-Up Notes (2026-12-25)

### 6.1 Torso Board (`0x26`, 2 Motors + 1 `TMAG5273 @ 0x35`)
- **Active Motor Pair:** Motors **`1` & `2`** (`CouplingMask = 0x04`, `Sensor0BusAddr = 0x35`, `SensorMap = [0, 0, 0, 0]`). Motors `0` and `3` are unused (`0.0 mA`).
- **Firmware Fix (`bareFOC/src/runners/foc.rs`):** Raised the 2-DOF `TMAG5273` magnitude guard from `xyz[3] < 75.0` to **`xyz[3] < 160.0` mT**, because the torso magnet produces `||B|| = [37.7, 85.6] mT` (up to `127.6 mT` peak in raw sweep).
- **Manual Ground-Truth LUT (`927` clean samples, `14/16` sectors visited):**
  - **Alpha Bounds:** `[-35.97, +49.82] deg` (span `85.80 deg`)
  - **Beta Bounds:** `[-48.83, +41.26] deg` (span `90.09 deg`)
  - **Midpoint Center:** `(+6.93, -3.78) deg`
  - **16-Ray LUT (deg, rays `0` & `10` interpolated):** `[37.2, 26.1, 31.9, 46.9, 45.5, 45.9, 38.4, 41.9, 42.9, 44.3, 46.6, 48.8, 45.8, 49.9, 48.2, 48.2]`
  - Saved to `0x26` NVM (`BoundaryEnabled = 1`, `SaveConfig = 0x55`).
- **Supply Note:** Dual-motor `(+5.0, +5.0) V` pulses sagged the `5 V` rail (`VBUS = 4.26 V`) and caused a transient `BusNak`; keep torso drive `<= 4.20 V` on the `5 V` bench rail.
- **Auto-Calibration Fixes & Refactored Build (`89,976 B <= 90,112 B`, `1406/1406` BareBoot ACKs in `10.8 s`):**
  - `bare-bsp/src/codegen.rs`: Emits `SENSOR_BUS_{SCL,SDA}_{PORT,PIN}`.
  - `barefoc-hal/barefoc-stm32/src/i2c_bus.rs`: Added `Stm32I2cBusControl::clear_stuck_sda(...)` (9 open-drain SCL pulses + STOP) so soft-rebooted nodes recover `TMAG5273 @ 0x35` with **no power cycle** (`VBUS = 5.19 V`, `HwErr = 0x00`, `B = [28.64, -20.33, 38.38, 52.02] mT`).
  - `barefoc-core/src/kinematics/calibration/autonomous_2d.rs`: Closed-loop `StarPullIn` via `perim_inv`, `.max(r_cur)` sector binning, `2.5 s` `StarProbe` timeout, bounding-box midpoint recentering, and `150 ms` `TAP_BLANK_US`. Host tests: `20 passed; 0 failed`.
  - `bareFOC/src/runners/foc.rs`: Sensor-slot matching for `is_2dof_sensor` (supports non-zero pairs like `(1, 2)`), `||B|| < 160.0 mT` guard, `(0.35 rad/s, 120 ms)` angle-only stall detection (`has_cs = false`, symmetric voltage mode via `VoltageLimit 0x00EC` / `CurrentLimit 0x00F0`).
- **Auto-Calib Verification (`CalibCommand = 9`, `80 ms` settle on `0x02A4` `RayIdx`):**
  - **`4.5 V / 1.5 A` (`task-6619`):** Center `(+7.09, -0.53) deg` (err `(+0.17, +3.25) deg`), `DiffMatrix = [0.3471, -0.3799, 0.3577, 0.4294]`, `Mean err = -5.92 deg`, `RMSE = 12.90 deg`, `Max |err| = 32.15 deg` (3 outliers: Ray `3`, `7`, `12`).
  - **`5.0 V / 2.5 A` + `fill_unvisited_linear` + min-radius guard (`task-6808`, `90,064 B`, `1408/1408` BareBoot ACKs, `21/21` host tests, saved to NVM):**
    - **Reference:** Combined `v1 + v2` manual ground truth (**`1,377` clean samples, `16/16` sectors visited**, Center `(+7.72, -5.67) deg`).
    - **Auto Center:** `(+6.86, -6.12) deg` (**error `(-0.86, -0.45) deg`** — sub-degree on both axes!).
    - **Auto `DiffMatrix`:** `[0.5166, -0.4941, 0.5191, 0.5670]` (`det = 0.5494`).
    - **Auto 16-Ray LUT (deg):** `[39.14, 34.94, 39.82, 44.71, 39.53, 34.34, 37.16, 39.98, 42.81, 43.85, 39.93, 42.96, 42.69, 42.71, 43.03, 43.34]`.
    - **vs. Combined `16/16` Manual Reference:** **`Mean err = -4.56 deg`**, **`RMSE = 5.88 deg`**, **`Max |err| = 11.33 deg`** (down from `12.90 deg` → `8.11 deg` → **`5.88 deg`**; zero outliers, zero flat plateaus).
    - Saved to `0x26` NVM (`0x0370 = 0x55`).
  - **Host Register Read Note:** `0x02A4` (`RayIdx`) requires `>= 50–80 ms` settle before reading `0x02A8` (`RayVal`), and `0x0158` (`MotorSelect`) requires `>= 50–60 ms` settle before writing per-motor registers (`0x000C`/`0x0010`/`0x00EC`/`0x00F0`).
- **Bench Hardware Diagnostic (`M2` Binding / Rail Sag):**
  - Single-motor pulse (`3.5 V`, `0.7 s`, `60 ms` `MotorSelect` settle): `M1` moved **`15.2 deg`** (`VBUS = 5.03 V`), while `M2` moved only **`3.1 deg`** (`VBUS = 4.74 V`, nearly 3x the sag). `M0` had zero motion (`VBUS = 5.18 V`).
  - Dual-motor closed-loop tracking (`4.5 V / 1.5 A`, `Mode = 2`) sagged `VBUS` to `4.19–4.23 V` (`HwErr = 0x01`), constraining motion to a 1D diagonal `(+51.4, -15.6) <-> (+25.7, -48.6) deg` (`mean err = 45.42 deg`). Motors disarmed after test.
  - Note: Host `ControlMode = 0` (`torque`) drives unipolar (same direction for `+3.5 V` and `-3.5 V`); on-MCU `CalibCommand = 9` avoids this by forcing `TorqueControlType::voltage` inside `enter_calibration_probe`.

### 6.2 Hip / Bottom Board (`0x25`, 3 Motors / 3 Joints)
- Flashed with `BareFOC` (`model = 0x0400`, `VBUS = 5.13–5.14 V`).
- Currently reports **`ScanSensorCount = 0`** on `I2C1` (`PB6`/`PB7`) — sensor FPC/wiring pending check.
