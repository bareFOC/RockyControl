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
