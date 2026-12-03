# Proposal

## Why

The `RockyControl` firmware (`rk-rp2350` and `rk-esp32p4`) currently drives `FishyServo` joints using custom PIO I3C (`ENTDAA`/`RSTDAA`), which hits the `STM32H503` 4-bit `I3C2_EPIDR` (`16` PID) collision limit at 28–30 nodes and requires `ENTDAA` recovery on every brownout. Moving Rocky's 28-joint humanoid architecture to **two native hardware I2C buses** (Bus 0 = Lower Body `0x10..=0x26`, Bus 1 = Upper Body `0x30..=0x53`) with static addressing eliminates PID collisions, simplifies target recovery, and pairs directly with the `bareboot-native-i2c-static-addressing` change in `bareFOC`.

## What Changes

- **Native Hardware I2C Master Transport**: Add a compile-time selectable hardware I2C master driver (`400 kHz – 1 MHz` Fm+, implementing `PioI3c` / `I2cTransport` without `ENTDAA`/`RSTDAA`, plus 9-clock SCL bus-clear recovery) in `rk-rp2350` and `rk-esp32p4` alongside existing PIO I3C.
- **2-Bus Humanoid Static Address Map**: Update `crates/rk-robot-profile/src/generated/humanoid.rs` (`SERVO_ENDPOINTS`) to map all 28 active humanoid joints across Bus 0 (Lower Body: `0x10..=0x16` right leg, `0x20..=0x26` left leg, with bench boards at `0x20` and `0x21`) and Bus 1 (Upper Body: `0x30..=0x32` waist, `0x34..=0x36` head, `0x40..=0x43` right arm, `0x50..=0x53` left arm).
- **Pipelined 200 Hz Bus Scheduling**: Write all nodes on a bus before reading feedback so 14 nodes per bus fit inside the `5 ms` (`200 Hz`) control loop without `N * 400 us` per-node stalls.

## Capabilities

### Modified Capabilities
- `multibus-servo-transport`: Add compile-time selectable native hardware I2C master transport (`400 kHz – 1 MHz`) with 9-clock SCL bus-clear recovery and pipelined `WR`/`RD` scheduling for static-addressed servos.
- `robot-profiles`: Update the humanoid `SERVO_ENDPOINTS` table to the 2-bus Lower Body (`Bus 0`, `0x10..=0x26`) / Upper Body (`Bus 1`, `0x30..=0x53`) static I2C address map.

## Impact

- `crates/rk-robot-profile/src/generated/humanoid.rs`
- `crates/rk-multibus/src/passthrough.rs` (skip `ENTDAA` in pure-I2C builds)
- `firmware-humanoid/rk-rp2350/src/` (`i3c_simplefoc.rs`, `passthrough.rs`, hardware I2C driver)
- `firmware-humanoid/rk-esp32p4/src/` (hardware I2C master buses)
- `firmware-humanoid/hardware_fishyservo.md` (already documented)
