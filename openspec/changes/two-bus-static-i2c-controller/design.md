# Design: Two-Bus Static I2C Controller (`RockyControl`)

## Context

- `RockyControl` drives `FishyServo` joints via `rk-multibus` (`PioI3c` trait + `I2cTransport`).
- `rk-rp2350` currently uses `PIO2` I3C (`pio_i3c.rs`), while `rk-esp32p4` has native hardware I2C peripherals.
- Moving to 2 static I2C buses (`Bus 0` Lower Body: `0x10..=0x26`, `Bus 1` Upper Body: `0x30..=0x53`) removes `ENTDAA` / `RSTDAA` / 4-bit `EPIDR` collisions and supports 28 active humanoid joints at `400 kHz – 1 MHz`.

## Architecture

1. **Hardware I2C Master Adapter (`rk-rp2350` / `rk-esp32p4`)**:
   - Implements `rk_multibus::transport::PioI3c` on top of hardware `I2C` (`embassy_rp::i2c` / `esp_hal::i2c`) under a compile-time feature flag (e.g., `i2c-servo-bus` vs `i3c-servo-bus`).
   - Ignores `0x7E` CCCs and skips `ENTDAA` in `passthrough.rs::scan_i2c()` and `i3c_simplefoc.rs::exchange_joints()`.
   - Adds 9-clock SCL + STOP bus-clear recovery if SDA is stuck low after a target brownout.
2. **Pipelined 200 Hz Scheduling**:
   - In `exchange_joints()`, issue all command writes across the active bus first, then read all joint feedback frames across the bus so target ISR turnaround overlaps across nodes (`14` nodes fit comfortably inside `5 ms` at `1 MHz`).
3. **Humanoid Endpoint Map (`crates/rk-robot-profile/src/generated/humanoid.rs`)**:
   - Updates `SERVO_ENDPOINTS` to the 2-bus map documented in `firmware-humanoid/hardware_fishyservo.md` (`0x10..=0x26` on `Bus 0`, `0x30..=0x53` on `Bus 1`).
