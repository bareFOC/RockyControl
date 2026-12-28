# Tasks

## 1. Diagnostic Verification

- [x] 1.1 Log `WATCHDOG.REASON` (`TIMER` vs. `FORCE`) and `POWMAN.CHIP_RESET` via `defmt` at boot in `firmware-humanoid/rk-rp2350/src/main.rs` and verify the boot log prints reset cause on `if00`.
- [x] 1.2 Add `embassy_time::Instant` entry/exit duration logging around `Rp2350I2cMaster::transaction` in `firmware-humanoid/rk-rp2350/src/hardware_i2c.rs` and capture a `CMD_SCAN_SENSORS` / bootloader-strobe drop event to confirm stall duration and reset cause.

## 2. Bounded-Deadline Synchronous `Rp2350I2cMaster`

- [x] 2.1 Replace the unbounded `HalI2c::transaction` calls in `Rp2350I2cMaster` (`hardware_i2c.rs`) with a synchronous PAC `DW_apb_i2c` polling loop enforcing `5–10 ms` (control) and `15–25 ms` (passthrough) deadlines via `Instant::now()`.
- [x] 2.2 Implement `DW_apb_i2c` `RESETS` peripheral reset + re-init + `bus_clear()` on deadline expiry, returning `PioError::Timeout`, and verify `PioPassthroughBus` maps it to `StatusCode::BusTimeout`; verify `cargo check --features usb-cdc,i2c-servo-bus,passthrough` in `firmware-humanoid/rk-rp2350` passes.

## 3. Bench & Cross-Repo Verification

- [x] 3.1 Re-run the `CMD_SCAN_SENSORS` and bootloader-strobe-under-polling reproduction recipes from `reports/BRIDGE_USB_DROP_RESET_STORMS.md` and verify zero USB drops / zero MCU watchdog resets (`BusTimeout` returned promptly).
- [ ] 3.2 Coordinate companion target-side `I2C_CR1.NOSTRETCH` / ISR priority fix on FishyServo STM32H503 (`bareFOC`) and host reconnect parity in `bareboot-passthrough`.
