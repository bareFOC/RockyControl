# Proposal

## Why

On bench hardware, `rk-rp2350` (`usb-cdc,i2c-servo-bus,passthrough`) drops its USB CDC interfaces and re-enumerates whenever a downstream FishyServo target stretches SCL or resets mid-transaction (e.g., during `CMD_SCAN_SENSORS` or Katapult `COMPLETE`/bootloader strobe). `Rp2350I2cMaster::transaction` delegates to `embassy_rp::i2c::I2c<_, Blocking>`, which has no internal deadline—stalling the cooperative Embassy executor for >250 ms until `HW_WATCHDOG_TIMEOUT_MS` (250 ms) resets the MCU. Splitting blocking vs. async I2C drivers across control and passthrough would introduce peripheral ownership conflicts, break `with_passthrough_buses` cancellation safety, leave `DW_apb_i2c` silicon wedged on timeout, and leave the 200 Hz control path unprotected.

## What Changes

- **Diagnostic telemetry first:** Log RP2350 boot reset reason (`WATCHDOG.REASON` `TIMER` vs. `FORCE` and `POWMAN.CHIP_RESET`) and instrument `Rp2350I2cMaster::transaction` duration around `CMD_SCAN_SENSORS` and bootloader strobes to confirm watchdog vs. panic/brownout and reconcile 390–498 ms host failure latencies.
- **Bounded-deadline synchronous `Rp2350I2cMaster`:** Replace the unbounded `embassy-rp` blocking `HalI2c::transaction` calls in `firmware-humanoid/rk-rp2350/src/hardware_i2c.rs` with a single synchronous PAC-level `DW_apb_i2c` polling loop checked against RP2350's monotonic timer:
  - `5–10 ms` deadline for the 200 Hz control path (isolates a single faulty actuator without tripping the 250 ms watchdog mid-stance).
  - `15–25 ms` deadline for passthrough (10x margin below the 250 ms watchdog).
  - On deadline expiry: pulse the `DW_apb_i2c` bit in `RESETS`, re-initialize the peripheral, run `bus_clear()`, and return `PioError::Timeout` (mapped to `StatusCode::BusTimeout`).
- **Cross-repo coordination (tracked outside `RockyControl`):**
  - Target-side STM32H503 `I2C2` `CR1.NOSTRETCH` / ISR priority & bootloader commit ACK ordering in `bareFOC` (`barefoc-stm32` / `bareBoot`) so a single servo cannot hold SCL low across a multi-node bus.
  - Host USB-identity reconnect + `OP_ENTER` parity in the neutral `bareboot-passthrough` crate (`bareboot-passthrough-unification` in `bareFOC`).

## Capabilities

### New Capabilities
- `rp2350-i2c-bus-resilience`: Boot reset-reason telemetry (`WATCHDOG.REASON`, `POWMAN.CHIP_RESET`) and bounded-deadline synchronous `DW_apb_i2c` transactions with deterministic `RESETS` recovery for `rk-rp2350`.

### Modified Capabilities
<!-- None in RockyControl; target-side STM32H503 NOSTRETCH and host reconnect parity live in bareFOC. -->

## Impact

- **`firmware-humanoid/rk-rp2350/src/main.rs`:** Boot-time `WATCHDOG.REASON` + `POWMAN.CHIP_RESET` defmt logging.
- **`firmware-humanoid/rk-rp2350/src/hardware_i2c.rs`:** Synchronous `DW_apb_i2c` deadline polling (`5–10 ms` control / `15–25 ms` passthrough), `RESETS` recovery + `bus_clear()`, `PioError::Timeout` mapping, and transaction-duration instrumentation.
- **`crates/rk-multibus/src/passthrough.rs`:** Ensure `PioError::Timeout` maps cleanly to `StatusCode::BusTimeout`.
- **Non-Goals:** Splitting `Blocking` vs. `Async` `embassy_rp::i2c` drivers across control and passthrough, or raising `HW_WATCHDOG_TIMEOUT_MS` as a permanent fix.
