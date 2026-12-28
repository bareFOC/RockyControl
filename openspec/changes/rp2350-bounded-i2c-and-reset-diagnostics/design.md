# Design

## Context

See `proposal.md` and `reports/BRIDGE_USB_DROP_RESET_STORMS.md`. `Rp2350I2cMaster` (`rk-rp2350/src/hardware_i2c.rs`) implements the synchronous `PioI3c` trait used by both the 200 Hz control hook and `with_passthrough_buses` (`rk-rp2350/src/i3c_simplefoc.rs:100`), which temporarily takes transports out of `I3C_STATE` for the duration of a synchronous closure.

## Goals / Non-Goals

**Goals:**
- Confirm watchdog vs. panic/brownout and reconcile 390–498 ms latencies via boot reset-reason telemetry and transaction-duration logging.
- Cap every `Rp2350I2cMaster` transaction to a hard monotonic deadline (`5–10 ms` control, `15–25 ms` passthrough) while keeping `PioI3c` synchronous.
- Reset `DW_apb_i2c` cleanly via `RESETS` + re-init + `bus_clear()` on timeout.

**Non-Goals:**
- Dual blocking/async `embassy_rp::i2c` driver ownership or `select`-based cancellation across `with_passthrough_buses`.
- Implementing STM32H503 `CR1.NOSTRETCH` or host `bareboot-passthrough` changes inside `RockyControl` (handled in `bareFOC`).

## Decisions

### 1. Bounded-deadline synchronous PAC `DW_apb_i2c` loop instead of async `I2c` + `select`
- **Choice:** Keep one synchronous `Rp2350I2cMaster` and implement a PAC-level `DW_apb_i2c` (`I2C0`/`I2C1`) polling loop checked against `embassy_time::Instant::now()`.
- **Alternative rejected:** Splitting blocking (control) and async (passthrough) `embassy_rp::i2c` with `select`—which causes peripheral ownership conflicts, leaks `I3C_STATE` as `None` on future drop inside `with_passthrough_buses`, leaves `DW_apb_i2c` silicon mid-transfer on cancel, and leaves the 200 Hz control path exposed to 250 ms resets.

### 2. Peripheral `RESETS` pulse + re-init + `bus_clear()` on timeout
- **Choice:** On deadline expiry, toggle the `I2C0`/`I2C1` bit in `RESETS`, re-apply clock/enable configuration, run `bus_clear()` (9 SCL pulses + STOP), and return `PioError::Timeout`.
- **Rationale:** Stopping a poll loop without resetting `DW_apb_i2c` can leave TX FIFO bytes or an active `START` wedged in silicon.

## Risks / Trade-offs

- **Target holding SCL low physically blocks `bus_clear()`** → `Rp2350I2cMaster` still returns `BusTimeout` in ≤25 ms (preventing USB drops and watchdog resets), while full multi-node SCL isolation requires the companion STM32H503 `CR1.NOSTRETCH` / ISR priority fix in `bareFOC`.
