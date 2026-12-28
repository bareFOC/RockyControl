# Spec Delta

## Purpose

Ensures `rk-rp2350` never starves its cooperative executor or 250 ms hardware watchdog on a stalling or resetting I2C target, and logs self-describing boot reset telemetry.

## ADDED Requirements

### Requirement: Boot Reset-Reason Telemetry
At startup, `rk-rp2350` SHALL read and log `WATCHDOG.REASON` (`TIMER` vs. `FORCE`) and `POWMAN.CHIP_RESET` via `defmt` so watchdog resets, software-forced resets, and brownout/power-on resets are distinguishable in bench logs.

#### Scenario: Watchdog reset logged at boot
- **WHEN** `rk-rp2350` boots following a hardware watchdog timeout
- **THEN** startup telemetry logs `WATCHDOG.REASON` with `TIMER` set and `POWMAN.CHIP_RESET` status

### Requirement: Bounded-Deadline Synchronous I2C Transactions
`Rp2350I2cMaster` SHALL enforce a monotonic per-transaction deadline on all `DW_apb_i2c` operations (`5–10 ms` on the 200 Hz control path, bounded well below the 250 ms hardware watchdog on passthrough — calibrated ≤100 ms so legitimate slave clock-stretch windows such as STM32H5 sector erase complete or fail cleanly rather than aborting mid-frame) without awaiting across `with_passthrough_buses`.

#### Scenario: Stretching or wedged target times out without watchdog reset
- **WHEN** a downstream I2C target stalls a transaction beyond the configured deadline (for example during a 2 s sensor scan or mid-byte reset)
- **THEN** `Rp2350I2cMaster` aborts within the deadline, returns `PioError::Timeout` (`BusTimeout` over passthrough), and keeps `control_task`, USB, and the 250 ms watchdog alive

#### Scenario: Control path isolates faulty actuator
- **WHEN** a single servo stalls during a 200 Hz control cycle
- **THEN** the transaction times out in ≤10 ms and faults that actuator without triggering a full-MCU watchdog reset

### Requirement: Deterministic DW_apb_i2c Timeout Recovery
On transaction deadline expiry, `Rp2350I2cMaster` SHALL reset the `DW_apb_i2c` peripheral via `RESETS`, re-initialize controller configuration, and run `bus_clear()` before returning `PioError::Timeout`.

#### Scenario: Subsequent transactions succeed after timeout
- **WHEN** a transaction times out and the target releases the bus
- **THEN** the next transaction to that node or any sibling node on the same bus completes normally
