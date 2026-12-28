# Rocky Bridge USB Drops Under Reset Storms — Analysis Report

**Date:** 2026-12-08
**Status:** Observed repeatedly on bench hardware; root cause narrowed to blocking I2C stalls starving the 250 ms watchdog (pending boot reset-reason + transaction-duration confirmation)
**Scope:** `rk-rp2350` passthrough path (`usb-cdc` + `i2c-servo-bus` + `passthrough`), host tooling (`hil-runner`, `bareboot-cli`, Python passthrough clients)

## TL;DR

When a downstream servo target resets mid-transaction, or is busy for
>250 ms (e.g. its ~2 s sensor scan), the RP2350 bridge's USB CDC
interface drops and the device re-enumerates. Root cause: the
passthrough task performs downstream I2C through the **blocking**
embassy-rp HAL (`I2c<_, Blocking>`) from an async Embassy task. A
blocking transaction starves the cooperative executor, so the 200 Hz
control task misses its tick, the **250 ms hardware watchdog** is not
fed, and the MCU resets — presenting to the host as a USB drop
(`Broken pipe` / `EIO`, device re-enumeration). Hosts recover by
reconnecting to the same USB identity; no servo target is harmed, and
recovery is proven, but the bridge reset itself is the defect.

## Observed incidents (bench, 2026-12-08)

| # | Trigger | Host symptom | Timing |
|---|---------|--------------|--------|
| 1 | `CMD_SCAN_SENSORS` trigger; target firmware busy ~2 s in scan | `Broken pipe` mid-op (hil-runner debug) | op failed after 275–498 ms |
| 2 | Python Katapult flash: target `COMPLETE` → app reset | serial `EIO` on next write; Rocky re-enumerated (new USB device addr) | immediately after COMPLETE |
| 3 | Strobe target into bootloader while polling (lockout hunt T07/T12) | `in_waiting failed` (EIO) repeatedly across separate runs | within ~300 ms of reset |
| 4 | Bootloader-entry strobe during register probe (early session) | EIO; Rocky re-enumerated | on target reset |
| 5 | Same scan-trigger pattern in otherwise-passing hil-runner matrix runs | 1× `Broken pipe` per run, then recovered (reconnect + re-enter) | 275 ms / 390 ms / 498 ms after op start |

**Negative control:** 100 s of continuous SDA/SCL **clamp** fault
injection (injector board holding lines low in 5 s windows, 12 windows)
produced **zero** USB drops, zero host timeouts — bridge answered
`BusNak` promptly throughout (see §3). Drops correlate with
*target resets and long downstream transactions*, not with bus wedges.

## Mechanism (code path)

1. Host sends a passthrough frame; `usb_passthrough_task`
   (`rk-rp2350/src/usb_cdc.rs`) frames it and calls
   `passthrough::handle_frame` → `PassthroughServer` dispatch →
   `RpPassthroughBus::read/write/raw_*`
   (`rk-rp2350/src/passthrough.rs`).
2. Bus access goes through `with_passthrough_buses`
   (`rk-rp2350/src/i3c_simplefoc.rs:100`): transports are *taken* out
   of `I3C_STATE` under a brief critical section, the closure runs
   **outside** the critical section, transports are returned after.
   (This part is sound — interrupts are not held across transactions.)
3. The closure performs the downstream transaction via
   `PioPassthroughBus` → `Rp2350I2cMaster::transaction`
   (`rk-rp2350/src/hardware_i2c.rs:143`), which uses the **blocking**
   HAL: `I2c<'static, T, Blocking>` + `embedded_hal::i2c::I2c::transaction`
   (synchronous). Deliberate for the control path
   (`hardware_i2c.rs:13`: *"The blocking HAL driver is used
   deliberately: `PioI3c::transaction` is a synchronous trait called
   from the 200 Hz write hook, which must never await"*), but the
   passthrough path reuses the same synchronous trait from an
   **async** task.
4. Embassy tasks are cooperative on one executor thread. A blocking
   transaction — e.g. waiting on a slave that is clock-stretching
   through a 2 s sensor scan, or has vanished mid-transfer after a
   reset — **starves every other task**, including `control_task`.
5. The hardware watchdog (`HW_WATCHDOG_TIMEOUT_MS = 250`,
   `rk-fw-core/src/config.rs:12`) is fed only in `post_tick` after a
   clean control cycle (`rk-rp2350/src/main.rs:211`). No tick for
   250 ms ⇒ watchdog expiry ⇒ **MCU reset** ⇒ USB re-enumeration.
   Observed failure latencies (275–498 ms from op start) match
   "last tick ≤5 ms before op + 250 ms watchdog + USB teardown".

### Why clamps don't drop the bridge

`Rp2350I2cMaster::transaction` pre-checks line levels
(`hardware_i2c.rs:152`): if SDA/SCL are low it runs `bus_clear()`
(≤9 SCL pulses + STOP) and **fails fast** with `PioError::Bus` if still
stuck. Clamped lines therefore produce prompt errors without ever
entering a long blocking wait — the executor keeps ticking. Drops
need a transaction that *starts* clean and then stalls (stretching or
vanishing slave), which is exactly the reset/scan pattern.

## Impact

- **Host flashing/control sessions**: interrupted (`Broken pipe`/EIO).
  Recovery is proven: reopen by USB identity (VID/PID/serial/`if02`),
  re-enter passthrough, retry — `hil-runner` does this; all bench
  runs recovered unaided. `bareboot-cli` currently does **not**
  reconnect on `Io` errors (aborts; board left in bootloader-listen,
  rerun recovers) — continuity gap, not a lockout.
- **Servo targets**: none observed. Targets either keep running
  (scan case) or reset into their own bootloader/app flow by design;
  journal semantics held in all power-cut/reset tests.
- **Robot control**: passthrough is only entered while disarmed
  (`OP_ENTER` requires `all_disarmed()`), so a bridge watchdog reset
  during passthrough is a session interruption, not a torque hazard.
  The same blocking-transaction pattern on the *control* path
  (200 Hz write hook) is bounded by the synchronous trait design and
  was not observed to fault — but any future control-path stall
  >250 ms has the same reset consequence by design (watchdog intent).

## Open diagnosis questions (verify before Fix 1)

1. **Vanishing slave vs. clock stretching / `DW_apb_i2c` hang:** A cleanly vanished I2C target (Hi-Z) NACKs writes in <10 µs and clocks `0xFF` on reads in ~1 ms, neither of which stalls >250 ms. Incidents #1, #2, #5 likely reflect STM32H503 `I2C2` clock stretching (`CR1.NOSTRETCH = 0` holding SCL low during `CMD_SCAN_SENSORS` or flash commit), while Incidents #3, #4 likely reflect brief pre-reset clock stretching or a mid-byte glitch leaving `embassy-rp`'s blocking `DW_apb_i2c` loop waiting indefinitely for `STOP_DET` / `TX_EMPTY`.
2. **390–498 ms failure latencies:** These exceed the 250 ms watchdog window and likely include host-side serial/retry buffering or multiple polls before the stretch began. Log both `WATCHDOG.REASON` (`TIMER` vs `FORCE`) and `POWMAN.CHIP_RESET` at boot to distinguish watchdog resets from panics or brownouts.

## Confirming the hypothesis (next steps)

1. **Reset-reason telemetry (definitive)**: log RP2350 `WATCHDOG.REASON` (`TIMER` vs `FORCE`) and `POWMAN.CHIP_RESET` via defmt on `if00` at boot; capture through a drop event.
2. **Transaction-duration instrumentation**: timestamp `Rp2350I2cMaster::transaction` entry/exit (defmt) around `CMD_SCAN_SENSORS` and bootloader strobes to confirm where the >250 ms stall occurs and reconcile the 390–498 ms host timing.
3. **A/B**: raise `HW_WATCHDOG_TIMEOUT_MS` temporarily (e.g. 2 s) on a bench build — drops during scan triggers should disappear (replaced by slow-but-complete responses), confirming the watchdog as the proximate cause.

## Recommended fixes (priority order)

1. **Diagnostic verification first:** Land boot reset-reason logging (`WATCHDOG.REASON` + `POWMAN.CHIP_RESET`) and `Rp2350I2cMaster::transaction` duration timestamps.
2. **Bounded-deadline synchronous `Rp2350I2cMaster` (replaces async + `select`):**
   - *Why not split blocking vs. async + `select`*: `embassy-rp` cannot hold both blocking and async `I2c` on the same peripheral simultaneously; `with_passthrough_buses` (`i3c_simplefoc.rs:100`) takes the bus out of `I3C_STATE` across the closure and is **not cancellation-safe across `.await`** (dropping on `select` timeout would permanently leak `I3C_STATE` as `None` and leave `DW_apb_i2c` mid-transfer); and leaving the 200 Hz control path unbounded exposes the whole robot to a 250 ms hard reset on a single flaky servo.
   - *Design*: Keep **one synchronous `Rp2350I2cMaster`** (`PioI3c::transaction`) and replace the unbounded `embassy-rp` blocking `HalI2c::transaction` calls with a PAC-level `DW_apb_i2c` polling loop checked against RP2350's monotonic timer (`5–10 ms` deadline for 200 Hz control, `15–25 ms` for passthrough). On timeout: pulse the `DW_apb_i2c` bit in `RESETS`, re-initialize the controller, run `bus_clear()`, and return `PioError::Timeout` (`BusTimeout`).
3. **Target-side clock-stretch elimination (FishyServo STM32H503):** `bus_clear()` only frees a stuck **SDA** line; it cannot recover a target holding **SCL** low, which freezes all neighboring servos on the shared bus. Enable `I2C_CR1.NOSTRETCH` (or raise I2C2 ISR priority above `CMD_SCAN_SENSORS` so it returns `BUSY`), and ensure bootloader `COMPLETE`/flash commit ACKs before blocking flash operations.
4. **Host reconnect parity via shared `bareboot-passthrough`:** Land USB-identity reconnect (`VID/PID` + serial + `if02`) and `OP_ENTER` recovery once in the shared `bareboot-passthrough` crate so `bareboot-cli`, `hil-runner`, and `bareConfig` share identical resilience.
5. Interim mitigation only (not a fix): raising the watchdog timeout while passthrough is active buys margin for ~2 s scan stalls but does not bound executor starvation in general.

## Reproduction recipe

1. Bridge on `usb-cdc,i2c-servo-bus,passthrough`; target app running.
2. Trigger a target sensor scan (`CmdScanSensors`) over passthrough,
   or strobe the target into its bootloader while polling it in a
   tight loop.
3. Observe: within ~300 ms the host serial reads fail (`EIO`/
   `Broken pipe`), the Rocky device re-enumerates on USB, and
   operations succeed again after reopen + `OP_ENTER`.

## Evidence references

- hil-runner debug runs (this bench, 2026-12-08): `Broken pipe`
  275 ms / 390 ms / 498 ms after op start, always followed by
  successful identity-reconnect + re-enter recovery.
- Injector clamp observation (100 s, 12 clamp windows): 0 port
  deaths, 0 host timeouts, 241 prompt `BusNak` + 149 ok polls.
- Code: `rk-rp2350/src/hardware_i2c.rs:13,143`,
  `rk-rp2350/src/usb_cdc.rs` (`usb_passthrough_task`),
  `rk-rp2350/src/passthrough.rs` (`RpPassthroughBus`),
  `rk-rp2350/src/i3c_simplefoc.rs:100` (`with_passthrough_buses`),
  `rk-rp2350/src/main.rs:211` (watchdog feed),
  `rk-fw-core/src/config.rs:12` (250 ms).
