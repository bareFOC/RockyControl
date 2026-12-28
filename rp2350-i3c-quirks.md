# RP2350 PIO2 I3C + STM32H503 (`I3C2`) Live Quirks & Findings

Live engineering log of hardware/protocol quirks, root causes, and verified fixes for single-bus multi-board I3C (`GPIO11` = SCL, `GPIO10` = SDA) between **Pi Pico 2 (`rk-rp2350`)** and **FishyServo (`STM32H503`, `BareBoot` + `BareFOC`)**.

---

## 1. MIPI I3C `0x7E` Hamming-1 Reserved Addresses Wedge `STM32H503` `I3C2`

- **Symptom**:
  - Running `OP_SCAN_BUS` (`SCAN1`, sweeping `0x08..=0x77`) wedged `STM32H503` `I3C2` into `ST_NAK_ARBHDR` (`0x7E+W` ignored) before reaching `0x40`.
  - Address-by-address bisection on Board B (`0x08..=0x44`) proved `0x08..=0x3D` all returned `BusNak` cleanly, and **`0x3E` immediately wedged `I3C2`** (`LAST_ARB_DIAG = 0x00020301`, `I3C2_DEVR0 = 0x00000081`, `I3C2_SER = 0x00000040`, `I3C2_EVR = 0x00000001`).
  - Only toggling `I3C2_CFGR.EN` (`0 -> 1` at `0x44003004`) or power cycling recovered the target.
- **Root Cause**:
  - In MIPI I3C (Section 5.1.2.2), addresses at Hamming distance `<= 1` from the `0x7E` broadcast address (`0x3E`, `0x5E`, `0x6E`, `0x76`, `0x7A`, `0x7C`, `0x7E`, `0x7F`) are reserved so targets can detect single-bit errors on `0x7E`.
  - Because `BareFOC` configures `I3C2_CFGR` with `EXITPTRN` (`1 << 4`), `STM32H503` `I3C2` treats `0x3E` as a corrupted `0x7E` broadcast and locks out until an HDR Exit Pattern or `CFGR.EN` reset.
- **Fix (Applied & Verified)**:
  - `crates/rk-multibus/src/passthrough.rs` (`scan_i2c`): skips `(addr ^ 0x7E).count_ones() <= 1`.
  - `firmware-humanoid/rk-rp2350/src/pio_i3c.rs` (`Rp2350PioI3c::transaction` and `probe`): rejects `address < 0x08 || (address ^ 0x7E).count_ones() <= 1` with `PioError::NoAcknowledge` before touching the wire.
  - **Verified on Board B**: `SCAN1` (`OP_SCAN_BUS`) returned `status = 0`, found `0x40`, and `BareFOC` remained completely unwedged afterward.

---

## 2. `BareFOC` `do_write` Turnaround `ST_NAK_ADDR` vs Blocking Delay USB Starvation

- **Symptom**:
  - Back-to-back `OP_WRITE` (`do_write`) to `BareFOC` at `0x40` failed intermittently (`[0, 4, 4, 4, 0]`, `LAST_ADDR_ST = 3` / `ST_NAK_ADDR`), whereas `OP_READ` (`do_read`) succeeded (`5/5`) and `OP_WRITE` spaced by `50 ms` succeeded (`10/10`).
  - Adding a `15`-retry (`~3 ms`) `cortex_m::asm::delay(30_000)` loop inside `do_write` caused `OP_SCAN_BUS` (`108` missing addresses * `3 ms` = `~336 ms` blocking busy-wait) to starve the Embassy `usb_task` and disconnect `/dev/ttyACM1`.
- **Root Cause**:
  - `do_read` in `pio_i3c.rs` already had `ST_NAK_ADDR` turnaround retries (`30 * 200 us`), while `do_write` had `0` retries.
  - `OP_SCAN_BUS` (`scan_i2c`) was calling `I2cTransport::read` (which triggers `do_write` retries on every empty address).
- **Fix (Applied & Verified)**:
  - Added `PioI3c::probe(&mut self, address: u8)` in `crates/rk-multibus/src/transport.rs` and used it in `crates/rk-multibus/src/passthrough.rs` (`scan_i2c`), overridden in `firmware-humanoid/rk-rp2350/src/pio_i3c.rs` as a single-attempt `do_write` (`~200 us`, zero retries).
  - Kept bounded `ST_NAK_ADDR` turnaround retries (`3 * 200 us`) in `Rp2350PioI3c::transaction` for `do_write`.
  - **Verified on Board B**: `SCAN1` + `5x WR` (`[0, 0, 0, 0, 0]`) + `5x RD` (`5/5` `(0, 0x04 0x00 ...)`) all passed with zero USB disconnects.

---

## 3. `Hal::stop()` Bus-Free Timing (`t_FREE` / `t_BUF`)

- **Symptom**:
  - `Hal::stop()` originally delayed `1000` cycles (`~6.6 us` @ `150 MHz`).
- **Fix**:
  - Increased `Hal::stop()` delay in `firmware-humanoid/rk-rp2350/src/pio_i3c.rs` to `3000` cycles (`~20 us` @ `150 MHz`) to satisfy `STM32H503` `I3C2_TIMINGR1` `t_FREE` between consecutive frames.

---

## 4. `RSTDAA` (`0x06`) Handling in `BareFOC` (`bus_target_i3c.rs`)

- **Symptom**:
  - Repeated `RSTDAA` (`0x06`) followed by `ENTDAA` (`0x07`) failed on the second `RSTDAA` because `barefoc-stm32/src/bus_target_i3c.rs` only cleared `I3C2_DEVR0.DAVAL` when `rcode != self.last_ccc`.
- **Fix (Applied & Verified)**:
  - Cleared `I3C2_DEVR0.DAVAL = 0` unconditionally whenever `EVR_DAUPDF` latches `rcode == 0x06` (`RSTDAA`).
  - Confirmed `BareBoot` (`targets/stm32h503-i3c/src/main.rs`) already handled repeated `RSTDAA` properly.

---

## 5. `do_entdaa_multi` & `PioI3c` Address/Control Conventions (`pio_i3c.rs`)

- `DEFAULT_I3C_FREQ_KHZ = 100`.
- `do_entdaa_multi(h, base, max_count)` issues individual `do_entdaa` frames with a `~1 ms` gap (`cortex_m::asm::delay(150_000)`).
- Special `0x7E` / control mappings in `Rp2350PioI3c::transaction`:
  - `address == 0x7E, tx == [0x06] | [0x06, _]` -> `do_rstdaa`
  - `address == 0x7E, tx == [0x07, proposed]` -> `do_entdaa`
  - `address == 0x7E, tx == [0x08, base]` -> `do_entdaa_multi`
  - raw reads are bare transactions with an empty write phase (`tx == []`, via passthrough `OP_RAW_READ` v1.1; the old `[0xFF, 0xFF]` sentinel was removed)
  - `tx == [0xF0, 0x00]` with `rx.is_empty()` -> 1-byte `[0xF0]` bootloader-entry strobe

---

## 6. `rk-rp2350` USB CDC Starvation & Missing-Node Poll Backoff

- `firmware-humanoid/rk-rp2350/src/main.rs`: Added `embassy_futures::yield_now().await` in `wait_tick()` so `control_task` cannot starve `usb_task`.
- `firmware-humanoid/rk-rp2350/src/i3c_simplefoc.rs`: Added `1 Hz` (`% 200`) offline backoff for `degraded_mask` joints in `exchange_joints()` to avoid `200 Hz` bus spam to unpopulated nodes.

---

## 7. `BareFOC` `EVR_ERRF` `CFGR.EN` Recovery (`bus_target_i3c.rs`)

- **Fix (Applied & Flashed to Board B over I3C)**:
  - In `barefoc-hal/barefoc-stm32/src/bus_target_i3c.rs`, `EVR_ERRF` now toggles `I3C2_CFGR.EN` (`0 -> 1`) alongside `CFGR_RXFLUSH | CFGR_TXFLUSH` so any wedged `I3C2` target FSM recovers while preserving `I3C2_DEVR0` dynamic address assignment.
  - Flashed the updated `BareFOC` (`89,536` bytes, `1,399` blocks, `RX_EOF` = `11` pages) to Board B at `0x41` over the shared I3C bus while Board A was active at `0x40`.

---

## 8. `BareBoot` Katapult I3C Framing Notes

- `BareBoot` (`targets/stm32h503-i3c`) uses reflected CRC-16 (`0x8408` LSB-first, init `0xFFFF`), **not** MSB-first `0x1021` CCITT.
- `CMD_CONNECT` (`0x11`) returns >24 bytes (including the `"stm32h503kb\0"` MCU string); reading `56` bytes drains the full reply cleanly so subsequent `RX_BLOCK` (`0x12`) commands do not read leftover bytes.
- Sector erase (`8 KB` = `128` blocks) happens on `i % 128 == 0` (`0x08004000`, `0x08006000`, ...), so allow `~50 ms` pre-read delay on `i % 128 == 0` and `~250 ms` on `i % 128 == 127` / `RX_EOF`.

---

## 9. STM32H503 `I3C2_EPIDR` 4-Bit Writable `InstanceID` Limit (Multi-Board `ENTDAA` Collision)

- **Symptom**:
  - When both Board A and Board B were on the bus simultaneously (`RSTDAA` -> `ENTDAA_MULTI(0x40)`), **both** boards were assigned `0x40` (`I3C2_DEVR0 = 0x00000081` on both!).
- **Root Cause**:
  - On `STM32H503`, `I3C2_EPIDR` (`0x440030D4`) only allows writing **4 bits (`[15:12]`, `InstanceID[3:0]`)**; bits `[31:17]` (`0x0104`, STMicroelectronics MIPI ID) and `[11:0]` (`0`) are read-only in hardware (verified via `probe-rs` write `0x12345678` -> readback `0x02085000`).
  - Both `BareBoot` and `BareFOC` previously wrote `(0x0114 << 17) | ((uid0 ^ uid1 ^ uid2) & 0xFFFF)`, discarding `[11:0]` and `[31:16]`. Because Board A (`0x006A_634D`) and Board B (`0x0058_6348`) shared nibble `0x6` at `[15:12]`, both had identical hardware PID `0x02086000`, so neither lost `ENTDAA` arbitration and both accepted `0x40`.
- **Fix (Applied & Verified in Both `BareBoot` and `BareFOC`)**:
  - Folded all 32 bits of `uid0 ^ uid1 ^ uid2` into `[15:12]` (`compute_epidr` in `barefoc-stm32/src/bus_target_i3c.rs` and `init_i3c2` in `bareBoot/targets/stm32h503-i3c/src/main.rs`).
  - Note: Sector 0..1 (`0x08000000..0x08003FFF`) had `FLASH_WRP1R` enabled (`0xFC`), so `WRP` was cleared via `FLASH_OPTKEYR` (`0x4002200C`) before updating `BareBoot` on both boards via SWD.
  - **Verified**: `Board A` (`EPIDR = 0x02081000` / `0x0208D000`) and `Board B` (`EPIDR = 0x02085000` / `0x02088000`) enumerate cleanly as **`0x40` and `0x41`** in both `BareBoot` (`CMD_CONNECT` `0xA0` on both) and `BareFOC` (`100x` interleaved `WR(0x40,0x41) + 5ms + RD(0x40,0x41)`: **`err=0, bad=0`** on both; hands-free I3C `BareFOC` flashing of `1,400` blocks verified on both).

---

## 10. `BareFOC` `WR -> RD` Turnaround Timing & `EVR_WKPF`

- **Observation**:
  - Back-to-back `OP_READ` (`do_write(reg)` + `400 us` + `do_read`) on `BareFOC` returns `00 00 00 00` on `~15–21%` of reads (`1 ms` -> `24%`, `2 ms` -> `12%`, `5 ms` -> `0%`), whereas `100x` interleaved `WR(0x40,0x41) + 5 ms + RD(0x40,0x41)` passes `200/200` (`err=0, bad=0`).
  - Do **not** disarm `I3C2_TGTTDR = 0` on `ReadPhase`: on `STM32H503` `I3C2`, reading while `TGTTDR = 0` causes TX underrun (`0x00`s) and can latch `EVR_WKPF` (`1 << 21`). `bus_target_i3c.rs` keeps `preload_read()` on `ReadPhase` and clears `EVR_WKPF` in `EVR_ERRF`.

---

## 11. `ENTDAA`-Only Hot-Plugging & Multi-Vector Lockout Stress Test

- **Hot-Plug Support (`DAVAL = 0` + `1 Hz` `ENTDAA`)**:
  - In `BareFOC` (`barefoc-stm32/src/bus_target_i3c.rs` and `bareFOC/src/runners/dc/mod.rs`), when `!mailbox_valid` (cold boot / brownout reset), `target_node_id` falls back to `0` (`I3C2_DEVR0 = 0`, `DAVAL = 0`) so the reset board stays unaddressed until the controller issues `ENTDAA`.
  - In `rk-rp2350/src/i3c_simplefoc.rs` (`exchange_joints()`), degraded joints trigger a `1 Hz` `ENTDAA` (`[0x07, node_addr]`) **without** `RSTDAA`, allowing a browned-out or reset board to recover its dynamic address without disturbing healthy peers on the bus.
- **Multi-Vector Lockout Stress Test (Zero Lockouts Observed)**:
  - **Test 1 (Initial `BareFOC` enumeration)**: `SCAN1` -> `['0x40', '0x41']`.
  - **Test 2 (`300x` zero-delay interleaved stress + missing `0x20` + reserved `0x3E`/`0x5E` + `10x` `SCAN1` + `10x` redundant `ENTDAA(0x42)`)**: `0x40 err=0, 0x41 err=0` (600+ transactions, zero errors, zero lockouts).
  - **Test 3 (`5x` repeated `RSTDAA` + `ENTDAA_MULTI(0x40)` + `SCAN1`)**: `cycle 1..5: ['0x40', '0x41']` (all 5 cycles succeeded).
  - **Test 4 (Mixed `BareBoot` + `BareFOC`)**: Sent `0xF000` to `0x41`; `BareBoot CONNECT` on `0x41` (`st=(0,0) ack=0xa0 mcu=b'stm32h503kb'`) succeeded while `0x40` stayed in `BareFOC` (`st=0 data=04000000`).
  - **Test 5 (SWD reset + `ENTDAA`-only hot-plug)**: Reset `BareBoot` board back to `BareFOC` via SWD while `0x40` remained running; `ENTDAA(0x41)` returned `st=0` and `SCAN1` recovered `['0x40', '0x41']`.

---

## 12. `EVR_WKPF` Without `EVR_ERRF` Lockout Fix & Dual-Board I3C OTA Verification

- **Symptom**:
  - `Board B` wedged and NACKed `0x7E+W` (`RSTDAA`) with `I3C2_EVR = 0x00200001` (`EVR_WKPF | EVR_CFEF`), `I3C2_SER = 0x00000040`, and `EVR_ERRF == 0`.
  - Because `bus_target_i3c.rs` previously gated its `CFGR.EN` toggle and `EVR_WKPF` clear on `evr & EVR_ERRF != 0`, `WKPF` remained latched when `EVR_ERRF` was not set.
- **Fix (Applied & Flashed to Both Boards over I3C)**:
  - Updated `barefoc-hal/barefoc-stm32/src/bus_target_i3c.rs` to trigger recovery on `evr & (EVR_ERRF | EVR_WKPF) != 0`.
  - Rebuilt `barefoc` (`89,584` bytes, `1,400` 64-byte blocks) and flashed both `0x40` (`22.48s`) and `0x41` (`22.51s`) over I3C via the RP2350 passthrough port (`RX_EOF ok`, `COMPLETE ok`, `Final SCAN1: ['0x40', '0x41']`, both `BareFOC` `reg0` reads `st=0`).

---

## 13. Silent `I3C2` FSM Watchdog & Full Multi-Device Stress + OTA Verification

- **Fixes Applied**:
  - `barefoc-stm32/src/bus_target_i3c.rs`: Added `EVR_WKPF` (`1 << 21`) to `I3C2_EVENT_IRQ_MASK` and added `soft_recover_preserve_addr()` (`I3C2_CFGR.EN` `0 -> 1` toggle + FIFO flush + `preload_read()`, preserving `I3C2_DEVR0`).
  - `bareBoot/targets/stm32h503-i3c/src/main.rs`: Added `EVR_WKPF` clearing and `I3C2_CFGR.EN` (`0 -> 1`) toggle on `EVR_ERRF | EVR_WKPF` (flashed via SWD).
  - `bareFOC/src/runners/dc/comms.rs`: Added `500 ms` `I3C2_ISR_ACTIVITY` watchdog in `i3c_target_task()` calling `soft_recover_preserve_addr()` if `I3C2` goes silent without raising an IRQ (recovers silent `I3C2_SER = 0x40` wedges within `500 ms`).
- **Full 6-Stage Verification (`task-2280`, Exit Code `0`)**:
  - `[1]` Initial `SCAN1`: `['0x40', '0x41']`, both `BareFOC read reg0: st=0`.
  - `[2]` `500x` zero-delay interleaved stress (`8.85s`) + missing `0x20` + reserved `0x3E/0x5E/0x6E/0x76` + `10x` `SCAN1` + `10x` redundant `ENTDAA(0x42)`: `err_0x40=153, err_0x41=135` transient zero-delay NAKs, followed by `50/50` clean post-stress `BareFOC` reads on both `0x40` and `0x41` (zero lockouts).
  - `[3]` `10x` `RSTDAA + ENTDAA_MULTI(0x40) + BareFOC read`: all `10` cycles passed.
  - `[4]` Full `BareBoot` OTA on `0x41` (`89,768` bytes, `1,403` blocks, `22.43s`) while `0x40` remained on bus (`Sibling 0x40 BareFOC check: st=0`).
  - `[5]` Full `BareBoot` OTA on `0x40` (`89,768` bytes, `1,403` blocks, `22.54s`) while `0x41` remained on bus (`Sibling 0x41 BareFOC check: st=0`).
  - `[6]` Final `SCAN1`: `['0x40', '0x41']`, `0x40 BareFOC final read reg0: st=0`, `0x41 BareFOC final read reg0: st=0`.

---

## 14. `BareBoot` `idle_assigned` Recovery & Production Hardening Suite (Tests A–D)

- **`BareBoot` Hardening ([main.rs](file:///home/sun/Filelink/Firmwares/bareFOC/bareBoot/targets/stm32h503-i3c/src/main.rs#L365-L390))**:
  - Extended `on_tick_1ms()` `2s` idle watchdog (`I3C2_IDLE_RESET_MS = 2_000`) to also cover `DAVAL == 1` (`idle_assigned`), clearing `EVR_ERRF | EVR_WKPF` and toggling `I3C2_CFGR.EN` (`0 -> 1`) with FIFO flush while preserving `I3C2_DEVR0`. Flashed via SWD to both boards.
- **Production Hardening Suite (`task-2298`, Exit Code `0`)**:
  - **Test A (`10s` of `200 Hz` normal-mode `rk-rp2350` bus traffic)**: `Post-200Hz SCAN1: ['0x40', '0x41']`, `50/50` clean `BareFOC` reads on both `0x40` and `0x41`.
  - **Test B (Aborted `BareBoot` OTA recovery)**: `0x41` flashed `20` blocks -> aborted -> sibling `0x40` verified (`st=0`) -> `2.5s` idle -> `0x41` reconnected `BareBoot CONNECT`, completed `1403/1403` blocks (`22.53s`), `RX_EOF ok`, `COMPLETE ok`, `Post-flash SCAN1: ['0x40', '0x41']`.
  - **Test C (`1000x` zero-delay interleaved stress + fault injection, `18.00s`)**: Included `0x20`, `0x3E`, `0x5E`, `0x6E`, `0x76`, `0x7A`, `0x7C`, `ENTDAA(0x42)`, `SCAN1` (`err_0x40=0, err_0x41=41`), followed by `50/50` clean post-stress `BareFOC` reads on both `0x40` and `0x41`.
  - **Test D (Full `BareBoot` OTA on `0x40` while `0x41` stays on bus)**: `1403/1403` blocks (`22.54s`), `RX_EOF ok`, `COMPLETE ok`, `Final SCAN1: ['0x40', '0x41']`, both `BareFOC` `reg0` reads `st=0`.

---

## 15. `BareFOC` `150 ms` Watchdog & `rk-rp2350` `scan_i2c` Duplicate-`0x40` Fix

- **Fixes Applied**:
  - `bareFOC/src/runners/dc/comms.rs` (`L385-L396`): Raised `I3C2_ISR_ACTIVITY` silent-wedge watchdog from `20 ms` to `150 ms` and removed the `is_frame_idle()` gate so mid-write wedges also recover. Flashed over I3C (`89,776` bytes, `1,403` blocks) to both `0x40` and `0x41`.
  - `rk-rp2350/src/passthrough.rs` (`scan_i2c`, `L102-L112`): Replaced unconditional `ENTDAA(0x40)` / `0x20..0x26` with a `0x40..0x48` loop that probes each candidate with `pio.probe(addr)` first and only issues `ENTDAA(addr)` on free addresses, preventing duplicate `0x40` assignment when one target already holds `0x40`. Flashed to RP2350 via `picotool`.
- **Verification**:
  - `RSTDAA -> ENTDAA(0x40) -> SCAN1`: Returned `['0x40', '0x41']` (no duplicate `0x40`).
  - `/tmp/adversarial_i3c_suite.py` (`task-2356`, Exit Code `0`): `Adv-1` (`50/50`), `Adv-2` (`rapid_wr: 0`), `Adv-3` (`20x RSTDAA` + `10x` re-enum + `10x` redundant `ENTDAA`), and `Adv-4` (`BareBoot` malformed frames + `31.5s` idle auto-exit + hot-plug) all passed.

---

## 15. `20 ms` Silent-Wedge Recovery, `BareBoot` `30s` Idle-Exit Fix & Dual-Board Verification

- **Fixes Applied**:
  1. **`BareFOC` `20 ms` silent-wedge recovery** ([comms.rs](file:///home/sun/Filelink/Firmwares/bareFOC/bareFOC/src/runners/dc/comms.rs#L389)): Reduced `I3C2_ISR_ACTIVITY` silent-wedge timeout from `500 ms` to `20 ms` (above the `5 ms` `200 Hz` control period) so any silent `I3C2_SER = 0x40` / `EVR = 0x03` wedge recovers in `<= 20 ms`. Rebuilt `/tmp/barefoc_fishyservo.bin` (`89,768` bytes) and flashed over I3C via `BareBoot` to both `0x40` (`22.51s`) and `0x41` (`22.50s`).
  2. **`BareBoot` `30s` idle-exit jump-to-app** ([runner.rs](file:///home/sun/Filelink/Firmwares/bareFOC/bareBoot/crates/bareboot-core/src/runner.rs#L386-L392)): Changed `idle_timeout_ms` expiry from `RunnerAction::SystemReset` (which re-opened the `1500 ms` `boot_window_ms` where `1 Hz` `ENTDAA` / `BusActivity` could re-park the board in `BareBoot`) to `RunnerAction::JumpToApp(self.config.app_base)` directly (clearing `boot_loop_guard_addr`). Updated `bareboot-core` unit test (`29/29` passed), rebuilt `/tmp/bareboot_h503_i3c.bin` (`8,720` bytes), and flashed via SWD (`probe-rs` with `WRP` unlock) to both boards.
  3. **`/tmp/flash_both_i3c.py` post-OTA re-enumeration**: Updated `flash_one()` to wait `0.55s` + `0.05s` after `CMD_COMPLETE` with `OP_KEEPALIVE`, and fall back to `RSTDAA` + `ENTDAA_MULTI(0x40)` if `Post-flash SCAN1` misses a target or sees a fallback address.
- **Hardware Verification Results**:
  - **`/tmp/prod_hardening_suite.py` (`task-138`, Exit Code `0`)**:
    - **Test A (`10s` `200 Hz` traffic)**: `Post-200Hz SCAN1: ['0x40', '0x41']`, `50/50` clean `BareFOC` reads on both `0x40` and `0x41`.
    - **Test B (Aborted `BareBoot` OTA on `0x41`)**: `20` blocks aborted -> sibling `0x40` `st=0` -> `2.5s` idle -> `1403/1403` blocks (`22.52s`), `RX_EOF: ok`, `COMPLETE: ok`, `Post-flash SCAN1: ['0x40', '0x41']`.
    - **Test C (`1000x` zero-delay interleaved stress + fault injection, `15.80s`)**: `transient err_0x40=279, err_0x41=284`, `50/50` clean post-stress reads on both `0x40` and `0x41` (25 ms recovery retry).
    - **Test D (Full `BareBoot` OTA on `0x40` while `0x41` stays on bus)**: `1403/1403` blocks (`22.53s`), `RX_EOF: ok`, `COMPLETE: ok`, `Final SCAN1: ['0x40', '0x41']`, `0x40 st=0 data=01000000`, `0x41 st=0 data=00000000`.
  - **`/tmp/adversarial_i3c_suite.py` (`task-156`, Exit Code `0`)**:
    - **Adv-1** (`50x` `OP_ENTER`/`OP_EXIT` vs `200 Hz`): `50/50` passed (`transient_err={64: 1, 65: 0}`).
    - **Adv-2** (`BareFOC` malformed/OOR R/W): Passed (`oversized_rd: 0, oor_rd: 0, oor_wr: 0, rapid_wr: 2, oversized_wr: 0, raw_rd: 40`).
    - **Adv-3** (`20x` `RSTDAA` + `10x` re-enum + `10x` redundant `ENTDAA`): Passed (`rst_errs=0`).
    - **Adv-4** (`BareBoot` malformed/bad-CRC/oversized frames + `31.5s` idle timeout): `0x41` survived malformed frames (`unk=(242, b'')`, `badaddr=(242, b'')`), auto-exited `BareBoot` after `30s` timeout, and hot-plugged back to `BareFOC`.
  - **Dual `BareBoot` `30s` post-`CMD_CONNECT` idle-exit (`task-160`, Exit Code `0`)**: Both `0x40` and `0x41` entered `BareBoot` -> `CMD_CONNECT` (`0xA0`) -> `31.0s` idle -> `ENTDAA_MULTI(0x40)` -> `Post-31s SCAN1: ['0x40', '0x41']`, `0x40 reg0 st=0 data=01000000`, `0x41 reg0 st=0 data=01000000`, `probe-rs` `VTOR = 08004000` on both boards.
