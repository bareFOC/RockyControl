# `rk-esp32s3` — Rocky Humanoid ESP32-S3 Firmware

Standalone Xtensa LX7 board-support crate sharing `rk-fw-core`, `rk-control`, `rk-proto`, and `embassy-rs` (`esp-hal 1.2.3` + `esp-rtos 0.4` + `embassy-usb 0.6`) with `rk-rp2350`.

Excluded from `firmware-humanoid/Cargo.toml` so default workspace builds stay unaffected.

## Verified Hardware Bring-Up (Single-USB Waveshare ESP32-S3, 4 MB Flash)

- **Chip:** `esp32s3` rev `v0.2`, 40 MHz crystal, **4 MB embedded flash**, **2 MB embedded PSRAM**
- **Single-port dual mode (`GPIO19` D− / `GPIO20` D+):** No UART0 (`GPIO43`/`GPIO44` are unexposed).
  - On boot, prints a short banner over **USB-Serial-JTAG** (`303a:1001`), waits `250 ms`, then switches `GPIO19`/`GPIO20` to **USB-OTG FS (`USB_FS` / DWC2)**.
  - Enumerates as composite dual CDC-ACM (`1209:524b`, serial `ROCKY-ESP32S3-001`):
    - `if00` — RockyControl `postcard` COBS telemetry/command link (~170 Hz)
    - `if02` — BareFOC v1.1 passthrough (`--features passthrough`) + `BUS_LOCAL` diagnostics
- **Hands-free flashing (`1200`-baud touch):**
  - Opening **either** `if00` or `if02` at `1200` baud sets `LPWR.option1.force_download_boot` and calls `esp_hal::system::software_reset()`.
  - **Do NOT clear `LPWR.usb_conf.{sw_hw_usb_phy_sel, sw_usb_phy_sel}`** while `USB_FS` is active — verified 3/3 on hardware that clearing them hangs without dropping D+. Leaving them set cleanly disconnects into ROM USB-OTG CDC-ACM **`303a:0009`**.
  - Flash hands-free over `303a:0009` with `esptool --no-stub --before no-reset --after watchdog-reset write-flash 0x10000` (~11s total round-trip).
- **Hands-free crash recovery & post-mortem (`src/recovery.rs`):**
  - **Panic → auto `303a:0009`:** Custom `#[panic_handler]` writes `file:line:col: <message>` into `RTC_SLOW_MEM` (`0x5000_1E00`, guarded by magic `0x524B_5333` + FNV-1a checksum) and immediately reboots into ROM download mode (`~0.70s`).
  - **RTC crash-loop guard:** Counts consecutive TIMG0 MWDT / panic resets (`CoreMwdt0` / `CpuMwdt0`); after **3** rapid crashes without surviving **5 seconds** (`1000` control ticks), automatically latches `303a:0009`.
  - **Note on `esptool --after watchdog-reset`:** Triggers Super WDT (`reset_reason = 0x01`), so read the saved panic directly from `303a:0009` via `esptool dump-mem 0x50001e00 276`.
- **DWC2 IN Endpoint Budget (5 max, incl. EP0 IN):**
  - `EP0 IN` + `CDC-ACM #0` (`Int IN` + `Bulk IN` + `Bulk OUT`) + `CDC-ACM #1` (`Int IN` + `Bulk IN` + `Bulk OUT`) = **5 active IN endpoints** (142/256 FIFO words). Do not stack `CDC-NCM` simultaneously.

## `BUS_LOCAL` (`0xF0`) Diagnostic Registers (`if02`)

| Register | Access | Format | Description |
|---|---|---|---|
| `0x0040` | R | `u32` LE | `SocResetReason` code from boot |
| `0x0041` | R | `u32` LE | `consecutive_failures` (clears after 5s healthy uptime) |
| `0x0042` | R | `u32` LE | Completed 200 Hz `control_ticks` |
| `0x0043` | R | `u32` LE | Worst-case `max_step_us` |
| `0x0044` | R | `u32` LE | Saved `crash_len` bytes (`0..=256`) |
| `0x0045` | W | `u32` LE | Write `0xDEAD_B007` to reboot into `303a:0009` |
| `0x0046` | W | any | Clear saved crash record & failure counter |
| `0x0050..=0x005F` | R | bytes | Saved crash UTF-8 buffer (offset `(reg - 0x0050) * 16`) |
| `0x00F0` | W | any | *(feature `test-recovery` only)* Trigger controlled panic |
| `0x00F1` | W | any | *(feature `test-recovery` only)* Trigger TIMG0 MWDT stall |

## Pinout

| Function | Peripheral | Pins |
|---|---|---|
| USB-OTG FS / Flashing | `USB_FS` / USB-Serial-JTAG | `GPIO19` (D−), `GPIO20` (D+) |
| Servo Bus 0 (Lower Body) | `I2C0` @ 1 MHz Fm+ | `GPIO8` (SCL), `GPIO9` (SDA) |
| Servo Bus 1 (Upper Body) | `I2C1` @ 1 MHz Fm+ | `GPIO10` (SCL), `GPIO11` (SDA) |
| Status LED | GPIO output | `GPIO2` (override `status_led_pin!`) |

## Flash Partition Plan (4 MiB Embedded Flash)

`training/checkpoints/cloud/rocky_crawl.rkskill` is **275,568 bytes (~270 KiB)**. `src/skill_partition.rs` uses **512 KiB slots**:

| Region | Offset | Size | Contents |
|---|---|---|---|
| System / App | `0x0000_0000..0x0020_0000` | 2 MiB | Bootloader, partition table, NVS, firmware |
| Skill Slots | `0x0020_0000..0x0040_0000` | 2 MiB | **4 × 512 KiB** `.rkskill` slots (fits 270 KiB w/ ~47% headroom) |

## Verified Performance Benchmarks (Xtensa LX7 @ 240 MHz)

Measured live on hardware (`--features bench-sim`, `BUS_LOCAL` `0x0060..=0x007B`):

| Workload | Avg (µs) | Max (µs) | Max Rate | Notes |
|---|---:|---:|---:|---|
| `ControlTask::step()` (`Teach` / idle) | `188` | `215` | `5,319 Hz` | 3.8% of 5 ms |
| `ControlTask::step()` (`Drive` / UVC walk) | `6,896` | `7,117` | `145 Hz` | Fits 100 Hz comfortably |
| `JointPlant<21>::step()` (21 joints) | `58` | `83` | `17,241 Hz` | 1.2% of 5 ms |
| `com_fk::compute_state()` (21-DoF FK) | `1,063` | `1,631` | `941 Hz` | 21.3% of 5 ms |
| `SelfCollisionShield::step_and_apply()` | `1,014` | `1,058` | `986 Hz` | 20.3% of 5 ms |
| `rocky_crawl.rkskill` `f32` (Flash XIP) | `138,599` | `139,027` | `7 Hz` | Scalar baseline |
| `rocky_crawl.rkskill` `int8` scalar (SRAM) | `6,262` | `6,271` | `160 Hz` | `22.1×` vs `f32` XIP |
| **`rocky_crawl.rkskill` `int8` PIE SIMD (SRAM)** | **`505`** | **`513`** | **`1,980 Hz`** | **`274.5×` vs `f32` XIP (`2.53%` of 20 ms / 50 Hz)** |

- **PIE SIMD kernel (`src/skill_q8.rs`):** 128-bit `loopnez` + `ee.vld.128.ip` + `ee.vmulas.s8.accx` (16 signed `int8` MACs/cycle), ~72 KiB 16-byte-aligned internal SRAM (`.bss`), one-time boot quantize+load `163.0 ms`, max abs error vs `f32`: **`0.001989`**.

## Wireless: BLE Provisioning → Wi-Fi AP / STA (`--features wireless`)

Uses the shared `#![no_std]` contract in `firmware-humanoid/rk-fw-core/src/ble_prov.rs` (reusable verbatim by `rk-esp32p4` + companion ESP32-C6 over SDIO):
- **BLE stack:** `trouble-host 0.7.0` on `esp-radio 1.0.0-beta.1` (`wifi` + `ble` + `coex`)
- **Wi-Fi stack:** `embassy-net 0.9` exposing **UDP `:7777`** (COBS control/telemetry) and **UDP `:7779`** (BareFOC passthrough + `BUS_LOCAL` diagnostics)
- **Live verified size & stability:** `902,400 B` (**21.86%** of 4 MB flash), concurrent USB-OTG `if00` at **209 COBS frames/s**, `max_step_us = 1,119 µs`, `2,000 ms` MWDT timeout while `wireless` is enabled so Wi-Fi RF calibration never trips WDT.
- **Verified autonomously over ADB (Lenovo TB373FU, Android 16 / API 36):**
  - BLE scan → `ROCKY-ESP32S3-001` (`rssi=-71`) → `requestMtu(247)` (required for `>20 B` `StartAp`/`ConnectSta` writes) → CCCD notify → `StartAp` (`CMD_WRITE: status=0`)
  - Live `STATUS_NOTIFY` in **0.88s**: `mode=1 (Ap) state=3 (Connected) ip=192.168.4.1 ctrl=7777 pt=7779 ssid="Rocky-ESP32S3"`
  - Tablet Wi-Fi scan confirmed live RF SoftAP beacon: `26:ec:4a:32:39:a8`, `2437 MHz` (Ch 6), `-71 dBm`, `[WPA2-PSK-CCMP-128]`

| GATT Item | UUID | Access | Format |
|---|---|---|---|
| **Provisioning Service** | `524b5333-0001-4d43-5501-524f434b5900` | — | Advertised as `ROCKY-ESP32S3-001` |
| **Status Characteristic** | `524b5333-0002-4d43-5501-524f434b5900` | `Read` + `Notify` | `[ver, mode, state, rssi, ip0..3, ctrl_port_le, pt_port_le, ssid_len, ssid...]` |
| **Command Characteristic** | `524b5333-0003-4d43-5501-524f434b5900` | `Write` | `0x01` GetStatus, `0x02` StartAp, `0x03` ConnectSta, `0x04` StopWifi, `0x05 + 0xDEAD_B007` RebootDownload |

*(Note: AP mode defaults to `192.168.4.1/24`. Connect via `rk_link::UdpTransport::connect("<ip>:7777")` once `Status` reports `state = 3 (Connected)`.)*

## Build & Flash

```bash
. ~/export-esp.sh
cd firmware-humanoid/rk-esp32s3
cargo build --release --features usb-cdc,i2c-servo-bus,passthrough

# First-time flash (from USB-Serial-JTAG 303a:1001):
espflash flash --port /dev/ttyACM0 target/xtensa-esp32s3-none-elf/release/rk-esp32s3

# Fast hands-free re-flash (~11s round-trip, zero button presses):
espflash save-image --chip esp32s3 --flash-size 4mb \
  target/xtensa-esp32s3-none-elf/release/rk-esp32s3 /tmp/rk-esp32s3-app.bin
python3 -c "import serial,time; s=serial.Serial('/dev/serial/by-id/usb-Rocky_Robotics_Rocky_MCU_Link__USB_CDC-ACM__ROCKY-ESP32S3-001-if00',115200); time.sleep(0.05); s.baudrate=1200; time.sleep(0.2); s.close()"
sleep 1
esptool --chip esp32s3 --port /dev/serial/by-id/usb-Espressif_ESP32-S3_24:ec:4a:32:39:a8-if00 \
  --before no-reset --after watchdog-reset --no-stub write-flash 0x10000 /tmp/rk-esp32s3-app.bin

# Read last panic message directly from ROM download mode (303a:0009):
# (Always use `--after watchdog-reset` so the ROM CDC port exits cleanly.)
esptool --chip esp32s3 --port /dev/serial/by-id/usb-Espressif_ESP32-S3_24:ec:4a:32:39:a8-if00 \
  --before no-reset --after watchdog-reset --no-stub dump-mem 0x50001e00 276 /tmp/crash.bin
```
