# `rk-esp32s3` — Rocky Humanoid ESP32-S3 Firmware

Standalone Xtensa LX7 board-support crate sharing `rk-fw-core`, `rk-control`, `rk-proto`, and `embassy-rs` (`esp-hal 1.2.3` + `esp-rtos 0.4` + `embassy-usb 0.6`) with `rk-rp2350`.

Excluded from `firmware-humanoid/Cargo.toml` so default workspace builds stay unaffected.

## Verified Hardware Bring-Up (Single-USB Waveshare ESP32-S3, 4 MB Flash)

- **Chip:** `esp32s3` rev `v0.2`, 40 MHz crystal, **4 MB embedded flash**
- **Single-port dual mode (`GPIO19` D− / `GPIO20` D+):**
  - On boot, prints a short banner over **USB-Serial-JTAG** (`303a:1001`), waits `250 ms`, then switches `GPIO19`/`GPIO20` to **USB-OTG FS (`USB_FS` / DWC2)**.
  - Enumerates as composite dual CDC-ACM (`1209:524b`, serial `ROCKY-ESP32S3-001`):
    - `/dev/ttyACM0` — RockyControl `postcard` COBS telemetry/command link (~170–200 Hz)
    - `/dev/ttyACM1` — BareFOC v1.1 passthrough (`--features passthrough`: `PING`, `GET_INFO`, `ENTER`, `KEEPALIVE`, `EXIT`, I2C scan)
- **Hands-free flashing (`1200`-baud touch):**
  - Opening **either** `/dev/ttyACM0` or `/dev/ttyACM1` at `1200` baud sets `LPWR.option1.force_download_boot` and calls `esp_hal::system::software_reset()`.
  - **Do NOT clear `LPWR.usb_conf.{sw_hw_usb_phy_sel, sw_usb_phy_sel}`** while `USB_FS` is active — verified 3/3 on hardware that clearing them hangs without dropping D+. Leaving them set cleanly disconnects and re-enumerates as ROM USB-OTG CDC-ACM **`303a:0009`** with zero button presses.
  - Flash hands-free over `303a:0009` with `esptool --no-stub --before no-reset --after watchdog-reset write-flash` (hash-verified + watchdog-reboots straight back to `1209:524b`).
- **DWC2 IN Endpoint Budget (5 max, incl. EP0 IN):**
  - `EP0 IN` (ctrl) + `CDC-ACM #0` (`Int IN` + `Bulk IN` + `Bulk OUT`) + `CDC-ACM #1` (`Int IN` + `Bulk IN` + `Bulk OUT`) = **5 active IN endpoints** (142/256 FIFO words). Do not stack `CDC-NCM` simultaneously with dual `CDC-ACM`.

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

## Build & Flash

```bash
. ~/export-esp.sh
cd firmware-humanoid/rk-esp32s3
cargo build --release --features usb-cdc,i2c-servo-bus,passthrough
espflash flash --port /dev/ttyACM0 target/xtensa-esp32s3-none-elf/release/rk-esp32s3
```
