# `rk-esp32s3` — Rocky Humanoid ESP32-S3 Firmware Scaffold

Standalone Xtensa LX7 board-support crate sharing `rk-fw-core`, `rk-control`, `rk-proto`, and `embassy-rs` with `rk-rp2350` and `rk-esp32p4`.

Excluded from `firmware-humanoid/Cargo.toml` so default workspace builds stay unaffected.

## Single-USB Waveshare ESP32-S3 Notes

On a single-USB-port Waveshare ESP32-S3 board, the USB-C port connects directly to the internal Full-Speed PHY on **`GPIO19` (D−)** and **`GPIO20` (D+)**.

- **Flashing (`espflash`)**: In ROM download mode (hold `BOOT` + tap `RESET`), `GPIO19`/`GPIO20` expose **USB-Serial-JTAG**.
- **Runtime composite USB**: When firmware activates **USB-OTG FS (`otg_fs` / DWC2)**, `GPIO19`/`GPIO20` switch away from USB-Serial-JTAG, so JTAG/USB console logs disconnect on that port.
- **Debug logs**: Connect an optional USB-UART adapter to `UART0` (`GPIO43` TX / `GPIO44` RX) if console logs are needed while USB-OTG is running.
- **DWC2 IN Endpoint Limit (5 max, incl. EP0 IN)**:
  - `EP0 IN`: control
  - `CDC-ACM #0` (RockyControl): `1 Interrupt IN + 1 Bulk IN + 1 Bulk OUT`
  - `CDC-ACM #1` (BareFOC passthrough, `--features passthrough`): `1 Interrupt IN + 1 Bulk IN + 1 Bulk OUT`
  - Total = **5 active IN endpoints** — exact hardware fit. Do not combine dual CDC-ACM with `CDC-NCM` simultaneously.

## Pinout (Default Scaffold)

| Function | Peripheral | Pins |
|---|---|---|
| USB-OTG FS / Flashing | `otg_fs` / USB-Serial-JTAG | `GPIO19` (D−), `GPIO20` (D+) |
| Servo Bus 0 (Lower Body) | `I2C0` @ 1 MHz Fm+ | `GPIO8` (SCL), `GPIO9` (SDA) |
| Servo Bus 1 (Upper Body) | `I2C1` @ 1 MHz Fm+ | `GPIO10` (SCL), `GPIO11` (SDA) |
| Status LED | GPIO output | `GPIO2` (override `status_led_pin!`) |
| Optional debug UART | `UART0` | `GPIO43` (TX), `GPIO44` (RX) |

## Flash Partition Plan (`.rkskill`)

`training/checkpoints/cloud/rocky_crawl.rkskill` is **275,568 bytes (~270 KiB)** — larger than the 128 KiB slots in `rk-esp32p4`. `src/skill_partition.rs` uses **512 KiB slots**:

| Region | Offset | Size | Contents |
|---|---|---|---|
| System / App | `0x0000_0000..0x0040_0000` | 4 MiB | Bootloader, partition table, NVS, firmware / OTA |
| Skill Slots | `0x0040_0000..0x0080_0000` | 4 MiB | **8 × 512 KiB** `.rkskill` slots (fits 270 KiB w/ ~47% headroom) |

*(16 MiB flash boards can expand the skill region to `0x0040_0000..0x00C0_0000` for 16 × 512 KiB slots.)*

## Build

```bash
. ~/export-esp.sh
cd firmware-humanoid/rk-esp32s3
cargo +esp check
```
