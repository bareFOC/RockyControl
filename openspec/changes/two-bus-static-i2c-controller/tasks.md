# Tasks: `two-bus-static-i2c-controller`

## 1. Robot Profile & Transport
- [x] 1.1 Update `crates/rk-robot-profile/src/generated/humanoid.rs` (`SERVO_ENDPOINTS`) to the 2-bus Lower Body (`Bus 0`, `0x10..=0x26`) / Upper Body (`Bus 1`, `0x30..=0x53`) static I2C address map.
- [x] 1.2 Implement hardware I2C master `PioI3c` adapter (`400 kHz – 1 MHz` + 9-clock SCL bus-clear) in `firmware-humanoid/rk-rp2350` and `firmware-humanoid/rk-esp32p4` under compile-time feature selection.
- [x] 1.3 Gate `1 Hz` `ENTDAA` and `scan_i2c` `ENTDAA` probing out when built in static I2C mode (`rk-rp2350/src/i3c_simplefoc.rs`, `passthrough.rs`).
- [x] 1.4 Pipeline per-bus writes before per-bus reads in `exchange_joints()` to sustain `200 Hz` across 14 nodes/bus.

## 2. Bench Verification
- [ ] 2.1 Verify `rk-rp2350` hardware I2C communication with the single bench board at `0x20` (left upper leg) running `BareBoot` + `BareFOC` (`bareboot-native-i2c-static-addressing`); the second board is excluded from this verification pass.
- [ ] 2.2 Verify `BareBoot` I2C OTA update to the single bench board at `0x20`, brownout recovery, and `1000x` read-only stress tests pass with zero lockouts (no motor-drive writes).
