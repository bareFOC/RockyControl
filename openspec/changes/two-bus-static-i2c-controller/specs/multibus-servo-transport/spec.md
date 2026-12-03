## ADDED Requirements

### Requirement: Compile-Time Hardware I2C Master Transport
`RockyControl` firmware (`rk-rp2350`, `rk-esp32p4`) SHALL support compile-time selection of native hardware I2C master buses (`400 kHz – 1 MHz`) alongside existing I3C support, communicating with static-addressed `BareBoot` and `BareFOC` nodes without issuing `0x7E`, `RSTDAA`, or `ENTDAA`.

#### Scenario: Hardware I2C communication with static-addressed servos
- **WHEN** `rk-rp2350` is built with native I2C bus mode and connected to `0x20` (left upper leg) and `0x21` (left lower leg)
- **THEN** `exchange_joints()` and passthrough `OP_READ`/`OP_WRITE`/`OP_SCAN_BUS` address `0x20` and `0x21` directly via hardware I2C without `0x7E` headers or `ENTDAA`

### Requirement: Stuck-SDA 9-Clock Bus Clear Recovery
On I2C bus timeout or `SDA == 0` stall, the I2C master SHALL emit up to 9 SCL clock pulses followed by a STOP condition to release any target holding SDA low.

#### Scenario: Target reset mid-read leaves SDA low
- **WHEN** a servo resets while clocking out a read byte and holds SDA low
- **THEN** the controller issues 9 SCL recovery pulses + STOP and resumes normal `200 Hz` polling
