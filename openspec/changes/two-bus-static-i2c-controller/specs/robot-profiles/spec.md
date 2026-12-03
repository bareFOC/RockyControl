## ADDED Requirements

### Requirement: Two-Bus Humanoid Static I2C Endpoint Map
The humanoid robot profile (`crates/rk-robot-profile/src/generated/humanoid.rs`) SHALL map the 14 lower-body joints to `Bus 0` (`0x10..=0x16` right leg, `0x20..=0x26` left leg) and the 14 upper-body joints to `Bus 1` (`0x30..=0x32` waist, `0x34..=0x36` head, `0x40..=0x43` right arm, `0x50..=0x53` left arm) using globally unique 7-bit addresses.

#### Scenario: Left leg bench nodes at 0x20 and 0x21
- **WHEN** `humanoid` profile endpoints are queried for left upper leg (`0x20`) and left lower leg (`0x21`)
- **THEN** both resolve to `bus_id: 0` with unique 7-bit addresses `0x20` and `0x21`
