//! ESP32-S3 native hardware I2C master for statically addressed BareFOC servos
//! (`--features i2c-servo-bus`).
//!
//! Wraps `esp_hal::i2c::master::I2c<'static, Blocking>` in
//! [`rk_multibus::PioI3c`] so ESP32-S3, ESP32-P4, and RP2350 share the exact
//! same register client, shadow writer, and feedback decoder. No `0x7E` CCC,
//! `RSTDAA`, or `ENTDAA` is ever emitted: targets are addressed by static
//! 7-bit address.
//!
//! `esp-hal` performs the required 9-clock bus clear (`internal_recover`)
//! whenever a blocking HAL transaction fails.

#![cfg(feature = "i2c-servo-bus")]

use embedded_hal::i2c::{I2c as HalI2c, Operation};
use esp_hal::Blocking;
use esp_hal::i2c::master::{Error, I2c};
use rk_multibus::{PioError, PioI3c};

/// Fast-mode-plus bus clock (1 MHz). Both 400 kHz and 1 MHz are supported.
pub const SERVO_I2C_FREQ_HZ: u32 = 1_000_000;

/// Newtype required because both `PioI3c` and `I2c` are foreign types.
pub struct Esp32I2cMaster(I2c<'static, Blocking>);

impl Esp32I2cMaster {
    pub const fn new(i2c: I2c<'static, Blocking>) -> Self {
        Self(i2c)
    }
}

fn map_error(error: Error) -> PioError {
    match error {
        Error::AcknowledgeCheckFailed(_) => PioError::NoAcknowledge,
        Error::ArbitrationLost => PioError::ArbitrationLoss,
        Error::Timeout => PioError::Timeout,
        _ => PioError::Bus,
    }
}

impl PioI3c for Esp32I2cMaster {
    fn transaction(&mut self, address: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), PioError> {
        // No I3C broadcast/CCC traffic exists in a pure static-I2C build.
        if address < 0x08 || (address ^ 0x7E).count_ones() <= 1 {
            return Err(PioError::NoAcknowledge);
        }

        let result = match (tx.is_empty(), rx.is_empty()) {
            (false, false) => HalI2c::transaction(
                &mut self.0,
                address,
                &mut [Operation::Write(tx), Operation::Read(rx)],
            ),
            (false, true) => {
                HalI2c::transaction(&mut self.0, address, &mut [Operation::Write(tx)])
            }
            (true, false) => {
                HalI2c::transaction(&mut self.0, address, &mut [Operation::Read(rx)])
            }
            (true, true) => return Err(PioError::Bus),
        };

        result.map_err(map_error)
    }
}
