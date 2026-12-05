//! RP2350 native hardware I2C master for statically addressed BareFOC servos
//! (`--features i2c-servo-bus`).
//!
//! Wraps `embassy_rp::i2c::I2c<_, Blocking>` in [`rk_multibus::PioI3c`] so the
//! shared register client, shadow writer and feedback decoder stay identical to
//! the I3C build. There is no `0x7E` CCC / `RSTDAA` / `ENTDAA` traffic here:
//! every target is addressed directly by its static 7-bit address.
//!
//! On a failed transaction the driver emits up to **9 SCL pulses followed by a
//! STOP** on the shared bus. A target that reset in the middle of a read can
//! otherwise hold SDA low forever and wedge all 14 nodes on that bus.
//!
//! The blocking HAL driver is used deliberately: `PioI3c::transaction` is a
//! synchronous trait called from the 200 Hz write hook, which must never await.

#![cfg(feature = "i2c-servo-bus")]

use defmt::warn;
use embassy_embedded_hal::SetConfig;
use embassy_rp::i2c::{AbortReason, Blocking, Config, Error, I2c, Instance};
use embedded_hal::i2c::{I2c as HalI2c, Operation};
use rk_multibus::{PioError, PioI3c};

/// Fast-mode-plus bus clock (1 MHz). `400 kHz` is also supported via `init`.
pub const SERVO_I2C_FREQ_HZ: u32 = 400_000;
/// Slowest supported Fm+ servo clock.
pub const SERVO_I2C_MIN_FREQ_HZ: u32 = 400_000;
/// Fastest supported Fm+ servo clock.
pub const SERVO_I2C_MAX_FREQ_HZ: u32 = 1_000_000;

const FUNCSEL_SIO: u8 = 5;
const FUNCSEL_I2C: u8 = 3;

/// Native I2C master bound to one pair of RP2350 GPIOs.
pub struct Rp2350I2cMaster<T: Instance + 'static> {
    i2c: I2c<'static, T, Blocking>,
    scl_pin: u32,
    sda_pin: u32,
    freq_hz: u32,
}

impl<T: Instance + 'static> Rp2350I2cMaster<T> {
    pub fn new(i2c: I2c<'static, T, Blocking>, scl_pin: u32, sda_pin: u32) -> Self {
        Self {
            i2c,
            scl_pin,
            sda_pin,
            freq_hz: SERVO_I2C_FREQ_HZ,
        }
    }

    /// Reconfigure the I2C bus clock at runtime (`400_000..=1_000_000` Hz).
    pub fn set_frequency(&mut self, freq_hz: u32) -> Result<u32, PioError> {
        if !(SERVO_I2C_MIN_FREQ_HZ..=SERVO_I2C_MAX_FREQ_HZ).contains(&freq_hz) {
            return Err(PioError::Bus);
        }
        let mut config = Config::default();
        config.frequency = freq_hz;
        self.i2c.set_config(&config).map_err(|_| PioError::Bus)?;
        self.freq_hz = freq_hz;
        Ok(freq_hz)
    }

    /// Validate a compile-time-selected Fm+ clock before handing it to the HAL.
    pub const fn checked_frequency(freq_hz: u32) -> u32 {
        if freq_hz < SERVO_I2C_MIN_FREQ_HZ {
            SERVO_I2C_MIN_FREQ_HZ
        } else if freq_hz > SERVO_I2C_MAX_FREQ_HZ {
            SERVO_I2C_MAX_FREQ_HZ
        } else {
            freq_hz
        }
    }

    /// Emits up to 9 SCL pulses plus STOP to release a target holding SDA low.
    ///
    /// The I2C peripheral's GPIO mux is temporarily handed back to SIO: SDA/SCL
    /// are driven open-drain by toggling the output-enable bits. Pins are
    /// restored to the I2C function before returning so the next transaction
    /// sees a normal bus.
    fn bus_clear(&mut self) {
        let scl_mask = 1u32 << self.scl_pin;
        let sda_mask = 1u32 << self.sda_pin;

        for &pin in &[self.scl_pin, self.sda_pin] {
            let pin = pin as usize;
            embassy_rp::pac::IO_BANK0.gpio(pin).ctrl().write(|w| w.set_funcsel(FUNCSEL_SIO));
            embassy_rp::pac::PADS_BANK0.gpio(pin).modify(|w| {
                w.set_iso(false);
                w.set_ie(true);
                w.set_od(false);
                w.set_pue(true);
                w.set_pde(false);
                w.set_slewfast(false);
                w.set_drive(embassy_rp::pac::pads::vals::Drive::_2M_A);
            });
        }

        let delay = || cortex_m::asm::delay(750); // ~5 us at 150 MHz (~100 kHz)
        // Idle: both lines released (pull-ups drive them high).
        embassy_rp::pac::SIO.gpio_oe(0).value_clr().write_value(scl_mask | sda_mask);
        delay();

        let mut clocks = 0u8;
        while clocks < 9 && (embassy_rp::pac::SIO.gpio_in(0).read() & sda_mask) == 0 {
            embassy_rp::pac::SIO.gpio_oe(0).value_set().write_value(scl_mask);
            delay();
            embassy_rp::pac::SIO.gpio_oe(0).value_clr().write_value(scl_mask);
            delay();
            clocks += 1;
        }

        // STOP: SDA low while SCL is high, then release SDA.
        embassy_rp::pac::SIO.gpio_oe(0).value_set().write_value(sda_mask);
        delay();
        embassy_rp::pac::SIO.gpio_oe(0).value_clr().write_value(scl_mask);
        delay();
        embassy_rp::pac::SIO.gpio_oe(0).value_clr().write_value(sda_mask);
        delay();

        for &pin in &[self.scl_pin, self.sda_pin] {
            embassy_rp::pac::IO_BANK0
                .gpio(pin as usize)
                .ctrl()
                .write(|w| w.set_funcsel(FUNCSEL_I2C));
        }

        if clocks > 0 {
            warn!("Servo I2C bus clear: {} SCL pulses + STOP", clocks);
        }
    }
}

fn map_error(error: Error) -> PioError {
    match error {
        Error::Abort(AbortReason::NoAcknowledge) => PioError::NoAcknowledge,
        Error::Abort(AbortReason::ArbitrationLoss) => PioError::ArbitrationLoss,
        Error::Abort(AbortReason::Other(_) | AbortReason::TxNotEmpty(_)) => PioError::Bus,
        _ => PioError::Other,
    }
}

impl<T: Instance + 'static> PioI3c for Rp2350I2cMaster<T> {
    fn transaction(&mut self, address: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), PioError> {
        // 0x7E is the MIPI I3C broadcast CCC address. In a pure static-I2C build
        // there is no CCC to issue; treat it (and other reserved addresses) as
        // unacknowledged instead of ever putting a 0x7E header on the wire.
        if address < 0x08 || (address ^ 0x7E).count_ones() <= 1 {
            return Err(PioError::NoAcknowledge);
        }

        // Guard against a target holding SDA/SCL low: `embassy_rp::i2c::I2c` in
        // blocking mode can wait indefinitely if the bus is wedged, starving
        // `usb_task` and 1200-baud BOOTSEL. Clear first and bail if still stuck.
        let line_mask = (1u32 << self.scl_pin) | (1u32 << self.sda_pin);
        if (embassy_rp::pac::SIO.gpio_in(0).read() & line_mask) != line_mask {
            self.bus_clear();
            if (embassy_rp::pac::SIO.gpio_in(0).read() & line_mask) != line_mask {
                return Err(PioError::Bus);
            }
        }

        // `[0xFF, 0xFF]` is the established "no pointer" sentinel used by
        // barefoc passthrough reads (and by the PIO I3C driver): BareBoot's
        // native I2C target expects a bare read of its raw frame mailbox.
        let tx = if tx == [0xFF, 0xFF] { &[][..] } else { tx };
        let result = match (tx.is_empty(), rx.is_empty()) {
            (false, false) => HalI2c::transaction(
                &mut self.i2c,
                address,
                &mut [Operation::Write(tx), Operation::Read(rx)],
            ),
            (false, true) => {
                HalI2c::transaction(&mut self.i2c, address, &mut [Operation::Write(tx)])
            }
            (true, false) => {
                HalI2c::transaction(&mut self.i2c, address, &mut [Operation::Read(rx)])
            }
            (true, true) => return Err(PioError::Bus),
        };

        match result {
            Ok(()) => Ok(()),
            Err(error) => {
                let mapped = map_error(error);
                self.bus_clear();
                Err(mapped)
            }
        }
    }

    fn set_frequency_hz(&mut self, freq_hz: u32) -> Result<u32, PioError> {
        self.set_frequency(freq_hz)
    }

    fn frequency_hz(&self) -> u32 {
        self.freq_hz
    }
}
