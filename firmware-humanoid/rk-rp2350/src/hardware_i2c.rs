//! RP2350 native hardware I2C master for statically addressed BareFOC servos
//! (`--features i2c-servo-bus`).
//!
//! Implements [`rk_multibus::PioI3c`] over the `DW_apb_i2c` PAC registers
//! directly, so every transaction is bounded by a monotonic deadline. There
//! is no `0x7E` CCC / `RSTDAA` / `ENTDAA` traffic here: every target is
//! addressed directly by its static 7-bit address.
//!
//! On a failed transaction the driver emits up to **9 SCL pulses followed by
//! a STOP** on the shared bus. A target that reset in the middle of a read can
//! otherwise hold SDA low forever and wedge all 14 nodes on that bus.
//!
//! The synchronous PAC polling loop is used deliberately:
//! `PioI3c::transaction` is a synchronous trait called from the 200 Hz write
//! hook, which must never await, and the passthrough path reuses the same
//! trait from an async task inside `with_passthrough_buses` (not
//! cancellation-safe across `.await`). One synchronous driver with a hard
//! deadline therefore protects both paths: the 200 Hz control path keeps the
//! short control deadline, and the passthrough layer raises it per
//! transaction via `PioI3c::set_transaction_deadline_ms`. Splitting into
//! blocking + async `embassy_rp::i2c` drivers was rejected: it cannot hold
//! both modes on one peripheral, and a cancelled async transfer would leave
//! `DW_apb_i2c` silicon wedged mid-transfer.
//!
//! On deadline expiry the peripheral is reset deterministically: pulse its
//! bit in `RESETS`, re-apply the clock configuration, run `bus_clear()`,
//! then return [`PioError::Timeout`] (mapped to `StatusCode::BusTimeout` on
//! the passthrough wire).

#![cfg(feature = "i2c-servo-bus")]

use defmt::warn;
use embassy_rp::i2c::{SclPin, SdaPin};
use embassy_rp::pac;
use embassy_rp::peripherals::{I2C0, I2C1};
use embassy_rp::Peri;
use embassy_time::{Duration, Instant};
use rk_multibus::{PioError, PioI3c};

/// Fast-mode-plus bus clock (1 MHz). `400 kHz` is also supported via `init`.
pub const SERVO_I2C_FREQ_HZ: u32 = 400_000;
/// Slowest supported Fm+ servo clock.
pub const SERVO_I2C_MIN_FREQ_HZ: u32 = 400_000;
/// Fastest supported Fm+ servo clock.
pub const SERVO_I2C_MAX_FREQ_HZ: u32 = 1_000_000;

/// Default per-transaction deadline on the 200 Hz control path (5–10 ms
/// band). A single faulty servo stalls at most this long per tick instead
/// of starving the executor into the 250 ms hardware watchdog.
pub const CONTROL_TRANSACTION_DEADLINE_MS: u32 = 8;

/// Slow-transaction logging threshold: transactions slower than this are
/// logged (address, lengths, duration, outcome) instead of logging every
/// transaction at 200 Hz.
const SLOW_TRANSACTION_LOG_US: u64 = 4_000;

/// `DW_apb_i2c` FIFO depth (IC_TX_BUFFER_DEPTH / IC_RX_BUFFER_DEPTH).
const FIFO_SIZE: u8 = 16;

const FUNCSEL_SIO: u8 = 5;
const FUNCSEL_I2C: u8 = 3;

/// Native I2C master bound to one pair of RP2350 GPIOs.
///
/// Pin/peripheral pairing is type-checked at construction
/// (`new_i2c0`/`new_i2c1` take the matching `SclPin`/`SdaPin` tokens); the
/// numeric pin ids are kept for the SIO-bitbang `bus_clear`.
pub struct Rp2350I2cMaster {
    regs: pac::i2c::I2c,
    is_i2c0: bool,
    scl_pin: u32,
    sda_pin: u32,
    freq_hz: u32,
    /// Passthrough deadline override; `None` = control default.
    deadline_ms: Option<u32>,
}

/// Configure one GPIO for the `DW_apb_i2c` function (mirrors
/// `embassy_rp::i2c::set_up_i2c_pin`, internal pull-ups on).
fn setup_i2c_pin(pin: u32) {
    pac::IO_BANK0
        .gpio(pin as usize)
        .ctrl()
        .write(|w| w.set_funcsel(FUNCSEL_I2C));
    pac::PADS_BANK0.gpio(pin as usize).write(|w| {
        w.set_iso(false);
        w.set_schmitt(true);
        w.set_slewfast(false);
        w.set_ie(true);
        w.set_od(false);
        w.set_pue(true);
        w.set_pde(false);
    });
}

impl Rp2350I2cMaster {
    /// Create the master for `I2C0` (upper-body bus).
    pub fn new_i2c0(
        _peri: Peri<'static, I2C0>,
        _scl: Peri<'static, impl SclPin<I2C0>>,
        _sda: Peri<'static, impl SdaPin<I2C0>>,
        scl_pin: u32,
        sda_pin: u32,
        freq_hz: u32,
    ) -> Self {
        Self::new(pac::I2C0, true, scl_pin, sda_pin, freq_hz)
    }

    /// Create the master for `I2C1` (lower-body bus).
    pub fn new_i2c1(
        _peri: Peri<'static, I2C1>,
        _scl: Peri<'static, impl SclPin<I2C1>>,
        _sda: Peri<'static, impl SdaPin<I2C1>>,
        scl_pin: u32,
        sda_pin: u32,
        freq_hz: u32,
    ) -> Self {
        Self::new(pac::I2C1, false, scl_pin, sda_pin, freq_hz)
    }

    fn new(
        regs: pac::i2c::I2c,
        is_i2c0: bool,
        scl_pin: u32,
        sda_pin: u32,
        freq_hz: u32,
    ) -> Self {
        let mut me = Self {
            regs,
            is_i2c0,
            scl_pin,
            sda_pin,
            freq_hz: Self::checked_frequency(freq_hz),
            deadline_ms: None,
        };
        me.reset_peripheral();
        setup_i2c_pin(scl_pin);
        setup_i2c_pin(sda_pin);
        // Same failure mode as `embassy_rp::i2c` construction: a clock that
        // cannot express the requested SCL rate is a board-config bug.
        me.apply_config(me.freq_hz)
            .expect("Servo I2C clock config must be expressible from clk_peri");
        me
    }

    /// Validate a compile-time-selected Fm+ clock.
    pub const fn checked_frequency(freq_hz: u32) -> u32 {
        if freq_hz < SERVO_I2C_MIN_FREQ_HZ {
            SERVO_I2C_MIN_FREQ_HZ
        } else if freq_hz > SERVO_I2C_MAX_FREQ_HZ {
            SERVO_I2C_MAX_FREQ_HZ
        } else {
            freq_hz
        }
    }

    /// Reconfigure the I2C bus clock at runtime (`400_000..=1_000_000` Hz).
    pub fn set_frequency(&mut self, freq_hz: u32) -> Result<u32, PioError> {
        if !(SERVO_I2C_MIN_FREQ_HZ..=SERVO_I2C_MAX_FREQ_HZ).contains(&freq_hz) {
            return Err(PioError::Bus);
        }
        self.apply_config(freq_hz)?;
        self.freq_hz = freq_hz;
        Ok(freq_hz)
    }

    /// Apply the SCL timing for `freq_hz` (mirrors `embassy_rp` 0.10
    /// `set_config_inner`: 60% low / 40% high, spike suppression and SDA
    /// hold from `clk_peri`). `IC_CON` is written explicitly (master, fast
    /// mode, restart + slave-disable + TX-empty-control) so re-initializing
    /// after a `RESETS` pulse does not rely on register reset defaults.
    fn apply_config(&mut self, freq_hz: u32) -> Result<(), PioError> {
        if !(SERVO_I2C_MIN_FREQ_HZ..=SERVO_I2C_MAX_FREQ_HZ).contains(&freq_hz) {
            return Err(PioError::Bus);
        }
        let p = self.regs;

        p.ic_enable().write(|w| w.set_enable(false));
        // Polling only: mask every `DW_apb_i2c` interrupt source.
        p.ic_intr_mask()
            .write_value(pac::i2c::regs::IcIntrMask(0));
        p.ic_con().write(|w| {
            w.set_master_mode(true);
            w.set_speed(pac::i2c::vals::Speed::FAST);
            w.set_ic_10bitaddr_master(false);
            w.set_ic_restart_en(true);
            w.set_ic_slave_disable(true);
            w.set_tx_empty_ctrl(true);
        });

        let clk_base = embassy_rp::clocks::clk_peri_freq();
        if clk_base == 0 {
            return Err(PioError::Bus);
        }

        let period = (clk_base + freq_hz / 2) / freq_hz;
        let lcnt = period * 3 / 5; // spend 3/5 (60%) of the period low
        let hcnt = period - lcnt; // and 2/5 (40%) of the period high

        if hcnt > 0xffff || lcnt > 0xffff || hcnt < 8 || lcnt < 8 {
            return Err(PioError::Bus);
        }

        // SDA TX hold: >=300 ns below 1 MHz, 120 ns at 1 MHz (Fm+).
        let sda_tx_hold_count = if freq_hz < 1_000_000 {
            ((clk_base * 3) / 10_000_000) + 1
        } else {
            if clk_base <= 32_000_000 {
                return Err(PioError::Bus);
            }
            ((clk_base * 3) / 25_000_000) + 1
        };
        if sda_tx_hold_count > lcnt - 2 {
            return Err(PioError::Bus);
        }

        p.ic_fs_scl_hcnt()
            .write(|w| w.set_ic_fs_scl_hcnt(hcnt as u16));
        p.ic_fs_scl_lcnt()
            .write(|w| w.set_ic_fs_scl_lcnt(lcnt as u16));
        p.ic_fs_spklen()
            .write(|w| w.set_ic_fs_spklen(if lcnt < 16 { 1 } else { (lcnt / 16) as u8 }));
        p.ic_sda_hold()
            .modify(|w| w.set_ic_sda_tx_hold(sda_tx_hold_count as u16));

        p.ic_enable().write(|w| w.set_enable(true));
        Ok(())
    }

    /// Pulse this peripheral's bit in `RESETS` (assert, brief delay,
    /// release, bounded wait for `reset_done`). Register state reverts to
    /// reset defaults; callers re-apply the clock config afterwards.
    fn reset_peripheral(&mut self) {
        let is_i2c0 = self.is_i2c0;
        pac::RESETS.reset().modify(|v| {
            if is_i2c0 {
                v.set_i2c0(true)
            } else {
                v.set_i2c1(true)
            }
        });
        cortex_m::asm::delay(750);
        pac::RESETS.reset().modify(|v| {
            if is_i2c0 {
                v.set_i2c0(false)
            } else {
                v.set_i2c1(false)
            }
        });
        // Bounded: a wedged reset sequence must never hang the caller that
        // is already recovering from a deadline expiry.
        for _ in 0..10_000u32 {
            let done = pac::RESETS.reset_done().read();
            if if is_i2c0 { done.i2c0() } else { done.i2c1() } {
                break;
            }
        }
    }

    /// Deterministic timeout recovery: `RESETS` pulse, re-init with the
    /// last configured clock, then `bus_clear()` — in that order, before
    /// the caller returns [`PioError::Timeout`].
    fn recover_after_timeout(&mut self) {
        self.reset_peripheral();
        // Same clock config as init / last `set_frequency_hz`; this config
        // was validated when applied, so re-applying cannot newly fail on
        // timing grounds. A failure here still leaves `bus_clear` + the
        // `Timeout` return intact.
        let _ = self.apply_config(self.freq_hz);
        self.bus_clear();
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
            pac::IO_BANK0.gpio(pin).ctrl().write(|w| w.set_funcsel(FUNCSEL_SIO));
            pac::PADS_BANK0.gpio(pin).modify(|w| {
                w.set_iso(false);
                w.set_ie(true);
                w.set_od(false);
                w.set_pue(true);
                w.set_pde(false);
                w.set_slewfast(false);
                w.set_drive(pac::pads::vals::Drive::_2M_A);
            });
        }

        let delay = || cortex_m::asm::delay(750); // ~5 us at 150 MHz (~100 kHz)
        // Idle: both lines released (pull-ups drive them high).
        pac::SIO.gpio_oe(0).value_clr().write_value(scl_mask | sda_mask);
        delay();

        let mut clocks = 0u8;
        while clocks < 9 && (pac::SIO.gpio_in(0).read() & sda_mask) == 0 {
            pac::SIO.gpio_oe(0).value_set().write_value(scl_mask);
            delay();
            pac::SIO.gpio_oe(0).value_clr().write_value(scl_mask);
            delay();
            clocks += 1;
        }

        // STOP: SDA low while SCL is high, then release SDA.
        pac::SIO.gpio_oe(0).value_set().write_value(sda_mask);
        delay();
        pac::SIO.gpio_oe(0).value_clr().write_value(scl_mask);
        delay();
        pac::SIO.gpio_oe(0).value_clr().write_value(sda_mask);
        delay();

        for &pin in &[self.scl_pin, self.sda_pin] {
            pac::IO_BANK0
                .gpio(pin as usize)
                .ctrl()
                .write(|w| w.set_funcsel(FUNCSEL_I2C));
        }

        if clocks > 0 {
            warn!("Servo I2C bus clear: {} SCL pulses + STOP", clocks);
        }
    }

    fn effective_deadline_ms(&self) -> u32 {
        self.deadline_ms.unwrap_or(CONTROL_TRANSACTION_DEADLINE_MS)
    }

    /// Point `IC_TAR` at `address` (only writable while disabled).
    fn setup(&self, address: u8) {
        let p = self.regs;
        p.ic_enable().write(|w| w.set_enable(false));
        p.ic_tar().write(|w| w.set_ic_tar(address as u16));
        p.ic_enable().write(|w| w.set_enable(true));
    }

    /// If `IC_TX_ABRT_SOURCE` is set, clear it and map the reason.
    fn read_abort_reason(&self) -> Option<PioError> {
        let p = self.regs;
        let abort = p.ic_tx_abrt_source().read();
        if abort.0 == 0 {
            return None;
        }
        // Reading `IC_CLR_TX_ABRT` also clears the reason register.
        let _ = p.ic_clr_tx_abrt().read();
        Some(
            if abort.abrt_7b_addr_noack() | abort.abrt_10addr1_noack() | abort.abrt_10addr2_noack()
            {
                PioError::NoAcknowledge
            } else if abort.arb_lost() {
                PioError::ArbitrationLoss
            } else {
                PioError::Bus
            },
        )
    }

    fn tx_fifo_full(&self) -> bool {
        FIFO_SIZE - self.regs.ic_txflr().read().txflr() == 0
    }

    fn rx_fifo_len(&self) -> u8 {
        self.regs.ic_rxflr().read().rxflr()
    }

    /// Push one command, waiting (bounded) for TX FIFO space first.
    fn push_cmd<F: FnOnce(&mut pac::i2c::regs::IcDataCmd)>(
        &self,
        deadline: Instant,
        configure: F,
    ) -> Result<(), PioError> {
        while self.tx_fifo_full() {
            if Instant::now() >= deadline {
                return Err(PioError::Timeout);
            }
            if let Some(err) = self.read_abort_reason() {
                return Err(err);
            }
        }
        if Instant::now() >= deadline {
            return Err(PioError::Timeout);
        }
        let mut cmd = pac::i2c::regs::IcDataCmd(0);
        configure(&mut cmd);
        self.regs.ic_data_cmd().write_value(cmd);
        Ok(())
    }

    fn write_internal(
        &self,
        write: &[u8],
        send_stop: bool,
        deadline: Instant,
    ) -> Result<(), PioError> {
        if write.is_empty() {
            return Err(PioError::Bus);
        }
        let p = self.regs;
        for (i, byte) in write.iter().enumerate() {
            let last = i == write.len() - 1;
            self.push_cmd(deadline, |w| {
                w.set_stop(send_stop && last);
                w.set_dat(*byte);
            })?;

            // Wait until this byte has left the shift register
            // (`TX_EMPTY_CTRL` is set, so `tx_empty` includes completion of
            // the most recently popped command).
            let mut abort: Option<PioError> = None;
            loop {
                if Instant::now() >= deadline {
                    return Err(PioError::Timeout);
                }
                if abort.is_none() {
                    abort = self.read_abort_reason();
                }
                if abort.is_some() || p.ic_raw_intr_stat().read().tx_empty() {
                    break;
                }
            }
            if abort.is_none() {
                abort = self.read_abort_reason();
            }

            if abort.is_some() || (send_stop && last) {
                // The hardware issues STOP automatically on abort; wait for
                // it (bounded) before reporting/completing.
                loop {
                    if Instant::now() >= deadline {
                        return Err(PioError::Timeout);
                    }
                    if abort.is_none() {
                        abort = self.read_abort_reason();
                    }
                    if p.ic_raw_intr_stat().read().stop_det() {
                        break;
                    }
                }
                let _ = p.ic_clr_stop_det().read();
            }
            if let Some(err) = abort {
                return Err(err);
            }
        }
        Ok(())
    }

    fn read_internal(
        &self,
        read: &mut [u8],
        restart: bool,
        send_stop: bool,
        deadline: Instant,
    ) -> Result<(), PioError> {
        if read.is_empty() {
            return Err(PioError::Bus);
        }
        let p = self.regs;
        let last_index = read.len() - 1;
        for (i, byte) in read.iter_mut().enumerate() {
            let first = i == 0;
            let last = i == last_index;
            self.push_cmd(deadline, |w| {
                w.set_restart(restart && first);
                w.set_stop(send_stop && last);
                w.set_cmd(true);
            })?;

            loop {
                if Instant::now() >= deadline {
                    return Err(PioError::Timeout);
                }
                if let Some(err) = self.read_abort_reason() {
                    return Err(err);
                }
                if self.rx_fifo_len() > 0 {
                    break;
                }
            }
            *byte = p.ic_data_cmd().read().dat();
        }
        Ok(())
    }

    fn transaction_inner(
        &mut self,
        address: u8,
        tx: &[u8],
        rx: &mut [u8],
        deadline: Instant,
    ) -> Result<(), PioError> {
        // 0x7E is the MIPI I3C broadcast CCC address. In a pure static-I2C build
        // there is no CCC to issue; treat it (and other reserved addresses) as
        // unacknowledged instead of ever putting a 0x7E header on the wire.
        if address < 0x08 || (address ^ 0x7E).count_ones() <= 1 {
            return Err(PioError::NoAcknowledge);
        }
        if tx.is_empty() && rx.is_empty() {
            return Err(PioError::Bus);
        }

        // Guard against a target holding SDA/SCL low: clear first and bail
        // if still stuck, rather than entering a transfer that can only
        // stall against the deadline.
        let line_mask = (1u32 << self.scl_pin) | (1u32 << self.sda_pin);
        if (pac::SIO.gpio_in(0).read() & line_mask) != line_mask {
            self.bus_clear();
            if (pac::SIO.gpio_in(0).read() & line_mask) != line_mask {
                return Err(PioError::Bus);
            }
        }
        if Instant::now() >= deadline {
            self.recover_after_timeout();
            return Err(PioError::Timeout);
        }

        self.setup(address);
        // Raw passthrough transfers arrive with an empty TX phase; register
        // transfers carry their explicit pointer/payload. No sentinel bytes.
        // `restart = false` on reads mirrors the replaced
        // `embassy_rp::i2c::I2c::transaction` op semantics: with
        // `IC_RESTART_EN` set, the hardware restarts only on a direction
        // change.
        let result = match (tx.is_empty(), rx.is_empty()) {
            (false, false) => self
                .write_internal(tx, false, deadline)
                .and_then(|()| self.read_internal(rx, false, true, deadline)),
            (false, true) => self.write_internal(tx, true, deadline),
            (true, false) => self.read_internal(rx, false, true, deadline),
            (true, true) => Err(PioError::Bus),
        };

        match result {
            Ok(()) => Ok(()),
            Err(PioError::Timeout) => {
                self.recover_after_timeout();
                Err(PioError::Timeout)
            }
            Err(err) => {
                self.bus_clear();
                Err(err)
            }
        }
    }
}

fn error_code(result: &Result<(), PioError>) -> u8 {
    match result {
        Ok(()) => 0,
        Err(PioError::Bus) => 1,
        Err(PioError::ArbitrationLoss) => 2,
        Err(PioError::NoAcknowledge) => 3,
        Err(PioError::Timeout) => 4,
        Err(PioError::Other) => 5,
    }
}

impl PioI3c for Rp2350I2cMaster {
    fn transaction(&mut self, address: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), PioError> {
        let started = Instant::now();
        let deadline_ms = self.effective_deadline_ms();
        let deadline = started + Duration::from_millis(deadline_ms as u64);
        let result = self.transaction_inner(address, tx, rx, deadline);

        let elapsed_us = started.elapsed().as_micros();
        if elapsed_us > SLOW_TRANSACTION_LOG_US {
            warn!(
                "Servo I2C slow transaction: addr=0x{:02x} tx_len={} rx_len={} elapsed_us={} deadline_ms={} ok={} err_code={}",
                address,
                tx.len(),
                rx.len(),
                elapsed_us,
                deadline_ms,
                result.is_ok(),
                error_code(&result),
            );
        }
        result
    }

    fn set_frequency_hz(&mut self, freq_hz: u32) -> Result<u32, PioError> {
        self.set_frequency(freq_hz)
    }

    fn frequency_hz(&self) -> u32 {
        self.freq_hz
    }

    fn set_transaction_deadline_ms(&mut self, deadline_ms: Option<u32>) {
        self.deadline_ms = deadline_ms;
    }

    fn transaction_deadline_ms(&self) -> Option<u32> {
        self.deadline_ms
    }
}
