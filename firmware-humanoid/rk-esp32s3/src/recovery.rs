//! Hands-free crash recovery, RTC crash-loop guard, and post-mortem diagnostics
//! for ESP32-S3 (`rk-esp32s3`).
//!
//! No UART0 is used (`GPIO43`/`GPIO44` are unexposed on this board). Instead:
//! 1. **Panic handler** writes `file:line:col: <message>` into persistent RTC RAM,
//!    latches `LPWR.option1.force_download_boot`, and calls `software_reset()` so the
//!    board immediately re-enumerates as ROM USB-OTG download mode (`303a:0009`).
//! 2. **RTC crash-loop guard** counts consecutive TIMG0 MWDT / panic resets across
//!    reboots. After [`MAX_CONSECUTIVE_FAILURES`] crashes without surviving
//!    [`HEALTHY_UPTIME_TICKS`], the board automatically latches `303a:0009` on boot.
//! 3. **Post-mortem diagnostics** are exposed over `BUS_LOCAL` registers on the
//!    passthrough USB CDC-ACM interface (`if02`) so crashes can be read back cleanly
//!    over the single USB port after recovery.

use core::fmt::{self, Write};
use core::panic::PanicInfo;
use core::sync::atomic::{AtomicU32, Ordering};

use esp_hal::rtc_cntl::SocResetReason;

const RECOVERY_MAGIC: u32 = 0x524B_5333; // "RKS3"
pub const CRASH_BUF_LEN: usize = 256;
pub const MAX_CONSECUTIVE_FAILURES: u32 = 3;
/// 5 seconds at 200 Hz control rate.
pub const HEALTHY_UPTIME_TICKS: u32 = 1_000;

#[repr(C)]
#[derive(Clone, Copy)]
struct RecoveryState {
    magic: u32,
    consecutive_failures: u32,
    last_reset_reason: u32,
    pending_panic: u32,
    crash_len: u32,
    crash_buf: [u8; CRASH_BUF_LEN],
    checksum: u32,
}

impl RecoveryState {
    const fn zeroed() -> Self {
        Self {
            magic: RECOVERY_MAGIC,
            consecutive_failures: 0,
            last_reset_reason: 0,
            pending_panic: 0,
            crash_len: 0,
            crash_buf: [0u8; CRASH_BUF_LEN],
            checksum: 0,
        }
    }

    fn compute_checksum(&self) -> u32 {
        let mut h: u32 = 0x811C_9DC5;
        let mix = |h: &mut u32, v: u32| {
            for b in v.to_le_bytes() {
                *h ^= b as u32;
                *h = h.wrapping_mul(0x0100_0193);
            }
        };
        mix(&mut h, self.magic);
        mix(&mut h, self.consecutive_failures);
        mix(&mut h, self.last_reset_reason);
        mix(&mut h, self.pending_panic);
        mix(&mut h, self.crash_len);
        let n = (self.crash_len as usize).min(CRASH_BUF_LEN);
        for &b in &self.crash_buf[..n] {
            h ^= b as u32;
            h = h.wrapping_mul(0x0100_0193);
        }
        h
    }

    fn is_valid(&self) -> bool {
        self.magic == RECOVERY_MAGIC
            && (self.crash_len as usize) <= CRASH_BUF_LEN
            && self.checksum == self.compute_checksum()
    }

    fn seal(&mut self) {
        self.magic = RECOVERY_MAGIC;
        self.checksum = self.compute_checksum();
    }
}

/// Fixed address near the top of ESP32-S3 RTC Slow RAM (`0x5000_0000..0x5000_2000`, 8 KiB).
///
/// Stored outside `esp-hal`'s `.rtc_fast.persistent` section because
/// `esptool --after watchdog-reset` triggers Super WDT, which reports
/// `SocResetReason::ChipPowerOn` (0x01) and causes `esp-hal`'s `__init_persistent`
/// to zero `.rtc_fast.persistent`. Integrity across cold power-on is guaranteed
/// by [`RECOVERY_MAGIC`] + FNV-1a checksum.
const RTC_RECOVERY_ADDR: usize = 0x5000_1E00;
const _: () = assert!(core::mem::size_of::<RecoveryState>() <= 512);

#[inline]
unsafe fn recovery_ptr() -> *mut RecoveryState {
    RTC_RECOVERY_ADDR as *mut RecoveryState
}

// Live runtime counters exposed over BUS_LOCAL.
static LAST_RESET_REASON: AtomicU32 = AtomicU32::new(0);
static BOOT_FAILURE_COUNT: AtomicU32 = AtomicU32::new(0);
static CONTROL_TICKS: AtomicU32 = AtomicU32::new(0);
static MAX_STEP_US: AtomicU32 = AtomicU32::new(0);
static HEALTHY_CLEARED: AtomicU32 = AtomicU32::new(0);

/// Immediately reboots the ESP32-S3 into ROM USB-OTG download mode (`303a:0009`).
///
/// NOTE: Do NOT clear `LPWR.usb_conf.{sw_hw_usb_phy_sel, sw_usb_phy_sel}` while
/// `USB_FS` is active — verified on hardware that clearing them hangs without
/// dropping D+. Leaving them set reliably disconnects and enumerates `303a:0009`.
#[inline]
pub fn enter_download_mode_sync() -> ! {
    esp_hal::peripherals::LPWR::regs()
        .option1()
        .modify(|_, w| w.force_download_boot().set_bit());
    esp_hal::system::software_reset();
}

/// Checks whether `reason` represents an application TIMG0 watchdog reset.
///
/// `CoreRtcWdt` / `SysRtcWdt` are intentionally excluded because `esptool --after
/// watchdog-reset` uses the RTC watchdog for normal post-flash reboots.
#[inline]
fn is_app_wdt_reset(reason: Option<SocResetReason>) -> bool {
    matches!(
        reason,
        Some(SocResetReason::CoreMwdt0 | SocResetReason::CpuMwdt0)
    )
}

/// Must be called at the very top of `main()`, before initializing I2C or USB-OTG.
///
/// Returns `(reset_reason_code, consecutive_failures)`. If consecutive failures
/// reach [`MAX_CONSECUTIVE_FAILURES`], resets the counter and immediately reboots
/// into ROM download mode (`303a:0009`).
pub fn on_boot() -> (u32, u32) {
    let reason = esp_hal::system::reset_reason();
    let reason_code = reason.map_or(0, |r| r as u32);
    LAST_RESET_REASON.store(reason_code, Ordering::Relaxed);

    critical_section::with(|_| unsafe {
        let state = &mut *recovery_ptr();
        if !state.is_valid() {
            *state = RecoveryState::zeroed();
        }
        state.last_reset_reason = reason_code;

        let crashed = state.pending_panic != 0 || is_app_wdt_reset(reason);
        state.pending_panic = 0;

        if crashed {
            state.consecutive_failures = state.consecutive_failures.saturating_add(1);
        }
        let failures = state.consecutive_failures;
        BOOT_FAILURE_COUNT.store(failures, Ordering::Relaxed);

        if failures >= MAX_CONSECUTIVE_FAILURES {
            // Reset the counter before latching download mode so the next flash boots cleanly.
            state.consecutive_failures = 0;
            state.seal();
            enter_download_mode_sync();
        }
        state.seal();
        (reason_code, failures)
    })
}

/// Records one completed 200 Hz control tick and updates `max_step_us`.
/// Clears `consecutive_failures` once the firmware survives [`HEALTHY_UPTIME_TICKS`].
pub fn record_control_tick(step_us: u32) {
    let ticks = CONTROL_TICKS.fetch_add(1, Ordering::Relaxed).wrapping_add(1);
    let mut prev = MAX_STEP_US.load(Ordering::Relaxed);
    while step_us > prev {
        match MAX_STEP_US.compare_exchange_weak(
            prev,
            step_us,
            Ordering::Relaxed,
            Ordering::Relaxed,
        ) {
            Ok(_) => break,
            Err(cur) => prev = cur,
        }
    }

    if ticks >= HEALTHY_UPTIME_TICKS && HEALTHY_CLEARED.swap(1, Ordering::Relaxed) == 0 {
        critical_section::with(|_| unsafe {
            let state = &mut *recovery_ptr();
            if state.is_valid() && state.consecutive_failures != 0 {
                state.consecutive_failures = 0;
                state.seal();
                BOOT_FAILURE_COUNT.store(0, Ordering::Relaxed);
            }
        });
    }
}

pub fn last_reset_reason() -> u32 {
    LAST_RESET_REASON.load(Ordering::Relaxed)
}

pub fn consecutive_failures() -> u32 {
    BOOT_FAILURE_COUNT.load(Ordering::Relaxed)
}

pub fn control_ticks() -> u32 {
    CONTROL_TICKS.load(Ordering::Relaxed)
}

pub fn max_step_us() -> u32 {
    MAX_STEP_US.load(Ordering::Relaxed)
}

pub fn crash_len() -> u32 {
    critical_section::with(|_| unsafe {
        let state = &*recovery_ptr();
        if state.is_valid() {
            state.crash_len.min(CRASH_BUF_LEN as u32)
        } else {
            0
        }
    })
}

pub fn read_crash_chunk(offset: usize, out: &mut [u8]) -> usize {
    critical_section::with(|_| unsafe {
        let state = &*recovery_ptr();
        if !state.is_valid() {
            out.fill(0);
            return 0;
        }
        let len = (state.crash_len as usize).min(CRASH_BUF_LEN);
        if offset >= len {
            out.fill(0);
            return 0;
        }
        let avail = len - offset;
        let copy = out.len().min(avail);
        out[..copy].copy_from_slice(&state.crash_buf[offset..offset + copy]);
        if copy < out.len() {
            out[copy..].fill(0);
        }
        copy
    })
}

pub fn clear_crash() {
    critical_section::with(|_| unsafe {
        let state = &mut *recovery_ptr();
        if !state.is_valid() {
            *state = RecoveryState::zeroed();
        }
        state.crash_len = 0;
        state.pending_panic = 0;
        state.consecutive_failures = 0;
        state.seal();
        BOOT_FAILURE_COUNT.store(0, Ordering::Relaxed);
    });
}

struct BufWriter<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl Write for BufWriter<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let bytes = s.as_bytes();
        let rem = self.buf.len().saturating_sub(self.pos);
        let n = bytes.len().min(rem);
        self.buf[self.pos..self.pos + n].copy_from_slice(&bytes[..n]);
        self.pos += n;
        Ok(())
    }
}

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    critical_section::with(|_| unsafe {
        let state = &mut *recovery_ptr();
        if !state.is_valid() {
            *state = RecoveryState::zeroed();
        }
        state.pending_panic = 1;
        state.crash_len = 0;
        let mut writer = BufWriter {
            buf: &mut state.crash_buf,
            pos: 0,
        };
        if let Some(loc) = info.location() {
            let _ = write!(writer, "{}:{}:{}: ", loc.file(), loc.line(), loc.column());
        }
        let _ = write!(writer, "{}", info.message());
        state.crash_len = writer.pos as u32;
        state.seal();
    });
    enter_download_mode_sync();
}
