//! ESP32-S3 bus-passthrough server (`--features passthrough`).
//!
//! Bridges `bareboot-passthrough`'s v2 [`PassthroughServer`] to `i3c_servo`'s
//! static I2C actuator buses so `bareConfig` can scan, configure, and calibrate
//! servos over the 2nd USB CDC-ACM interface of the composite USB-OTG FS device
//! (mirroring `rk-rp2350`).

#![cfg(feature = "passthrough")]

use bareboot_passthrough::{
    BUS_CAP_I2C, BUS_CAP_LOCAL, BUS_LOCAL, BusAccess, LocalControlTable, MAX_FRAME_LEN,
    PassthroughServer, StatusCode,
};
use rk_multibus::passthrough::PioPassthroughBus;
use spin::Mutex;

use crate::i3c_servo::{MAX_I3C_BUSES, is_fc_armed, set_passthrough_active, with_passthrough_buses};

pub const USB_NET_PASSTHROUGH_PORT: u16 = 7779;
const FW_VERSION: u32 = 0x0001_0000;

/// ESP32-S3 post-mortem & runtime diagnostic registers on `BUS_LOCAL` (`0xF0`).
const LOCAL_REG_RESET_REASON: u16 = 0x0040;
const LOCAL_REG_BOOT_FAILURES: u16 = 0x0041;
const LOCAL_REG_CONTROL_TICKS: u16 = 0x0042;
const LOCAL_REG_MAX_STEP_US: u16 = 0x0043;
const LOCAL_REG_CRASH_LEN: u16 = 0x0044;
const LOCAL_REG_REBOOT_DOWNLOAD: u16 = 0x0045;
const LOCAL_REG_CLEAR_CRASH: u16 = 0x0046;
const LOCAL_REG_CRASH_BUF_BASE: u16 = 0x0050;
const LOCAL_REG_CRASH_BUF_END: u16 = 0x005F;
const REBOOT_DOWNLOAD_MAGIC: u32 = 0xDEAD_B007;
#[cfg(feature = "test-recovery")]
const LOCAL_REG_TEST_PANIC: u16 = 0x00F0;
#[cfg(feature = "test-recovery")]
const LOCAL_REG_TEST_WDT_STALL: u16 = 0x00F1;

struct EspPassthroughBus {
    local: LocalControlTable,
}

impl EspPassthroughBus {
    const fn new() -> Self {
        Self {
            local: LocalControlTable::new(FW_VERSION, BUS_CAP_I2C | BUS_CAP_LOCAL),
        }
    }
}

impl BusAccess for EspPassthroughBus {
    fn supported_buses(&self) -> u32 {
        BUS_CAP_I2C | BUS_CAP_LOCAL
    }

    fn firmware_version(&self) -> u32 {
        FW_VERSION
    }

    fn local_read(&mut self, reg: u16, out: &mut [u8]) -> Result<(), StatusCode> {
        let write_u32 = |val: u32, dst: &mut [u8]| -> Result<(), StatusCode> {
            if dst.len() < 4 {
                return Err(StatusCode::InvalidLength);
            }
            dst[..4].copy_from_slice(&val.to_le_bytes());
            Ok(())
        };
        match reg {
            LOCAL_REG_RESET_REASON => write_u32(crate::recovery::last_reset_reason(), out),
            LOCAL_REG_BOOT_FAILURES => write_u32(crate::recovery::consecutive_failures(), out),
            LOCAL_REG_CONTROL_TICKS => write_u32(crate::recovery::control_ticks(), out),
            LOCAL_REG_MAX_STEP_US => write_u32(crate::recovery::max_step_us(), out),
            LOCAL_REG_CRASH_LEN => write_u32(crate::recovery::crash_len(), out),
            LOCAL_REG_CRASH_BUF_BASE..=LOCAL_REG_CRASH_BUF_END => {
                let offset = ((reg - LOCAL_REG_CRASH_BUF_BASE) as usize) * 16;
                crate::recovery::read_crash_chunk(offset, out);
                Ok(())
            }
            #[cfg(feature = "bench-sim")]
            0x0060..=0x007F => match crate::bench_sim::read_reg(reg) {
                Some(v) => write_u32(v, out),
                None => Err(StatusCode::InvalidBus),
            },
            _ => self.local.read(reg, out),
        }
    }

    fn local_write(&mut self, reg: u16, bytes: &[u8]) -> Result<(), StatusCode> {
        match reg {
            LOCAL_REG_REBOOT_DOWNLOAD => {
                if bytes.len() != 4 {
                    return Err(StatusCode::InvalidLength);
                }
                let magic = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
                if magic != REBOOT_DOWNLOAD_MAGIC {
                    return Err(StatusCode::InvalidLength);
                }
                crate::recovery::enter_download_mode_sync();
            }
            LOCAL_REG_CLEAR_CRASH => {
                crate::recovery::clear_crash();
                Ok(())
            }
            #[cfg(feature = "test-recovery")]
            LOCAL_REG_TEST_PANIC => {
                panic!("recovery test panic");
            }
            #[cfg(feature = "test-recovery")]
            LOCAL_REG_TEST_WDT_STALL => {
                loop {
                    core::hint::spin_loop();
                }
            }
            _ => self.local.write(reg, bytes),
        }
    }

    fn write(&mut self, bus: u8, node: u8, reg: u16, bytes: &[u8]) -> Result<(), StatusCode> {
        if bus == BUS_LOCAL {
            return self.local_write(reg, bytes);
        }
        with_passthrough_buses(|buses| {
            let mut adapter = PioPassthroughBus::<MAX_I3C_BUSES>::new(
                FW_VERSION,
                [
                    buses[0].take(),
                    buses[1].take(),
                    buses[2].take(),
                    buses[3].take(),
                ],
                is_fc_armed,
                set_passthrough_active,
            );
            adapter.write(bus, node, reg, bytes)
        })
    }

    fn read(&mut self, bus: u8, node: u8, reg: u16, out: &mut [u8]) -> Result<(), StatusCode> {
        if bus == BUS_LOCAL {
            return self.local_read(reg, out);
        }
        with_passthrough_buses(|buses| {
            let mut adapter = PioPassthroughBus::<MAX_I3C_BUSES>::new(
                FW_VERSION,
                [
                    buses[0].take(),
                    buses[1].take(),
                    buses[2].take(),
                    buses[3].take(),
                ],
                is_fc_armed,
                set_passthrough_active,
            );
            adapter.read(bus, node, reg, out)
        })
    }

    fn raw_write(&mut self, bus: u8, node: u8, payload: &[u8]) -> Result<(), StatusCode> {
        with_passthrough_buses(|buses| {
            let mut adapter = PioPassthroughBus::<MAX_I3C_BUSES>::new(
                FW_VERSION,
                [
                    buses[0].take(),
                    buses[1].take(),
                    buses[2].take(),
                    buses[3].take(),
                ],
                is_fc_armed,
                set_passthrough_active,
            );
            adapter.raw_write(bus, node, payload)
        })
    }

    fn raw_read(&mut self, bus: u8, node: u8, out: &mut [u8]) -> Result<usize, StatusCode> {
        with_passthrough_buses(|buses| {
            let mut adapter = PioPassthroughBus::<MAX_I3C_BUSES>::new(
                FW_VERSION,
                [
                    buses[0].take(),
                    buses[1].take(),
                    buses[2].take(),
                    buses[3].take(),
                ],
                is_fc_armed,
                set_passthrough_active,
            );
            adapter.raw_read(bus, node, out)
        })
    }

    fn send_packet(&mut self, _bus: u8, _packet: &[u8]) -> Result<(), StatusCode> {
        Err(StatusCode::InvalidBus)
    }

    fn scan_i2c(&mut self, bus: u8, mask: &mut [u8; 16]) -> Result<(), StatusCode> {
        with_passthrough_buses(|buses| {
            let mut adapter = PioPassthroughBus::<MAX_I3C_BUSES>::new(
                FW_VERSION,
                [
                    buses[0].take(),
                    buses[1].take(),
                    buses[2].take(),
                    buses[3].take(),
                ],
                is_fc_armed,
                set_passthrough_active,
            );
            adapter.scan_i2c(bus, mask)
        })
    }

    fn broadcast_disarm(&mut self) -> Result<(), StatusCode> {
        with_passthrough_buses(|buses| {
            let mut adapter = PioPassthroughBus::<MAX_I3C_BUSES>::new(
                FW_VERSION,
                [
                    buses[0].take(),
                    buses[1].take(),
                    buses[2].take(),
                    buses[3].take(),
                ],
                is_fc_armed,
                set_passthrough_active,
            );
            adapter.broadcast_disarm()
        })
    }

    fn all_disarmed(&mut self) -> bool {
        let armed = is_fc_armed();
        self.local.set_fc_armed(armed);
        !armed
    }

    fn set_passthrough_active(&mut self, active: bool) {
        self.local.set_mode_state(active);
        set_passthrough_active(active);
    }
}

// Use `spin::Mutex` instead of `critical_section::Mutex` so blocking hardware
// I2C transactions (`raw_write`, `raw_read`, `scan_i2c`) never hold interrupts
// disabled across USB-OTG DWC2, TIMG0, and the 200 Hz control/watchdog loop.
static SERVER: Mutex<PassthroughServer<(), (), EspPassthroughBus>> =
    Mutex::new(PassthroughServer::new((), (), EspPassthroughBus::new()));

#[allow(dead_code)]
pub fn handle_frame(frame: &[u8], now_ms: u32, out: &mut [u8; MAX_FRAME_LEN]) -> usize {
    SERVER
        .try_lock()
        .and_then(|mut server| server.handle_frame(frame, now_ms, out).ok())
        .unwrap_or(0)
}

#[allow(dead_code)]
pub fn poll_watchdog(now_ms: u32, out: &mut [u8; MAX_FRAME_LEN]) -> Option<usize> {
    SERVER
        .try_lock()
        .and_then(|mut server| server.poll(now_ms, out).ok().flatten())
}

#[allow(dead_code)]
pub fn force_exit() {
    if let Some(mut server) = SERVER.try_lock() {
        let _ = server.force_exit();
    }
}
