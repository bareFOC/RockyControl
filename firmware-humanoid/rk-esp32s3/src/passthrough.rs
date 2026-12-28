//! ESP32-S3 bus-passthrough server (`--features passthrough`).
//!
//! Bridges `bareboot-passthrough`'s v1.1 [`PassthroughServer`] to `i3c_servo`'s
//! static I2C actuator buses so `bareConfig` can scan, configure, and calibrate
//! servos over the 2nd USB CDC-ACM interface of the composite USB-OTG FS device
//! (mirroring `rk-rp2350`).

#![cfg(feature = "passthrough")]

use core::cell::RefCell;

use bareboot_passthrough::{
    BUS_CAP_I2C, BUS_CAP_LOCAL, BUS_LOCAL, BusAccess, LocalControlTable, MAX_FRAME_LEN,
    PassthroughServer, StatusCode,
};
use critical_section::Mutex;
use rk_multibus::passthrough::PioPassthroughBus;

use crate::i3c_servo::{MAX_I3C_BUSES, is_fc_armed, set_passthrough_active, with_passthrough_buses};

pub const USB_NET_PASSTHROUGH_PORT: u16 = 7779;
const FW_VERSION: u32 = 0x0001_0000;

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
        self.local.read(reg, out)
    }

    fn local_write(&mut self, reg: u16, bytes: &[u8]) -> Result<(), StatusCode> {
        self.local.write(reg, bytes)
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

static SERVER: Mutex<RefCell<PassthroughServer<(), (), EspPassthroughBus>>> =
    Mutex::new(RefCell::new(PassthroughServer::new((), (), EspPassthroughBus::new())));

#[allow(dead_code)]
pub fn handle_frame(frame: &[u8], now_ms: u32, out: &mut [u8; MAX_FRAME_LEN]) -> usize {
    critical_section::with(|cs| {
        SERVER
            .borrow_ref_mut(cs)
            .handle_frame(frame, now_ms, out)
            .unwrap_or(0)
    })
}

#[allow(dead_code)]
pub fn poll_watchdog(now_ms: u32, out: &mut [u8; MAX_FRAME_LEN]) -> Option<usize> {
    critical_section::with(|cs| {
        SERVER
            .borrow_ref_mut(cs)
            .poll(now_ms, out)
            .ok()
            .flatten()
    })
}

#[allow(dead_code)]
pub fn force_exit() {
    critical_section::with(|cs| {
        let _ = SERVER.borrow_ref_mut(cs).force_exit();
    });
}
