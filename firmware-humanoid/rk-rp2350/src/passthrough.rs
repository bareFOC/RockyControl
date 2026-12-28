//! RP2350 bus-passthrough server (`--features passthrough`).
//!
//! Bridges `bareboot-passthrough`'s v1.1 [`PassthroughServer`] to
//! `i3c_simplefoc`'s PIO I3C buses so `bareConfig` can scan, configure, and
//! calibrate servos over the 2nd USB CDC-ACM port
//! (`--features usb-cdc,passthrough`) or UDP `:7779`
//! (`--features usb-net,passthrough`) while Rocky is disarmed (`Teach`).

#![cfg(feature = "passthrough")]

use core::cell::RefCell;

use bareboot_passthrough::{
    BUS_CAP_I2C, BUS_CAP_LOCAL, BUS_LOCAL, BusAccess, LocalControlTable, PassthroughServer,
    StatusCode, MAX_FRAME_LEN,
};
use critical_section::Mutex;
use rk_multibus::passthrough::PioPassthroughBus;

use crate::i3c_simplefoc::{
    MAX_I3C_BUSES, bus_frequency_hz, is_fc_armed, set_bus_frequency_hz, set_passthrough_active,
    with_passthrough_buses,
};

/// Local passthrough register: read/write I2C bus clock in Hz (`u32` LE, `400_000..=1_000_000`).
/// `0x0020` applies to all buses (reads bus 0); `0x0021` = bus 0, `0x0022` = bus 1.
const LOCAL_REG_I2C_FREQ_ALL: u16 = 0x0020;
const LOCAL_REG_I2C_FREQ_BUS0: u16 = 0x0021;
const LOCAL_REG_I2C_FREQ_BUS1: u16 = 0x0022;

/// UDP port exposed on `usb-net` for BareFOC passthrough datagrams.
#[allow(dead_code)]
pub const USB_NET_PASSTHROUGH_PORT: u16 = 7779;

const FW_VERSION: u32 = 0x0001_0000;

struct RpPassthroughBus {
    local: LocalControlTable,
}

impl RpPassthroughBus {
    const fn new() -> Self {
        Self {
            local: LocalControlTable::new(FW_VERSION, BUS_CAP_I2C | BUS_CAP_LOCAL),
        }
    }
}

impl BusAccess for RpPassthroughBus {
    fn supported_buses(&self) -> u32 {
        BUS_CAP_I2C | BUS_CAP_LOCAL
    }

    fn firmware_version(&self) -> u32 {
        FW_VERSION
    }

    fn local_read(&mut self, reg: u16, out: &mut [u8]) -> Result<(), StatusCode> {
        #[cfg(feature = "i3c-servo-bus")]
        self.local.set_error_flags(crate::pio_i3c::last_arb_diag());
        #[cfg(feature = "i2c-servo-bus")]
        self.local.set_error_flags(embassy_rp::pac::SIO.gpio_in(0).read());
        match reg {
            LOCAL_REG_I2C_FREQ_ALL | LOCAL_REG_I2C_FREQ_BUS0 | LOCAL_REG_I2C_FREQ_BUS1 => {
                if out.len() < 4 {
                    return Err(StatusCode::InvalidLength);
                }
                let bus = if reg == LOCAL_REG_I2C_FREQ_BUS1 { 1 } else { 0 };
                let hz = bus_frequency_hz(bus).map_err(|_| StatusCode::InvalidBus)?;
                out[..4].copy_from_slice(&hz.to_le_bytes());
                Ok(())
            }
            _ => self.local.read(reg, out),
        }
    }

    fn local_write(&mut self, reg: u16, bytes: &[u8]) -> Result<(), StatusCode> {
        match reg {
            LOCAL_REG_I2C_FREQ_ALL | LOCAL_REG_I2C_FREQ_BUS0 | LOCAL_REG_I2C_FREQ_BUS1 => {
                if bytes.len() != 4 {
                    return Err(StatusCode::InvalidLength);
                }
                let hz = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
                let target = match reg {
                    LOCAL_REG_I2C_FREQ_BUS0 => Some(0),
                    LOCAL_REG_I2C_FREQ_BUS1 => Some(1),
                    _ => None,
                };
                set_bus_frequency_hz(target, hz).map_err(|_| StatusCode::InvalidLength)?;
                Ok(())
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
            #[cfg(feature = "i3c-servo-bus")]
            {
                let idx = bus as usize;
                if let Some(Some(pio)) = buses.get_mut(idx) {
                    // Assign any unassigned I3C targets (without resetting already-assigned DAs
                    // and without reusing an address already claimed on the bus).
                    for addr in 0x40u8..0x48u8 {
                        if pio.probe(addr).is_ok() {
                            continue;
                        }
                        if pio.transaction(0x7E, &[0x07, addr], &mut []).is_err() {
                            break;
                        }
                    }
                }
            }
            // Static I2C targets already respond at their provisioned address;
            // issuing 0x7E/ENTDAA here would be a no-op at best and a corrupt
            // broadcast at worst.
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

static SERVER: Mutex<RefCell<PassthroughServer<(), (), RpPassthroughBus>>> =
    Mutex::new(RefCell::new(PassthroughServer::new((), (), RpPassthroughBus::new())));

/// Handle one incoming passthrough frame and return the response length.
pub fn handle_frame(frame: &[u8], now_ms: u32, out: &mut [u8; MAX_FRAME_LEN]) -> usize {
    critical_section::with(|cs| {
        SERVER
            .borrow_ref_mut(cs)
            .handle_frame(frame, now_ms, out)
            .unwrap_or(0)
    })
}

/// Poll the passthrough watchdog; returns `Some(len)` if an automatic `RESP_EXIT`
/// notification was emitted.
pub fn poll_watchdog(now_ms: u32, out: &mut [u8; MAX_FRAME_LEN]) -> Option<usize> {
    critical_section::with(|cs| {
        SERVER
            .borrow_ref_mut(cs)
            .poll(now_ms, out)
            .ok()
            .flatten()
    })
}

/// Force-exit passthrough on USB link loss.
#[allow(dead_code)]
pub fn force_exit() {
    critical_section::with(|cs| {
        let _ = SERVER.borrow_ref_mut(cs).force_exit();
    });
}
