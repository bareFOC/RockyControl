//! Shared BareFOC bus-passthrough adapter and stream framer (`--features passthrough`).
//!
//! Bridges `barefoc_passthrough::PassthroughServer` to Rocky's [`PioI3c`] bus
//! boundary so both RP2350 and ESP32-P4 expose the exact same safety-gated
//! passthrough protocol (`OP_ENTER` requires `all_disarmed()`, watchdog/exit
//! broadcasts `REG_TORQUE_ENABLE = 0` and restores normal 200 Hz control).

use barefoc_master::{
    bus_kind, BusKind, I2cTransport, Transport, TransportError, BROADCAST_ID,
    BUS_I2C_BASE, PT_HEADER_LEN, PT_MAX_PAYLOAD,
    PT_OVERHEAD, PT_SYNC, REG_TORQUE_ENABLE,
};
pub use barefoc_master::{BUS_CAP_I2C, BUS_CAP_LOCAL, BUS_LOCAL, MAX_FRAME_LEN, StatusCode};
pub use barefoc_passthrough::{
    BusAccess, LocalControlTable, Mode, PassthroughServer, ServerError, DEFAULT_WATCHDOG_MS,
};

use crate::transport::{PioError, PioI3c, PioI3cBus};

const PT_I2C_FRAME_CAP: usize = 2 + PT_MAX_PAYLOAD;
const I2C_SCAN_START: u8 = 0x08;
const I2C_SCAN_END: u8 = 0x77;

/// Wrapper allowing `&mut dyn PioI3c` to be passed to [`PioI3cBus`].
struct DynPioRef<'a>(&'a mut dyn PioI3c);

impl PioI3c for DynPioRef<'_> {
    fn transaction(&mut self, address: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), PioError> {
        self.0.transaction(address, tx, rx)
    }

    fn probe(&mut self, address: u8) -> Result<(), PioError> {
        self.0.probe(address)
    }
}

fn map_transport_err<E>(err: TransportError<E>) -> StatusCode {
    match err {
        TransportError::NoAcknowledge => StatusCode::BusNak,
        TransportError::Timeout => StatusCode::BusTimeout,
        TransportError::BufferTooSmall | TransportError::InvalidAddress(_) => {
            StatusCode::InvalidLength
        }
        TransportError::Bus(_) => StatusCode::BusNak,
        TransportError::Protocol(_) => StatusCode::ExecutionFault,
    }
}

/// Incremental byte-stream framer for BareFOC passthrough packets.
///
/// Resynchronizes on [`PT_SYNC`] (`0xA5`), reads the 8-byte header to learn
/// `payload_len`, and yields complete `[0xA5..crc16]` slices to `on_frame`.
pub struct PassthroughFramer {
    buf: [u8; MAX_FRAME_LEN],
    len: usize,
    expected_len: Option<usize>,
}

impl Default for PassthroughFramer {
    fn default() -> Self {
        Self::new()
    }
}

impl PassthroughFramer {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; MAX_FRAME_LEN],
            len: 0,
            expected_len: None,
        }
    }

    pub fn reset(&mut self) {
        self.len = 0;
        self.expected_len = None;
    }

    /// Push a single byte; when a complete frame is assembled, copies it into
    /// `out` and returns its byte length.
    pub fn push_byte(&mut self, b: u8, out: &mut [u8; MAX_FRAME_LEN]) -> Option<usize> {
        if self.len == 0 && b != PT_SYNC {
            return None;
        }
        if self.len < MAX_FRAME_LEN {
            self.buf[self.len] = b;
            self.len += 1;
        } else {
            self.reset();
            return None;
        }

        if self.expected_len.is_none() && self.len == PT_HEADER_LEN {
            let payload_len = self.buf[7] as usize;
            if payload_len > PT_MAX_PAYLOAD {
                self.reset();
                return None;
            }
            self.expected_len = Some(PT_OVERHEAD + payload_len);
        }

        if let Some(total) = self.expected_len {
            if self.len >= total {
                out[..total].copy_from_slice(&self.buf[..total]);
                self.reset();
                return Some(total);
            }
        }
        None
    }

    /// Push incoming bytes from a USB CDC-ACM stream and invoke `on_frame` for
    /// each complete frame.
    pub fn push_bytes(&mut self, bytes: &[u8], mut on_frame: impl FnMut(&[u8])) {
        let mut scratch = [0u8; MAX_FRAME_LEN];
        for &b in bytes {
            if let Some(total) = self.push_byte(b, &mut scratch) {
                on_frame(&scratch[..total]);
            }
        }
    }
}

/// [`BusAccess`] implementation bridging `barefoc-passthrough` to `N` [`PioI3c`]
/// actuator buses and a [`LocalControlTable`] (`0xF0`).
pub struct PioPassthroughBus<'a, const N: usize> {
    pub local: LocalControlTable,
    pub buses: [Option<&'a mut dyn PioI3c>; N],
    firmware_version: u32,
    is_fc_armed: fn() -> bool,
    on_active_changed: fn(bool),
}

impl<'a, const N: usize> PioPassthroughBus<'a, N> {
    pub fn new(
        firmware_version: u32,
        buses: [Option<&'a mut dyn PioI3c>; N],
        is_fc_armed: fn() -> bool,
        on_active_changed: fn(bool),
    ) -> Self {
        let mut local = LocalControlTable::new(firmware_version, BUS_CAP_I2C | BUS_CAP_LOCAL);
        local.set_fc_armed(is_fc_armed());
        Self {
            local,
            buses,
            firmware_version,
            is_fc_armed,
            on_active_changed,
        }
    }

    fn i2c_bus<'b>(&'b mut self, bus: u8) -> Result<&'b mut (dyn PioI3c + 'a), StatusCode> {
        match bus_kind(bus) {
            BusKind::I2c => {
                let idx = (bus - BUS_I2C_BASE) as usize;
                self.buses
                    .get_mut(idx)
                    .and_then(|slot| slot.as_deref_mut())
                    .ok_or(StatusCode::InvalidBus)
            }
            _ => Err(StatusCode::InvalidBus),
        }
    }
}

impl<const N: usize> BusAccess for PioPassthroughBus<'_, N> {
    fn supported_buses(&self) -> u32 {
        BUS_CAP_I2C | BUS_CAP_LOCAL
    }

    fn firmware_version(&self) -> u32 {
        self.firmware_version
    }

    fn local_read(&mut self, reg: u16, out: &mut [u8]) -> Result<(), StatusCode> {
        self.local.read(reg, out)
    }

    fn local_write(&mut self, reg: u16, bytes: &[u8]) -> Result<(), StatusCode> {
        self.local.write(reg, bytes)
    }

    fn write(&mut self, bus: u8, node: u8, reg: u16, bytes: &[u8]) -> Result<(), StatusCode> {
        if bus_kind(bus) == BusKind::Local {
            return self.local.write(reg, bytes);
        }
        let pio = self.i2c_bus(bus)?;
        let mut i2c = PioI3cBus::new(DynPioRef(pio));
        I2cTransport::<_, PT_I2C_FRAME_CAP>::new(&mut i2c)
            .write(node, reg, bytes)
            .map_err(map_transport_err)
    }

    fn read(&mut self, bus: u8, node: u8, reg: u16, out: &mut [u8]) -> Result<(), StatusCode> {
        if bus_kind(bus) == BusKind::Local {
            return self.local.read(reg, out);
        }
        let pio = self.i2c_bus(bus)?;
        if reg == 0xFFFF {
            return pio.transaction(node, &[0xFF, 0xFF], out).map_err(|err| match err {
                PioError::NoAcknowledge => StatusCode::BusNak,
                _ => StatusCode::BusTimeout,
            });
        }
        let mut i2c = PioI3cBus::new(DynPioRef(pio));
        I2cTransport::<_, PT_I2C_FRAME_CAP>::new(&mut i2c)
            .read(node, reg, out)
            .map_err(map_transport_err)
    }

    fn send_packet(&mut self, _bus: u8, _packet: &[u8]) -> Result<(), StatusCode> {
        Err(StatusCode::InvalidBus)
    }

    fn scan_i2c(&mut self, bus: u8, mask: &mut [u8; 16]) -> Result<(), StatusCode> {
        mask.fill(0);
        let pio = self.i2c_bus(bus)?;
        for addr in I2C_SCAN_START..=I2C_SCAN_END {
            // In I3C mode skip the 1-bit-from-0x7E addresses that STM32H503
            // I3C2 treats as a corrupted broadcast header. Static I2C targets
            // have no such restriction, so scan the full 7-bit range there.
            #[cfg(not(feature = "static-i2c"))]
            if (addr ^ 0x7E).count_ones() <= 1 {
                continue;
            }
            if pio.probe(addr).is_ok() {
                mask[(addr >> 3) as usize] |= 1u8 << (addr & 0x07);
            }
        }
        Ok(())
    }

    fn broadcast_disarm(&mut self) -> Result<(), StatusCode> {
        for slot in &mut self.buses {
            if let Some(pio) = slot.as_deref_mut() {
                let mut i2c = PioI3cBus::new(DynPioRef(pio));
                let _ = I2cTransport::<_, PT_I2C_FRAME_CAP>::new(&mut i2c).write(
                    BROADCAST_ID,
                    REG_TORQUE_ENABLE,
                    &[0],
                );
            }
        }
        Ok(())
    }

    fn all_disarmed(&mut self) -> bool {
        let armed = (self.is_fc_armed)();
        self.local.set_fc_armed(armed);
        !armed
    }

    fn set_passthrough_active(&mut self, active: bool) {
        self.local.set_mode_state(active);
        (self.on_active_changed)(active);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use barefoc_master::{
        encode_frame, Frame, OP_ENTER, OP_EXIT, OP_PING, OP_WRITE, PROTOCOL_VERSION, RESP_ENTER,
    };
    use barefoc_passthrough::PassthroughServer;

    struct FakeServoBus {
        regs: [u8; 512],
        node: u8,
    }

    impl PioI3c for FakeServoBus {
        fn transaction(&mut self, address: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), PioError> {
            if address != self.node && address != BROADCAST_ID {
                return Err(PioError::NoAcknowledge);
            }
            if tx.len() < 2 {
                return Err(PioError::Bus);
            }
            let reg = u16::from_be_bytes([tx[0], tx[1]]) as usize;
            if tx.len() > 2 && rx.is_empty() {
                let end = reg + (tx.len() - 2);
                self.regs[reg..end].copy_from_slice(&tx[2..]);
            } else {
                let end = reg + rx.len();
                rx.copy_from_slice(&self.regs[reg..end]);
            }
            Ok(())
        }
    }

    fn req_frame(opcode: u8, bus: u8, node: u8, reg: u16, payload: &[u8], out: &mut [u8]) -> usize {
        let [hi, lo] = reg.to_be_bytes();
        encode_frame(
            &Frame {
                version: PROTOCOL_VERSION,
                opcode,
                bus,
                node,
                hi,
                lo,
                payload,
            },
            out,
        )
        .unwrap()
    }

    #[test]
    fn framer_splits_chunked_frames_and_ignores_noise() {
        let mut raw = [0u8; MAX_FRAME_LEN];
        let n = req_frame(OP_PING, 0, 0x20, 0, &[], &mut raw);
        let mut framer = PassthroughFramer::new();
        let mut count = 0usize;
        framer.push_bytes(&[0x00, 0x55], |_| count += 1);
        assert_eq!(count, 0);
        framer.push_bytes(&raw[..4], |_| count += 1);
        assert_eq!(count, 0);
        framer.push_bytes(&raw[4..n], |frame| {
            assert_eq!(frame, &raw[..n]);
            count += 1;
        });
        assert_eq!(count, 1);
    }

    #[test]
    fn passthrough_server_tunnels_register_write_when_disarmed() {
        let mut bus0 = FakeServoBus {
            regs: [0u8; 512],
            node: 0x20,
        };

        let access = PioPassthroughBus::new(0x0001_0000, [Some(&mut bus0), None], || false, |_| {});
        let mut server = PassthroughServer::new((), (), access);

        let mut req = [0u8; MAX_FRAME_LEN];
        let mut resp = [0u8; MAX_FRAME_LEN];

        let n = req_frame(OP_ENTER, 0xFF, BROADCAST_ID, 0, &[], &mut req);
        let _ = server.handle_frame(&req[..n], 10, &mut resp).unwrap();
        assert_eq!(resp[2], RESP_ENTER);
        assert_eq!(resp[5], StatusCode::Ok as u8);
        assert!(server.is_active());

        let n = req_frame(OP_WRITE, 0x00, 0x20, 0x130, &0.75_f32.to_le_bytes(), &mut req);
        let _ = server.handle_frame(&req[..n], 20, &mut resp).unwrap();
        assert_eq!(resp[5], StatusCode::Ok as u8);

        let n = req_frame(OP_EXIT, 0xFF, BROADCAST_ID, 0, &[], &mut req);
        let _ = server.handle_frame(&req[..n], 30, &mut resp).unwrap();
        assert!(!server.is_active());
        drop(server);
        assert_eq!(
            f32::from_le_bytes(bus0.regs[0x130..0x134].try_into().unwrap()),
            0.75_f32
        );
    }
}
