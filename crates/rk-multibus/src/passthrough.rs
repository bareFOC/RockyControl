//! Shared bus-passthrough adapter (`--features passthrough`).
//!
//! Bridges `bareboot-passthrough`'s v1.1 [`PassthroughServer`] to Rocky's
//! [`PioI3c`] bus boundary so both RP2350 and ESP32-P4 expose the exact same
//! safety-gated protocol (`OP_ENTER` requires `all_disarmed()`, watchdog/exit
//! broadcasts `REG_TORQUE_ENABLE = 0` and restores normal 200 Hz control).
//!
//! Register transfers keep the two-byte big-endian pointer framing of
//! [`I2cTransport`]. Raw transfers ([`OP_RAW_WRITE`] / [`OP_RAW_READ`]) carry
//! the caller's bytes verbatim: no register prefix, no `0xFFFF` sentinel and
//! no zero-filled read padding.

use barefoc_master::{
    I2cTransport, Transport, TransportError, BROADCAST_ID, REG_TORQUE_ENABLE,
};

// The codec, safety FSM and wire framing have a single source of truth in
// `bareboot-passthrough`; re-export the pieces used by firmware and tests.
pub use bareboot_passthrough::{
    bus_kind, encode_frame, BusAccess, BusKind, Frame, LocalControlTable, Mode,
    PassthroughFramer, PassthroughServer, ServerError, StatusCode, BUS_CAP_I2C, BUS_CAP_LOCAL,
    BUS_I2C_BASE, BUS_LOCAL, DEFAULT_WATCHDOG_MS, MAX_FRAME_LEN, OP_ENTER, OP_EXIT, OP_PING,
    OP_RAW_READ, OP_RAW_WRITE, OP_WRITE, PROTOCOL_VERSION, PT_MAX_PAYLOAD, RESP_ENTER,
    RESP_RAW_READ, RESP_RAW_WRITE,
};

use crate::transport::{PioError, PioI3c, PioI3cBus};

const PT_I2C_FRAME_CAP: usize = 2 + PT_MAX_PAYLOAD;
const I2C_SCAN_START: u8 = 0x08;
const I2C_SCAN_END: u8 = 0x77;

/// Per-transaction deadline (ms) applied to every passthrough bus access.
///
/// 100 ms stays well below the 250 ms hardware watchdog (executor
/// starvation is bounded to 100 ms per transaction, control path keeps
/// its own 8 ms driver default) while exceeding legitimate slave-stretch
/// windows — notably STM32H5 sector erase (~tens of ms) during Katapult
/// flashes, which a 20 ms deadline aborts mid-frame (bench-verified
/// 2026-12-08: deterministic desync at sector boundaries).
pub const PASSTHROUGH_TRANSACTION_DEADLINE_MS: u32 = 100;

/// Wrapper allowing `&mut dyn PioI3c` to be passed to [`PioI3cBus`].
struct DynPioRef<'a>(&'a mut dyn PioI3c);

impl PioI3c for DynPioRef<'_> {
    fn transaction(&mut self, address: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), PioError> {
        self.0.transaction(address, tx, rx)
    }

    fn probe(&mut self, address: u8) -> Result<(), PioError> {
        self.0.probe(address)
    }

    fn set_transaction_deadline_ms(&mut self, deadline_ms: Option<u32>) {
        self.0.set_transaction_deadline_ms(deadline_ms);
    }

    fn transaction_deadline_ms(&self) -> Option<u32> {
        self.0.transaction_deadline_ms()
    }
}

/// Map a register-path transport error to a wire status. The concrete bus
/// error is `PioError`, so a driver deadline expiry (`PioError::Timeout`)
/// maps to `BusTimeout` here just as it does on the raw path.
fn map_transport_err(err: TransportError<PioError>) -> StatusCode {
    match err {
        TransportError::Timeout => StatusCode::BusTimeout,
        TransportError::Bus(PioError::Timeout) => StatusCode::BusTimeout,
        TransportError::NoAcknowledge => StatusCode::BusNak,
        TransportError::BufferTooSmall | TransportError::InvalidAddress(_) => {
            StatusCode::InvalidLength
        }
        TransportError::Bus(_) => StatusCode::BusNak,
        TransportError::Protocol(_) => StatusCode::ExecutionFault,
    }
}

fn map_pio_err(err: PioError) -> StatusCode {
    match err {
        PioError::Timeout => StatusCode::BusTimeout,
        PioError::NoAcknowledge => StatusCode::BusNak,
        // Every other driver fault is a bus-level failure, aligned with the
        // register path (`TransportError::Bus(_) => BusNak`).
        PioError::Bus | PioError::ArbitrationLoss | PioError::Other => StatusCode::BusNak,
    }
}

/// [`BusAccess`] implementation bridging `bareboot-passthrough` to `N` [`PioI3c`]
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
        pio.set_transaction_deadline_ms(Some(PASSTHROUGH_TRANSACTION_DEADLINE_MS));
        let mut i2c = PioI3cBus::new(DynPioRef(pio));
        let result = I2cTransport::<_, PT_I2C_FRAME_CAP>::new(&mut i2c).write(node, reg, bytes);
        i2c.bus_mut().set_transaction_deadline_ms(None);
        result.map_err(map_transport_err)
    }

    fn read(&mut self, bus: u8, node: u8, reg: u16, out: &mut [u8]) -> Result<(), StatusCode> {
        if bus_kind(bus) == BusKind::Local {
            return self.local.read(reg, out);
        }
        let pio = self.i2c_bus(bus)?;
        pio.set_transaction_deadline_ms(Some(PASSTHROUGH_TRANSACTION_DEADLINE_MS));
        let mut i2c = PioI3cBus::new(DynPioRef(pio));
        let result = I2cTransport::<_, PT_I2C_FRAME_CAP>::new(&mut i2c).read(node, reg, out);
        i2c.bus_mut().set_transaction_deadline_ms(None);
        result.map_err(map_transport_err)
    }

    fn raw_write(&mut self, bus: u8, node: u8, payload: &[u8]) -> Result<(), StatusCode> {
        if bus_kind(bus) == BusKind::Local {
            return Err(StatusCode::InvalidBus);
        }
        let pio = self.i2c_bus(bus)?;
        pio.set_transaction_deadline_ms(Some(PASSTHROUGH_TRANSACTION_DEADLINE_MS));
        let result = pio.transaction(node, payload, &mut []);
        pio.set_transaction_deadline_ms(None);
        result.map_err(map_pio_err)
    }

    fn raw_read(&mut self, bus: u8, node: u8, out: &mut [u8]) -> Result<usize, StatusCode> {
        if bus_kind(bus) == BusKind::Local {
            return Err(StatusCode::InvalidBus);
        }
        if out.is_empty() {
            return Ok(0);
        }
        let pio = self.i2c_bus(bus)?;
        pio.set_transaction_deadline_ms(Some(PASSTHROUGH_TRANSACTION_DEADLINE_MS));
        let result = pio.transaction(node, &[], out);
        pio.set_transaction_deadline_ms(None);
        result.map_err(map_pio_err)?;
        Ok(out.len())
    }

    fn send_packet(&mut self, _bus: u8, _packet: &[u8]) -> Result<(), StatusCode> {
        Err(StatusCode::InvalidBus)
    }

    fn scan_i2c(&mut self, bus: u8, mask: &mut [u8; 16]) -> Result<(), StatusCode> {
        mask.fill(0);
        let pio = self.i2c_bus(bus)?;
        pio.set_transaction_deadline_ms(Some(PASSTHROUGH_TRANSACTION_DEADLINE_MS));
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
        pio.set_transaction_deadline_ms(None);
        Ok(())
    }

    fn broadcast_disarm(&mut self) -> Result<(), StatusCode> {
        for slot in &mut self.buses {
            if let Some(pio) = slot.as_deref_mut() {
                pio.set_transaction_deadline_ms(Some(PASSTHROUGH_TRANSACTION_DEADLINE_MS));
                let mut i2c = PioI3cBus::new(DynPioRef(pio));
                let _ = I2cTransport::<_, PT_I2C_FRAME_CAP>::new(&mut i2c).write(
                    BROADCAST_ID,
                    REG_TORQUE_ENABLE,
                    &[0],
                );
                i2c.bus_mut().set_transaction_deadline_ms(None);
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
    use std::{vec, vec::Vec};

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

    /// Captures bare transactions so raw paths can be checked for the absence
    /// of a register prefix, sentinel bytes and zero-filled read padding.
    struct RawCaptureBus {
        writes: Vec<(u8, Vec<u8>)>,
        reads: Vec<(u8, usize)>,
    }

    impl RawCaptureBus {
        fn new() -> Self {
            Self {
                writes: Vec::new(),
                reads: Vec::new(),
            }
        }
    }

    impl PioI3c for RawCaptureBus {
        fn transaction(&mut self, address: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), PioError> {
            if !tx.is_empty() {
                self.writes.push((address, tx.to_vec()));
            }
            if !rx.is_empty() {
                self.reads.push((address, rx.len()));
                for (i, byte) in rx.iter_mut().enumerate() {
                    *byte = 0x10 + i as u8;
                }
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
        let mut frame_buf = [0u8; MAX_FRAME_LEN];
        let mut framer = PassthroughFramer::new();
        let mut count = 0usize;
        // Feed across chunk boundaries with one persistent assembly buffer, as
        // the USB CDC and UDP tasks do.
        for &byte in &[0x00, 0x55] {
            assert!(framer.push_byte(byte, &mut frame_buf).is_none());
        }
        for &byte in &raw[..4] {
            assert!(framer.push_byte(byte, &mut frame_buf).is_none());
        }
        for &byte in &raw[4..n] {
            if let Some(len) = framer.push_byte(byte, &mut frame_buf) {
                assert_eq!(&frame_buf[..len], &raw[..n]);
                count += 1;
            }
        }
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

    #[test]
    fn raw_write_sends_single_byte_strobe_without_register_prefix() {
        let mut bus0 = RawCaptureBus::new();
        let access = PioPassthroughBus::new(0x0001_0000, [Some(&mut bus0), None], || false, |_| {});
        let mut server = PassthroughServer::new((), (), access);

        let mut req = [0u8; MAX_FRAME_LEN];
        let mut resp = [0u8; MAX_FRAME_LEN];

        let n = req_frame(OP_ENTER, 0xFF, BROADCAST_ID, 0, &[], &mut req);
        let _ = server.handle_frame(&req[..n], 10, &mut resp).unwrap();
        assert_eq!(resp[5], StatusCode::Ok as u8);

        // I2C_CMD_ENTER_BOOTLOADER is a 1-byte strobe: no 0x0188/0xFFFF prefix.
        let n = encode_frame(&Frame::raw_write(0x00, 0x20, &[0x01]), &mut req).unwrap();
        let _ = server.handle_frame(&req[..n], 20, &mut resp).unwrap();
        assert_eq!(resp[2], RESP_RAW_WRITE);
        assert_eq!(resp[5], StatusCode::Ok as u8);

        drop(server);
        assert_eq!(bus0.writes, vec![(0x20, vec![0x01])]);
        assert!(bus0.reads.is_empty());
    }

    #[test]
    fn raw_read_performs_bare_n_byte_read() {
        let mut bus0 = RawCaptureBus::new();
        let access = PioPassthroughBus::new(0x0001_0000, [Some(&mut bus0), None], || false, |_| {});
        let mut server = PassthroughServer::new((), (), access);

        let mut req = [0u8; MAX_FRAME_LEN];
        let mut resp = [0u8; MAX_FRAME_LEN];

        let n = req_frame(OP_ENTER, 0xFF, BROADCAST_ID, 0, &[], &mut req);
        let _ = server.handle_frame(&req[..n], 10, &mut resp).unwrap();
        assert_eq!(resp[5], StatusCode::Ok as u8);

        // The request carries `read_len` in the header and an empty payload.
        let n = encode_frame(&Frame::raw_read(0x00, 0x20, 5), &mut req).unwrap();
        let _ = server.handle_frame(&req[..n], 20, &mut resp).unwrap();
        assert_eq!(resp[2], RESP_RAW_READ);
        assert_eq!(resp[5], StatusCode::Ok as u8);
        assert_eq!(resp[7], 5);
        assert_eq!(&resp[8..13], &[0x10, 0x11, 0x12, 0x13, 0x14]);

        drop(server);
        assert_eq!(bus0.reads, vec![(0x20, 5)]);
        assert!(bus0.writes.is_empty());
    }

    /// Bus whose every transaction deadline-expires; records the deadline
    /// override in force during each transaction.
    struct TimeoutBus {
        active_deadline: Option<u32>,
        seen_deadlines: Vec<Option<u32>>,
    }

    impl PioI3c for TimeoutBus {
        fn transaction(
            &mut self,
            _address: u8,
            _tx: &[u8],
            _rx: &mut [u8],
        ) -> Result<(), PioError> {
            self.seen_deadlines.push(self.active_deadline);
            Err(PioError::Timeout)
        }

        fn set_transaction_deadline_ms(&mut self, deadline_ms: Option<u32>) {
            self.active_deadline = deadline_ms;
        }

        fn transaction_deadline_ms(&self) -> Option<u32> {
            self.active_deadline
        }
    }

    #[test]
    fn timeout_maps_to_bus_timeout_on_all_paths_and_restores_deadline() {
        let mut bus0 = TimeoutBus {
            active_deadline: None,
            seen_deadlines: Vec::new(),
        };
        let mut access =
            PioPassthroughBus::new(0x0001_0000, [Some(&mut bus0), None], || false, |_| {});

        // Register paths (write + the two transactions of a read) and the
        // raw paths must all surface the driver timeout as `BusTimeout`.
        assert_eq!(
            access.write(0x00, 0x20, 0x130, &[1, 2, 3, 4]),
            Err(StatusCode::BusTimeout)
        );
        let mut out = [0u8; 4];
        assert_eq!(access.read(0x00, 0x20, 0x130, &mut out), Err(StatusCode::BusTimeout));
        assert_eq!(access.raw_write(0x00, 0x20, &[0x01]), Err(StatusCode::BusTimeout));
        assert_eq!(access.raw_read(0x00, 0x20, &mut out), Err(StatusCode::BusTimeout));

        drop(access);
        assert!(
            bus0.seen_deadlines
                .iter()
                .all(|d| *d == Some(PASSTHROUGH_TRANSACTION_DEADLINE_MS)),
            "every transaction ran under the passthrough deadline: {:?}",
            bus0.seen_deadlines
        );
        assert_eq!(bus0.active_deadline, None, "control deadline restored");
    }
}
