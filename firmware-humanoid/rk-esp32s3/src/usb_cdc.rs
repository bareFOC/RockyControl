//! Composite USB-OTG Full-Speed (DWC2) CDC-ACM transport for ESP32-S3 (`--features usb-cdc`).
//!
//! Mirrors `rk-rp2350/src/usb_cdc.rs` and `rk-esp32p4/src/usb_cdc.rs`:
//! - **Interface 0+1 (`CdcAcmClass` #0):** RockyControl `postcard` COBS telemetry/command link.
//! - **Interface 2+3 (`CdcAcmClass` #1, `--features passthrough`):** BareFOC v1.1 bus passthrough
//!   for `bareConfig` without interrupting `ControlTask`.
//!
//! # ESP32-S3 Hardware Notes (Single-USB Waveshare Board)
//! - **Pins:** Internal Full-Speed PHY is fixed on **`GPIO19` (D−)** and **`GPIO20` (D+)**.
//! - **Dual-use single port:** On a single-USB-port Waveshare ESP32-S3 board, `GPIO19`/`GPIO20`
//!   are shared between **USB-Serial-JTAG** (used by ROM bootloader / `espflash`) and **USB-OTG
//!   FS (`otg_fs` / DWC2)**. Once firmware initializes `otg_fs`, USB-Serial-JTAG disconnects on
//!   that port. Hold `BOOT` + tap `RESET` (or wire a 1200-baud download-mode reboot hook) to
//!   re-enter ROM flashing mode, and route debug logs to `UART0` (`GPIO43` TX / `GPIO44` RX) if
//!   needed while OTG is active.
//! - **DWC2 Endpoint Budget (5 active IN endpoints max, including EP0 IN):**
//!   - `EP0 IN`: control
//!   - `CDC-ACM #0` (RockyControl): `1 Interrupt IN + 1 Bulk IN + 1 Bulk OUT`
//!   - `CDC-ACM #1` (passthrough): `1 Interrupt IN + 1 Bulk IN + 1 Bulk OUT`
//!   - Total = **`5 IN endpoints`** (exact hardware ceiling). Do not stack a 3rd CDC-ACM or
//!     `CDC-NCM` simultaneously with dual CDC-ACM on ESP32-S3.

#![cfg(feature = "usb-cdc")]

use embassy_executor::Spawner;
use embassy_time::{Duration, Ticker};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State};
use embassy_usb::driver::Driver;
use embassy_usb::{Builder, Config, UsbDevice};
use esp_println::println;
use rk_fw_core::config::{
    CONTROL_PERIOD_MS, USB_MANUFACTURER, USB_PID_CDC, USB_PRODUCT_CDC, USB_SERIAL_ESP32S3, USB_VID,
};
use rk_fw_core::transport::{CobsStreamFramer, HOST_LINK_MAILBOX, encode_telemetry_frame};
use rk_proto::MAX_COBS_FRAME_BYTES;
use static_cell::StaticCell;

/// Full-Speed USB-OTG bulk max packet size on ESP32-S3 (`otg_fs`).
pub const USB_MAX_PACKET_SIZE: usize = 64;

/// Feeds a raw byte slice received from USB CDC-ACM #0 into `framer`, forwarding
/// decoded `HostToMcu` commands and typed wire errors into [`HOST_LINK_MAILBOX`].
#[inline]
pub fn ingest_rx_bytes(framer: &mut CobsStreamFramer, chunk: &[u8]) {
    framer.push_bytes_with_error(
        chunk,
        |pkt| HOST_LINK_MAILBOX.push_rx_cmd(pkt),
        |err| HOST_LINK_MAILBOX.record_rx_codec_error(err),
    );
}

/// Pops the latest pending `McuToHost` telemetry frame from [`HOST_LINK_MAILBOX`]
/// and encodes it into `wire_buf` as a COBS-delimited frame.
#[inline]
pub fn next_tx_frame<'a>(
    wire_buf: &'a mut [u8; MAX_COBS_FRAME_BYTES],
) -> Option<&'a [u8]> {
    let telem = HOST_LINK_MAILBOX.take_tx_telem()?;
    encode_telemetry_frame(&telem, wire_buf).ok()
}

/// Runs the `embassy-usb` device state machine for the lifetime of the MCU.
pub async fn run_usb_device<D: Driver<'static>>(mut usb: UsbDevice<'static, D>) -> ! {
    usb.run().await
}

/// Async RX pump for RockyControl CDC-ACM #0.
pub async fn run_usb_cdc_rx<D: Driver<'static>>(mut rx: Receiver<'static, D>) -> ! {
    let mut chunk = [0u8; USB_MAX_PACKET_SIZE];
    let mut framer = CobsStreamFramer::new();

    loop {
        rx.wait_connection().await;
        println!("USB CDC-ACM host connected (RX)");

        loop {
            match rx.read_packet(&mut chunk).await {
                Ok(n) if n > 0 => ingest_rx_bytes(&mut framer, &chunk[..n]),
                Ok(_) => {}
                Err(_) => {
                    println!("USB CDC-ACM RX disconnected");
                    break;
                }
            }
        }
    }
}

/// Async TX pump draining [`HOST_LINK_MAILBOX`] telemetry at 200 Hz over CDC-ACM #0.
pub async fn run_usb_cdc_tx<D: Driver<'static>>(mut tx: Sender<'static, D>) -> ! {
    let mut wire_buf = [0u8; MAX_COBS_FRAME_BYTES];
    let mut ticker = Ticker::every(Duration::from_millis(CONTROL_PERIOD_MS));

    loop {
        tx.wait_connection().await;
        println!("USB CDC-ACM host connected (TX)");

        'connected: loop {
            ticker.next().await;
            let Some(encoded) = next_tx_frame(&mut wire_buf) else {
                continue;
            };

            for chunk in encoded.chunks(USB_MAX_PACKET_SIZE) {
                if tx.write_packet(chunk).await.is_err() {
                    println!("USB CDC-ACM TX disconnected");
                    break 'connected;
                }
            }
            if encoded.len() % USB_MAX_PACKET_SIZE == 0 && tx.write_packet(&[]).await.is_err() {
                break 'connected;
            }
        }
    }
}

#[cfg(feature = "passthrough")]
async fn write_cdc_frame<D: Driver<'static>>(tx: &mut Sender<'static, D>, bytes: &[u8]) -> bool {
    for chunk in bytes.chunks(USB_MAX_PACKET_SIZE) {
        if tx.write_packet(chunk).await.is_err() {
            return false;
        }
    }
    if bytes.len() % USB_MAX_PACKET_SIZE == 0 && tx.write_packet(&[]).await.is_err() {
        return false;
    }
    true
}

/// Async BareFOC passthrough pump for CDC-ACM #1 (`--features passthrough`).
#[cfg(feature = "passthrough")]
pub async fn run_usb_passthrough<D: Driver<'static>>(
    mut tx: Sender<'static, D>,
    mut rx: Receiver<'static, D>,
) -> ! {
    use embassy_futures::select::{Either, select};
    use embassy_time::Instant;
    use rk_multibus::passthrough::{MAX_FRAME_LEN, PassthroughFramer};

    let mut chunk = [0u8; USB_MAX_PACKET_SIZE];
    let mut framer = PassthroughFramer::new();
    let mut frame_buf = [0u8; MAX_FRAME_LEN];
    let mut resp = [0u8; MAX_FRAME_LEN];
    let mut ticker = Ticker::every(Duration::from_millis(50));

    loop {
        rx.wait_connection().await;
        tx.wait_connection().await;
        println!("USB CDC-ACM passthrough connected");
        framer.reset();

        'connected: loop {
            match select(rx.read_packet(&mut chunk), ticker.next()).await {
                Either::First(Ok(n)) if n > 0 => {
                    let now_ms = Instant::now().as_millis() as u32;
                    for &b in &chunk[..n] {
                        if let Some(flen) = framer.push_byte(b, &mut frame_buf) {
                            let rlen = crate::passthrough::handle_frame(
                                &frame_buf[..flen],
                                now_ms,
                                &mut resp,
                            );
                            if rlen > 0 && !write_cdc_frame(&mut tx, &resp[..rlen]).await {
                                crate::passthrough::force_exit();
                                break 'connected;
                            }
                        }
                    }
                }
                Either::First(Ok(_)) => {}
                Either::First(Err(_)) => {
                    println!("USB CDC-ACM passthrough disconnected");
                    crate::passthrough::force_exit();
                    break 'connected;
                }
                Either::Second(()) => {
                    let now_ms = Instant::now().as_millis() as u32;
                    if let Some(rlen) = crate::passthrough::poll_watchdog(now_ms, &mut resp) {
                        if rlen > 0 && !write_cdc_frame(&mut tx, &resp[..rlen]).await {
                            crate::passthrough::force_exit();
                            break 'connected;
                        }
                    }
                }
            }
        }
    }
}

/// Builds the `embassy-usb` composite CDC-ACM device (control + optional passthrough).
///
/// Bind the concrete `esp_hal::otg_fs::embassy_usb_device::Driver` (GPIO19=D-, GPIO20=D+)
/// in `main.rs` and pass it here.
pub fn build_usb_cdc<D: Driver<'static>>(
    driver: D,
) -> (
    UsbDevice<'static, D>,
    Sender<'static, D>,
    Receiver<'static, D>,
    #[cfg(feature = "passthrough")] Sender<'static, D>,
    #[cfg(feature = "passthrough")] Receiver<'static, D>,
) {
    let mut usb_cfg = Config::new(USB_VID, USB_PID_CDC);
    usb_cfg.manufacturer = Some(USB_MANUFACTURER);
    usb_cfg.product = Some(USB_PRODUCT_CDC);
    usb_cfg.serial_number = Some(USB_SERIAL_ESP32S3);
    usb_cfg.max_power = 250;
    usb_cfg.max_packet_size_0 = USB_MAX_PACKET_SIZE as u8;

    static CONFIG_DESC: StaticCell<[u8; 512]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static CDC_STATE: StaticCell<State> = StaticCell::new();
    #[cfg(feature = "passthrough")]
    static PT_CDC_STATE: StaticCell<State> = StaticCell::new();

    let mut builder = Builder::new(
        driver,
        usb_cfg,
        CONFIG_DESC.init([0u8; 512]),
        BOS_DESC.init([0u8; 256]),
        &mut [],
        CONTROL_BUF.init([0u8; 64]),
    );

    let class = CdcAcmClass::new(
        &mut builder,
        CDC_STATE.init(State::new()),
        USB_MAX_PACKET_SIZE as u16,
    );
    let (tx, rx) = class.split();

    #[cfg(feature = "passthrough")]
    let (pt_tx, pt_rx) = {
        let pt_class = CdcAcmClass::new(
            &mut builder,
            PT_CDC_STATE.init(State::new()),
            USB_MAX_PACKET_SIZE as u16,
        );
        pt_class.split()
    };

    let usb = builder.build();
    #[cfg(feature = "passthrough")]
    return (usb, tx, rx, pt_tx, pt_rx);
    #[cfg(not(feature = "passthrough"))]
    return (usb, tx, rx);
}

#[allow(dead_code)]
pub fn spawn_note(_spawner: &Spawner) {
    println!(
        "USB-OTG FS composite CDC-ACM ready (VID=0x{:04X} PID=0x{:04X} serial={})",
        USB_VID, USB_PID_CDC, USB_SERIAL_ESP32S3
    );
}
