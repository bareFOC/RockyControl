//! Wired USB CDC-ACM virtual serial transport for ESP32-P4 (`--features usb-cdc`).
//!
//! Mirrors `firmware-humanoid/rk-rp2350/src/usb_cdc.rs`: streams `postcard`
//! COBS-framed `HostToMcu` / `McuToHost` packets over USB bulk endpoints and
//! exchanges them with the 200 Hz control loop through [`HOST_LINK_MAILBOX`].
//!
//! # Driver Binding Notes (`esp-hal` 1.0.0-rc.0 / 1.x)
//! - For native USB-OTG CDC-ACM (`embassy-usb`), instantiate the board's
//!   `esp_hal::usb::otg::Usb` driver (HS or FS PHY depending on board routing)
//!   and pass it to [`spawn_usb_cdc`].
//! - If bringing up an ESP32-P4 devkit without OTG PHY wired yet, use the
//!   onboard `esp_hal::usb_serial_jtag::UsbSerialJtag` peripheral as a drop-in
//!   byte stream feeding the exact same [`CobsStreamFramer`] and
//!   [`HOST_LINK_MAILBOX`] helpers below.

#![cfg(feature = "usb-cdc")]

use embassy_executor::Spawner;
use embassy_time::{Duration, Ticker};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State};
use embassy_usb::driver::Driver;
use embassy_usb::{Builder, Config, UsbDevice};
use esp_println::println;
use rk_fw_core::config::{
    CONTROL_PERIOD_MS, USB_MANUFACTURER, USB_PID_CDC, USB_PRODUCT_CDC, USB_SERIAL_ESP32P4, USB_VID,
};
use rk_fw_core::transport::{CobsStreamFramer, HOST_LINK_MAILBOX, encode_telemetry_frame};
use rk_proto::MAX_COBS_FRAME_BYTES;
use static_cell::StaticCell;

/// Maximum packet size per USB bulk transfer.
///
/// Use `64` for Full-Speed USB-OTG CDC-ACM (default, universally compatible).
/// May be raised to `512` once ESP32-P4 High-Speed OTG PHY is enabled.
pub const USB_MAX_PACKET_SIZE: usize = 64;

/// Feeds a raw byte slice received from any byte-stream transport (USB CDC-ACM
/// or `usb-serial-jtag` fallback) into `framer`, forwarding decoded `HostToMcu`
/// commands and typed wire errors into [`HOST_LINK_MAILBOX`].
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

/// Async RX pump reading USB bulk packets and pushing decoded `HostToMcu` frames
/// into [`HOST_LINK_MAILBOX`].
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

/// Async TX pump draining [`HOST_LINK_MAILBOX`] telemetry at 200 Hz and writing
/// COBS-framed packets over USB CDC-ACM bulk endpoints.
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
            // Send Zero-Length Packet (ZLP) when frame length is an exact multiple of max packet size.
            if encoded.len() % USB_MAX_PACKET_SIZE == 0 && tx.write_packet(&[]).await.is_err() {
                break 'connected;
            }
        }
    }
}

/// Builds the `embassy-usb` CDC-ACM device descriptor/class and returns
/// `(usb_device, tx, rx)` ready to be spawned as Embassy tasks by the board
/// crate once its concrete `esp_hal::usb::otg` driver type is instantiated.
pub fn build_usb_cdc<D: Driver<'static>>(
    driver: D,
) -> (
    UsbDevice<'static, D>,
    Sender<'static, D>,
    Receiver<'static, D>,
) {
    let mut usb_cfg = Config::new(USB_VID, USB_PID_CDC);
    usb_cfg.manufacturer = Some(USB_MANUFACTURER);
    usb_cfg.product = Some(USB_PRODUCT_CDC);
    usb_cfg.serial_number = Some(USB_SERIAL_ESP32P4);
    usb_cfg.max_power = 250;
    usb_cfg.max_packet_size_0 = USB_MAX_PACKET_SIZE as u8;

    static CONFIG_DESC: StaticCell<[u8; 512]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static CDC_STATE: StaticCell<State> = StaticCell::new();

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
    let usb = builder.build();
    (usb, tx, rx)
}

/// Helper signature mirroring `rk-rp2350::usb_cdc::spawn_usb_cdc`.
///
/// Once the board's concrete `esp_hal` USB-OTG driver type (`EspUsbDriver`) is
/// bound in `main.rs`, add concrete `#[embassy_executor::task]` wrappers calling
/// [`run_usb_device`], [`run_usb_cdc_rx`], and [`run_usb_cdc_tx`].
#[allow(dead_code)]
pub fn spawn_note(_spawner: &Spawner) {
    println!(
        "USB CDC-ACM transport ready (VID=0x{:04X} PID=0x{:04X} serial={})",
        USB_VID, USB_PID_CDC, USB_SERIAL_ESP32P4
    );
}
