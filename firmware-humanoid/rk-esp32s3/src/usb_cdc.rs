//! Composite USB-OTG Full-Speed (DWC2) CDC-ACM transport for ESP32-S3 (`--features usb-cdc`).
//!
//! Mirrors `rk-rp2350/src/usb_cdc.rs`:
//! - **Interface 0+1 (`CdcAcmClass` #0):** RockyControl `postcard` COBS telemetry/command link.
//! - **Interface 2+3 (`CdcAcmClass` #1, `--features passthrough`):** BareFOC v1.1 bus passthrough
//!   for `bareConfig` without interrupting `ControlTask`.
//!
//! # Hands-Free Flashing (1200-baud touch)
//! Opening either CDC-ACM interface at `1200` baud sets `RTC_CNTL_OPTION1.force_download_boot`
//! and performs a software reset. The ESP32-S3 ROM bootloader re-enumerates `GPIO19`/`GPIO20` as
//! **USB-Serial-JTAG (`303a:1001`)** in download mode — no `BOOT` or `RESET` button press needed.
//!
//! # DWC2 Endpoint Budget (5 active IN endpoints max, including EP0 IN)
//! - `EP0 IN`: control
//! - `CDC-ACM #0` (RockyControl): `1 Interrupt IN + 1 Bulk IN + 1 Bulk OUT`
//! - `CDC-ACM #1` (passthrough): `1 Interrupt IN + 1 Bulk IN + 1 Bulk OUT`
//! - Total = **`5 IN endpoints`** (exact hardware ceiling). Do not stack a 3rd CDC-ACM or
//!   `CDC-NCM` simultaneously with dual CDC-ACM on ESP32-S3.

#![cfg(feature = "usb-cdc")]

use embassy_executor::Spawner;
use embassy_time::{Duration, Ticker, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State};
use embassy_usb::{Builder, Config, UsbDevice};
use esp_hal::usb::otg::embassy_usb_device::Driver as EspUsbDriver;
use rk_fw_core::config::{
    CONTROL_PERIOD_MS, USB_MANUFACTURER, USB_PID_CDC, USB_PRODUCT_CDC, USB_SERIAL_ESP32S3, USB_VID,
};
use rk_fw_core::transport::{CobsStreamFramer, HOST_LINK_MAILBOX, encode_telemetry_frame};
use rk_proto::MAX_COBS_FRAME_BYTES;
use static_cell::StaticCell;

/// Full-Speed USB-OTG bulk max packet size on ESP32-S3 (`USB_FS`).
pub const USB_MAX_PACKET_SIZE: usize = 64;

/// Reboots the ESP32-S3 directly into ROM USB download mode (`303a:0009`)
/// without requiring any physical button press.
#[inline]
pub async fn enter_download_mode() -> ! {
    // Give the host USB stack a brief moment to finish ACKing SET_LINE_CODING.
    Timer::after(Duration::from_millis(20)).await;
    // NOTE: Do NOT clear `LPWR.usb_conf.{sw_hw_usb_phy_sel, sw_usb_phy_sel}` while
    // `USB_FS` is active — verified on hardware that clearing them hangs the ROM
    // without dropping D+. Keeping them set produces a clean disconnect into
    // ROM USB-OTG CDC-ACM download mode (`303a:0009`).
    esp_hal::peripherals::LPWR::regs()
        .option1()
        .modify(|_, w| w.force_download_boot().set_bit());
    esp_hal::system::software_reset();
}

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
pub fn next_tx_frame<'a>(wire_buf: &'a mut [u8; MAX_COBS_FRAME_BYTES]) -> Option<&'a [u8]> {
    let telem = HOST_LINK_MAILBOX.take_tx_telem()?;
    encode_telemetry_frame(&telem, wire_buf).ok()
}

#[embassy_executor::task]
async fn usb_device_task(mut usb: UsbDevice<'static, EspUsbDriver<'static>>) -> ! {
    usb.run().await
}

/// Async RX pump for RockyControl CDC-ACM #0.
#[embassy_executor::task]
async fn usb_cdc_rx_task(mut rx: Receiver<'static, EspUsbDriver<'static>>) -> ! {
    use embassy_futures::select::{Either, select};

    let mut chunk = [0u8; USB_MAX_PACKET_SIZE];
    let mut framer = CobsStreamFramer::new();
    let mut baud_ticker = Ticker::every(Duration::from_millis(50));

    loop {
        match select(rx.wait_connection(), baud_ticker.next()).await {
            Either::First(()) => {}
            Either::Second(()) => {
                if rx.line_coding().data_rate() == 1200 {
                    enter_download_mode().await;
                }
                continue;
            }
        }
        if rx.line_coding().data_rate() == 1200 {
            enter_download_mode().await;
        }

        loop {
            if rx.line_coding().data_rate() == 1200 {
                enter_download_mode().await;
            }
            match select(rx.read_packet(&mut chunk), baud_ticker.next()).await {
                Either::First(Ok(n)) if n > 0 => ingest_rx_bytes(&mut framer, &chunk[..n]),
                Either::First(Ok(_)) => {}
                Either::First(Err(_)) => break,
                Either::Second(()) => {}
            }
        }
    }
}

/// Async TX pump draining [`HOST_LINK_MAILBOX`] telemetry at 200 Hz over CDC-ACM #0.
#[embassy_executor::task]
async fn usb_cdc_tx_task(mut tx: Sender<'static, EspUsbDriver<'static>>) -> ! {
    let mut wire_buf = [0u8; MAX_COBS_FRAME_BYTES];
    let mut ticker = Ticker::every(Duration::from_millis(CONTROL_PERIOD_MS));

    loop {
        tx.wait_connection().await;

        'connected: loop {
            ticker.next().await;
            let Some(encoded) = next_tx_frame(&mut wire_buf) else {
                continue;
            };

            for chunk in encoded.chunks(USB_MAX_PACKET_SIZE) {
                if tx.write_packet(chunk).await.is_err() {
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
async fn write_cdc_frame(
    tx: &mut Sender<'static, EspUsbDriver<'static>>,
    bytes: &[u8],
) -> bool {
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
#[embassy_executor::task]
async fn usb_passthrough_task(
    mut tx: Sender<'static, EspUsbDriver<'static>>,
    mut rx: Receiver<'static, EspUsbDriver<'static>>,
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
        match select(rx.wait_connection(), ticker.next()).await {
            Either::First(()) => {}
            Either::Second(()) => {
                if rx.line_coding().data_rate() == 1200 {
                    enter_download_mode().await;
                }
                continue;
            }
        }
        tx.wait_connection().await;
        if rx.line_coding().data_rate() == 1200 {
            enter_download_mode().await;
        }
        framer.reset();

        'connected: loop {
            if rx.line_coding().data_rate() == 1200 {
                enter_download_mode().await;
            }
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

/// Initializes ESP32-S3 composite USB-OTG FS CDC-ACM device and spawns async Embassy tasks.
pub fn spawn_usb_cdc(spawner: &Spawner, driver: EspUsbDriver<'static>) {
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

    spawner.spawn(usb_device_task(usb).expect("spawn usb_device_task"));
    spawner.spawn(usb_cdc_rx_task(rx).expect("spawn usb_cdc_rx_task"));
    spawner.spawn(usb_cdc_tx_task(tx).expect("spawn usb_cdc_tx_task"));
    #[cfg(feature = "passthrough")]
    spawner.spawn(usb_passthrough_task(pt_tx, pt_rx).expect("spawn usb_passthrough_task"));
}
