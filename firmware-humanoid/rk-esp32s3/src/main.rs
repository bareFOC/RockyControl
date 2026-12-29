//! Rocky Humanoid ESP32-S3 Board-Support Adapter (`esp-hal` 1.2 + `esp-rtos` + `embassy-rs`).
//!
//! Targets single-USB-port Waveshare ESP32-S3 boards where `GPIO19` (D-) and
//! `GPIO20` (D+) carry both ROM USB-Serial-JTAG flashing and runtime USB-OTG FS
//! (`USB_FS` / DWC2) composite CDC-ACM (RockyControl + optional BareFOC passthrough).
//!
//! On boot, a brief banner is printed via USB-Serial-JTAG before switching the
//! internal PHY on `GPIO19`/`GPIO20` over to USB-OTG FS. A `1200`-baud touch on
//! either composite CDC-ACM port sets `force_download_boot` and reboots straight
//! back into ROM USB-Serial-JTAG download mode (`303a:1001`) hands-free.

#![no_std]
#![no_main]
#![cfg_attr(feature = "bench-sim", feature(asm_experimental_arch))]

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker, Timer};
use esp_hal::clock::CpuClock;
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::time::Duration as HalDuration;
use esp_hal::timer::timg::{MwdtStage, MwdtStageAction, TimerGroup};
use esp_println::println;
use rk_control::JointCalibration;
use rk_fw_core::config::{
    CONTROL_DT_SEC, CONTROL_PERIOD_MS, DEFAULT_JOINT_COUNT, HW_WATCHDOG_TIMEOUT_MS,
    USB_SERIAL_ESP32S3,
};
use rk_fw_core::copper::{ControlTask, current_led_mode};
use rk_fw_core::servo_bus::SERVO_BUS_SLOT;
use rk_fw_core::transport::HOST_LINK_MAILBOX;
use rk_proto::MAX_JOINTS;

esp_bootloader_esp_idf::esp_app_desc!();

/// Board-configurable status LED pin (reflects `Teach` 1 Hz blink, `Drive` solid, `EStop` 8 Hz strobe).
///
/// Adjust for your Waveshare ESP32-S3 variant (commonly `GPIO2`, `GPIO21`, or `GPIO48`).
macro_rules! status_led_pin {
    ($peripherals:expr) => {
        $peripherals.GPIO2
    };
}

/// Reserved 2 MiB QSPI flash region (4 × 512 KiB slots) for `.rkskill` blobs (~270 KiB each).
pub mod skill_partition;
/// Hands-free panic handler, RTC crash-loop guard, and post-mortem diagnostics.
pub mod recovery;
#[cfg(feature = "bench-sim")]
pub mod skill_q8;
#[cfg(feature = "bench-sim")]
pub mod bench_sim;
#[cfg(feature = "usb-cdc")]
pub mod usb_cdc;
#[cfg(feature = "wireless")]
pub mod wifi_net;
#[cfg(feature = "wireless")]
pub mod ble_prov;
#[cfg(feature = "i2c-servo-bus")]
pub mod i3c_servo;
#[cfg(feature = "i2c-servo-bus")]
pub mod hardware_i2c;
#[cfg(feature = "passthrough")]
pub mod passthrough;

#[cfg(all(feature = "passthrough", not(feature = "i2c-servo-bus")))]
compile_error!("`passthrough` requires `i2c-servo-bus` on ESP32-S3.");

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    // Check RTC crash-loop guard before touching I2C or USB-OTG.
    let (reset_reason, boot_failures) = recovery::on_boot();
    #[cfg(feature = "wireless")]
    esp_alloc::heap_allocator!(size: 160 * 1024);
    #[cfg(not(feature = "wireless"))]
    esp_alloc::heap_allocator!(size: 96 * 1024);
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    let mut status_led = Output::new(
        status_led_pin!(peripherals),
        Level::Low,
        OutputConfig::default(),
    );

    println!(
        "rk-esp32s3 ({}) rst=0x{:02x} fails={} -> USB-OTG",
        USB_SERIAL_ESP32S3, reset_reason, boot_failures
    );
    #[cfg(feature = "bench-sim")]
    bench_sim::run_all();
    Timer::after(Duration::from_millis(250)).await;

    // Two native hardware I2C buses avoiding USB pins (GPIO19/20) and UART0 (GPIO43/44):
    //   Bus 0 = Lower Body (`I2C0`: GPIO8 SCL / GPIO9 SDA)
    //   Bus 1 = Upper Body (`I2C1`: GPIO10 SCL / GPIO11 SDA)
    #[cfg(feature = "i2c-servo-bus")]
    {
        use esp_hal::i2c::master::{BusTimeout, Config, I2c};
        use esp_hal::time::Rate;
        use static_cell::StaticCell;

        let config = Config::default()
            .with_frequency(Rate::from_khz(1_000))
            .with_timeout(BusTimeout::BusCycles(20));

        static BUS0: StaticCell<hardware_i2c::Esp32I2cMaster> = StaticCell::new();
        static BUS1: StaticCell<hardware_i2c::Esp32I2cMaster> = StaticCell::new();

        let i2c0 = I2c::new(peripherals.I2C0, config)
            .expect("configure I2C0 servo bus")
            .with_scl(peripherals.GPIO8)
            .with_sda(peripherals.GPIO9);
        let i2c1 = I2c::new(peripherals.I2C1, config)
            .expect("configure I2C1 servo bus")
            .with_scl(peripherals.GPIO10)
            .with_sda(peripherals.GPIO11);

        i3c_servo::set_i3c_bus_transport(0, BUS0.init(hardware_i2c::Esp32I2cMaster::new(i2c0)));
        i3c_servo::set_i3c_bus_transport(1, BUS1.init(hardware_i2c::Esp32I2cMaster::new(i2c1)));
        i3c_servo::init_i3c_servo_bus();
    }

    // Switch internal PHY (GPIO19=D-, GPIO20=D+) to USB-OTG FS composite CDC-ACM.
    #[cfg(feature = "usb-cdc")]
    {
        use esp_hal::usb::otg::{Usb, embassy_usb_device};
        use static_cell::StaticCell;

        static EP_OUT_BUF: StaticCell<[u8; 1024]> = StaticCell::new();

        let usb = Usb::new_fs(peripherals.USB_FS, peripherals.GPIO20, peripherals.GPIO19);
        let driver = embassy_usb_device::Driver::new(
            usb,
            EP_OUT_BUF.init([0u8; 1024]),
            embassy_usb_device::Config::default(),
        );
        usb_cdc::spawn_usb_cdc(&spawner, driver);
    }

    // Optional BLE provisioning -> Wi-Fi AP/STA (UDP :7777 control, :7779 passthrough).
    #[cfg(feature = "wireless")]
    {
        wifi_net::spawn_wifi(&spawner, peripherals.WIFI);
        ble_prov::spawn_ble_prov(&spawner, peripherals.BT);
    }

    // Arm hardware watchdog (TIMG0 MWDT Stage0 -> ResetSystem).
    // Allow 2 s when `wireless` is enabled so Wi-Fi AP/STA RF calibration never trips MWDT.
    #[cfg(feature = "wireless")]
    let wdt_timeout_ms = 2_000;
    #[cfg(not(feature = "wireless"))]
    let wdt_timeout_ms = HW_WATCHDOG_TIMEOUT_MS;
    let mut wdt = timg0.wdt;
    wdt.set_timeout(
        MwdtStage::Stage0,
        HalDuration::from_millis(wdt_timeout_ms),
    );
    wdt.set_stage_action(MwdtStage::Stage0, MwdtStageAction::ResetSystem);
    wdt.enable();

    let cal = [JointCalibration::default(); MAX_JOINTS];
    let mut control = ControlTask::new(DEFAULT_JOINT_COUNT, &cal);
    let mut ticker = Ticker::every(Duration::from_millis(CONTROL_PERIOD_MS));
    #[cfg(feature = "bench-skill")]
    let mut bench_tick: u32 = 0;

    loop {
        ticker.next().await;
        let now_ms = Instant::now().as_millis() as u32;

        let cmd = HOST_LINK_MAILBOX.take_rx_cmd();
        let wire_errors = HOST_LINK_MAILBOX.wire_error_counts();
        let fb = SERVO_BUS_SLOT.read_feedback(CONTROL_DT_SEC);

        let step_start = Instant::now();
        let out = control.step(now_ms, CONTROL_DT_SEC, cmd.as_ref(), &fb, wire_errors);
        let step_us = step_start.elapsed().as_micros() as u32;
        recovery::record_control_tick(step_us);
        #[cfg(feature = "bench-skill")]
        {
            bench_tick = bench_tick.wrapping_add(1);
            println!("bench-skill: tick={} step_us={}", bench_tick, step_us);
        }

        SERVO_BUS_SLOT.write_command(&out.servo_cmd);
        HOST_LINK_MAILBOX.publish_tx_telem(out.telemetry);

        if current_led_mode().is_lit(now_ms) {
            status_led.set_high();
        } else {
            status_led.set_low();
        }

        wdt.feed();
    }
}
