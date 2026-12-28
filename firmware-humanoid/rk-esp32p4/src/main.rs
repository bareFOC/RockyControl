//! Rocky Humanoid ESP32-P4 Board-Support Adapter (`esp-hal` + `embassy-rs`).
//!
//! Scheduling is handled entirely by Embassy (single scheduler): a 200 Hz `Ticker`
//! drives [`ControlTask`] from `rk-fw-core`, which calls `DirectServoKernel::step()`
//! directly. There is no copper-rs (`cu29`) runtime on the MCU.
//!
//! Shares 100% of:
//! - `crates/rk-proto` (`postcard` COBS wire protocol, `f32`)
//! - `crates/rk-control` (`DirectServoKernel`: 100 ms watchdog, soft limits, slew clamp)
//! - `firmware-humanoid/rk-fw-core` (`ControlTask`, `CobsStreamFramer`, `decode_udp_host_frame`,
//!   `BenchLoopbackBus`, `StatusLedMode`)
//!
//! Hardware Bring-Up Checklist for ESP32-P4 (RV32IMAFC 400 MHz + USB-OTG High-Speed 480 Mbps):
//! 1. Install target: `rustup target add riscv32imafc-unknown-none-elf`
//! 2. Install flasher: `cargo install espflash`
//! 3. Bind `esp_hal::otg_fs::Usb` / `esp_hal::usb_serial_jtag` (or High-Speed OTG PHY)
//!    into `embassy-usb` `CdcAcmClass` or `CdcNcmClass` feeding `HOST_LINK_MAILBOX`.
//! 4. Bind ESP32-P4 `UART1` (1 Mbps half-duplex serial bus) or `TWAI0` (CAN-FD) into
//!    `SERVO_BUS_SLOT::register_hooks(...)` once hardware servos are connected.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker};
use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::time::Duration as HalDuration;
use esp_hal::timer::timg::{MwdtStage, MwdtStageAction, TimerGroup};
use esp_println::println;
use rk_fw_core::config::{
    CONTROL_DT_SEC, CONTROL_PERIOD_MS, DEFAULT_JOINT_COUNT, HW_WATCHDOG_TIMEOUT_MS,
    USB_SERIAL_ESP32P4,
};
use rk_fw_core::copper::{ControlTask, current_led_mode};
use rk_fw_core::servo_bus::SERVO_BUS_SLOT;
use rk_fw_core::transport::HOST_LINK_MAILBOX;
use rk_control::JointCalibration;
use rk_proto::MAX_JOINTS;

/// Board-configurable status LED pin (reflects `Teach` 1 Hz blink, `Drive` solid, `EStop` 8 Hz strobe).
///
/// Adjust this alias to match your ESP32-P4 devkit schematic (e.g. `GPIO2`, `GPIO3`, or `GPIO48`).
macro_rules! status_led_pin {
    ($peripherals:expr) => {
        $peripherals.GPIO2
    };
}

/// Reserved 2 MiB QSPI flash region (16 × 128 KiB slots) for future larger MLP/GRU skills.
pub mod skill_partition;
#[cfg(feature = "usb-cdc")]
pub mod usb_cdc;
#[cfg(any(feature = "i3c-servo-bus", feature = "i2c-servo-bus"))]
pub mod i3c_servo;
#[cfg(feature = "i2c-servo-bus")]
pub mod hardware_i2c;
#[cfg(feature = "passthrough")]
pub mod passthrough;

#[cfg(all(feature = "i3c-servo-bus", feature = "i2c-servo-bus"))]
compile_error!("Enable either `i3c-servo-bus` or `i2c-servo-bus`, not both.");

#[cfg(all(
    feature = "passthrough",
    not(any(feature = "i3c-servo-bus", feature = "i2c-servo-bus"))
))]
compile_error!("`passthrough` requires either `i3c-servo-bus` or `i2c-servo-bus`.");

#[esp_hal_embassy::main]
async fn main(spawner: Spawner) {
    // esp-hal requires a global allocator for its drivers; keep the 96 KiB heap.
    esp_alloc::heap_allocator!(size: 96 * 1024);
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let mut timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_hal_embassy::init(timg0.timer0);

    // Status LED driven from `current_led_mode().is_lit(now_ms)` after each control tick.
    let mut status_led = Output::new(
        status_led_pin!(peripherals),
        Level::Low,
        OutputConfig::default(),
    );

    println!(
        "Rocky Humanoid ESP32-P4 Firmware ({}) booting (esp-hal-embassy)",
        USB_SERIAL_ESP32P4
    );
    println!(
        "Skill flash region reserved: {} KiB ({} x {} KiB slots @ 0x{:08X}..0x{:08X})",
        skill_partition::SKILL_REGION_BYTES / 1024,
        skill_partition::SKILL_SLOT_COUNT,
        skill_partition::SKILL_SLOT_BYTES / 1024,
        skill_partition::SKILL_REGION_BASE_OFFSET,
        skill_partition::SKILL_REGION_END_OFFSET,
    );

    // USB CDC-ACM transport scaffold is ready in `crate::usb_cdc` (`build_usb_cdc`,
    // `run_usb_device`, `run_usb_cdc_rx`, `run_usb_cdc_tx`). Bind your board's
    // `esp_hal::usb::otg::Usb` driver (or `usb_serial_jtag` fallback feeding
    // `usb_cdc::ingest_rx_bytes` / `usb_cdc::next_tx_frame`) once OTG PHY pins are wired.
    #[cfg(feature = "usb-cdc")]
    usb_cdc::spawn_note(&spawner);

    #[cfg(feature = "i3c-servo-bus")]
    i3c_servo::init_i3c_servo_bus();

    // Two native hardware I2C buses: Bus 0 = Lower Body (GPIO8 SCL / GPIO9 SDA),
    // Bus 1 = Upper Body (GPIO10 SCL / GPIO11 SDA), Fm+ @ 1 MHz.
    #[cfg(feature = "i2c-servo-bus")]
    {
        use esp_hal::i2c::master::{Config, I2c};
        use esp_hal::time::Rate;
        use static_cell::StaticCell;

        let config = Config::default().with_frequency(Rate::from_khz(1_000));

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

        i3c_servo::set_i3c_bus_transport(
            0,
            BUS0.init(hardware_i2c::Esp32I2cMaster::new(i2c0)),
        );
        i3c_servo::set_i3c_bus_transport(
            1,
            BUS1.init(hardware_i2c::Esp32I2cMaster::new(i2c1)),
        );
        i3c_servo::init_i3c_servo_bus();
        println!("Two-bus static I2C servo transport registered @ 1 MHz");
    }

    // Arm hardware watchdog (TIMG0 MWDT Stage0 -> ResetSystem after 250 ms).
    // Fed strictly after each clean control tick below.
    let mut wdt = timg0.wdt;
    wdt.set_timeout(
        MwdtStage::Stage0,
        HalDuration::from_millis(HW_WATCHDOG_TIMEOUT_MS),
    );
    wdt.set_stage_action(MwdtStage::Stage0, MwdtStageAction::ResetSystem);
    wdt.enable();
    println!("Hardware watchdog armed (TIMG0 MWDT {} ms)", HW_WATCHDOG_TIMEOUT_MS);

    let cal = [JointCalibration::default(); MAX_JOINTS];
    let mut control = ControlTask::new(DEFAULT_JOINT_COUNT, &cal);
    let mut ticker = Ticker::every(Duration::from_millis(CONTROL_PERIOD_MS));
    #[cfg(feature = "bench-skill")]
    let mut bench_tick: u32 = 0;

    loop {
        ticker.next().await;
        let now_ms = Instant::now().as_millis() as u32;

        // Embassy tasks own all I/O; the control step itself is pure and allocation-free.
        // Wire error counters are an explicit input, not a hidden global read.
        let cmd = HOST_LINK_MAILBOX.take_rx_cmd();
        let wire_errors = HOST_LINK_MAILBOX.wire_error_counts();
        let fb = SERVO_BUS_SLOT.read_feedback(CONTROL_DT_SEC);

        #[cfg(feature = "bench-skill")]
        let step_start = Instant::now();
        let out = control.step(now_ms, CONTROL_DT_SEC, cmd.as_ref(), &fb, wire_errors);
        #[cfg(feature = "bench-skill")]
        {
            let step_us = step_start.elapsed().as_micros();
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

        // Feed hardware watchdog only after a clean control cycle. A panic or
        // stall before this point leaves the watchdog to force a safe reset.
        wdt.feed();
    }
}
