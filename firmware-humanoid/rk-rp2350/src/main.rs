//! Rocky Humanoid RP2350 Firmware (`embassy-rp` + `embassy-usb`).
//!
//! # Architecture
//! - **Control Runtime:** A dedicated Embassy `control` task drives
//!   `rk_fw_core::copper::ControlTask` (a plain, allocation-free wrapper over
//!   `DirectServoKernel::step()`) at a deterministic 200 Hz (`Ticker`, 5 ms period).
//!   There is no copper-rs (`cu29`) runtime on the MCU: a single scheduler (Embassy)
//!   owns all timing, I/O and task orchestration.
//! - **Async I/O & Scheduling:** `embassy-rp` + `embassy-executor` concurrently servicing:
//!   1. Wired USB transport:
//!      - Default (`--features usb-cdc`): USB CDC-ACM virtual serial (`postcard` COBS frames)
//!      - Wired USB Networking (`--no-default-features --features usb-net,bench-loopback`):
//!        USB CDC-NCM Ethernet (`10.42.0.2/24`, UDP port `7777`)
//!   2. 200 Hz `control` task reading the latest host command from `HOST_LINK_MAILBOX`
//!      (latest-wins), servo feedback from `SERVO_BUS_SLOT` with the hardware IMU
//!      snapshot from `IMU_SLOT` merged in, and publishing servo commands + telemetry
//!      back to the mailbox.
//!   3. Hardware RP2350 `Watchdog` (250 ms timeout, fed only after each healthy control tick)
//!   4. Status LED (`GPIO25`) reflecting `Teach` (1 Hz blink), `Drive` (solid), `EStop` (8 Hz strobe)

#![no_std]
#![no_main]

#[cfg(all(feature = "imu-bno055", not(feature = "imu-lsm6dsv")))]
mod imu_bno055;
#[cfg(feature = "imu-lsm6dsv")]
mod imu_lsm6dsv;
#[cfg(any(feature = "i3c-servo-bus", feature = "i2c-servo-bus"))]
mod i3c_simplefoc;
#[cfg(feature = "i2c-servo-bus")]
mod hardware_i2c;
#[cfg(feature = "i3c-servo-bus")]
mod pio_i3c;
#[cfg(feature = "passthrough")]
mod passthrough;
mod flash_store;
mod servo_uart;
mod usb_cdc;
mod usb_net;

use defmt::info;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_rp::bind_interrupts;
use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::gpio::{Level, Output};
use embassy_rp::Peri;
use embassy_rp::peripherals::{USB, WATCHDOG};
use embassy_rp::usb::{Driver as UsbDriver, InterruptHandler as UsbInterruptHandler};
use embassy_rp::watchdog::Watchdog;
use embassy_time::{Duration, Instant, Ticker};
use rk_control::{JointCalibration, RawServoCommand, RawServoFeedback};
use rk_fw_core::config::{CONTROL_PERIOD_MS, HW_WATCHDOG_TIMEOUT_MS};
use rk_fw_core::control_task::{RobotIo, control_task as shared_control_task};
use rk_fw_core::copper::{ControlTask, current_led_mode};
use rk_fw_core::flash_config::PersistedConfig;
use rk_fw_core::imu::IMU_SLOT;
use rk_fw_core::servo_bus::SERVO_BUS_SLOT;
use rk_fw_core::transport::HOST_LINK_MAILBOX;
use rk_proto::{BalanceGains, HostToMcu, ImpactWireConfig, MAX_JOINTS, McuToHost, UvcGaitConfig};
use rk_proto::skill::{MAX_SKILL_SLOTS, SKILL_SLOT_BASELINE};
use panic_probe as _;

// The high-rate LSM6DSV (SPI1) and legacy BNO055 (I2C0) IMUs are mutually
// exclusive: motor-current disturbance makes the BNO055 magnetometer untrustworthy
// whenever the LSM6DSV is the active control source.
#[cfg(all(feature = "imu-bno055", feature = "imu-lsm6dsv"))]
compile_error!(
    "Enable either `imu-bno055` or `imu-lsm6dsv`, not both. The LSM6DSV replaces the BNO055 in the control path."
);

// Both servo-bus transports register hooks in SERVO_BUS_SLOT; enabling two
// would let call order silently decide the winner. Reject the conflict instead.
#[cfg(any(
    all(feature = "uart-servo-bus", feature = "i3c-servo-bus"),
    all(feature = "uart-servo-bus", feature = "i2c-servo-bus"),
    all(feature = "i3c-servo-bus", feature = "i2c-servo-bus")
))]
compile_error!(
    "Enable exactly one servo-bus transport: `uart-servo-bus`, `i3c-servo-bus` or `i2c-servo-bus`."
);

#[cfg(all(
    feature = "passthrough",
    not(any(feature = "i3c-servo-bus", feature = "i2c-servo-bus"))
))]
compile_error!("`passthrough` requires either `i3c-servo-bus` or `i2c-servo-bus`.");

// The lower-body I2C bus uses GPIO10/11, which are also SPI1 for the LSM6DSV.
#[cfg(all(feature = "i2c-servo-bus", feature = "imu-lsm6dsv"))]
compile_error!("`i2c-servo-bus` and `imu-lsm6dsv` conflict on GPIO10/11.");

// --- RP2350 Interrupt Bindings ---
// A single binding covers every feature combination: USB is always active, and
// I2C0 is only consumed by the optional BNO055 IMU (binding it when unused is
// harmless). This replaces the previously duplicated `Irqs` cfg predicates.
bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => UsbInterruptHandler<USB>;
    I2C0_IRQ => embassy_rp::i2c::InterruptHandler<embassy_rp::peripherals::I2C0>;
});

#[cfg(all(feature = "usb-cdc", feature = "usb-net"))]
compile_error!(
    "Enable either `usb-cdc` (USB serial) or `usb-net` (USB CDC-NCM networking), not both simultaneously."
);

#[cfg(not(any(feature = "usb-cdc", feature = "usb-net")))]
compile_error!("Enable one wired transport feature: `usb-cdc` or `usb-net`.");

pub(crate) const fn active_profile() -> &'static rk_robot_profile::RobotProfile {
    rk_profile_humanoid::PROFILE
}

/// Resolves a read-only RP2350 XIP Flash slice for a `.rkskill` slot.
///
/// Returns `None` for [`SKILL_SLOT_BASELINE`] or out-of-range/empty slots,
/// avoiding any SRAM allocation for skill weights.
#[inline]
fn resolve_skill_xip_slice(slot: u8, slot_mask: u8) -> Option<&'static [u8]> {
    if slot == SKILL_SLOT_BASELINE
        || (slot as usize) >= MAX_SKILL_SLOTS
        || ((slot_mask >> slot) & 1) == 0
    {
        return None;
    }
    flash_store::skill_slot_xip_slice(slot as usize)
}

/// Board I/O adapter for the shared, runtime-agnostic control task.
///
/// All timing comes from Embassy (`Ticker` + `Instant`); all data comes from the
/// existing global mailboxes and servo-bus hooks. The shared kernel is constructed
/// by `rk_fw_core::control_task::control_task` with the crate-default 21 joints and
/// identity calibration (the historical board configuration).
struct HardwareRobotIo {
    ticker: Ticker,
    led: Output<'static>,
    watchdog: Watchdog,
    wd_timeout: Duration,
    boot_config: Option<PersistedConfig>,
    skill_slot_mask: u8,
}

impl RobotIo for HardwareRobotIo {
    fn profile(&self) -> &'static rk_robot_profile::RobotProfile {
        active_profile()
    }

    fn calibration(&self) -> [JointCalibration; MAX_JOINTS] {
        if let Some(cfg) = self.boot_config {
            return cfg.calibration;
        }
        let p = active_profile();
        let mut cal = [JointCalibration::default(); MAX_JOINTS];
        for i in 0..p.joint_count.min(MAX_JOINTS) {
            cal[i].min_rad = p.default_limits[i][0];
            cal[i].max_rad = p.default_limits[i][1];
            cal[i].max_torque_nm = p.max_torque_nm[i];
            cal[i].max_velocity_rad_s = p.max_velocity_rad_s[i];
        }
        cal
    }

    fn initial_balance_gains(&self) -> Option<BalanceGains> {
        self.boot_config.map(|c| c.balance_gains)
    }

    fn initial_uvc_gait(&self) -> Option<UvcGaitConfig> {
        self.boot_config.map(|c| c.uvc_gait)
    }

    fn initial_impact_config(&self) -> Option<ImpactWireConfig> {
        self.boot_config.map(|c| c.impact)
    }

    fn initial_skill_slot_mask(&self) -> u8 {
        self.skill_slot_mask
    }

    fn on_flash_commit(&mut self, control: &ControlTask) {
        flash_store::request_commit(PersistedConfig::from_kernel(control.kernel()));
    }

    fn on_skill_runtime(&mut self, active_slot: u8, target_slot: u8) {
        // Zero-copy XIP Flash slice resolution (no SRAM allocated for weights).
        let _active_xip = resolve_skill_xip_slice(active_slot, self.skill_slot_mask);
        let _target_xip = resolve_skill_xip_slice(target_slot, self.skill_slot_mask);
    }

    async fn wait_tick(&mut self) {
        embassy_futures::yield_now().await;
        self.ticker.next().await;
    }

    fn now_ms(&self) -> u32 {
        Instant::now().as_millis() as u32
    }

    fn take_cmd(&mut self) -> Option<HostToMcu> {
        // Latest-wins host command; wire errors are read explicitly below and
        // passed into the pure control step (no hidden global mailbox read).
        HOST_LINK_MAILBOX.take_rx_cmd()
    }

    fn wire_error_counts(&self) -> (u16, u16) {
        HOST_LINK_MAILBOX.wire_error_counts()
    }

    fn read_feedback(&mut self, dt_sec: f32) -> RawServoFeedback {
        // Servo feedback from the active bus. Merge the hardware IMU snapshot into
        // the feedback exactly as the old `ServoBusBridge` did (the I3C adapter also
        // does this internally, so re-merging is idempotent for that bus).
        let mut fb = SERVO_BUS_SLOT.read_feedback(dt_sec);
        if let Some(hw_imu) = IMU_SLOT.latest() {
            fb.imu = hw_imu;
            fb.imu_source_mask = IMU_SLOT.latest_source_mask();
        }
        fb
    }

    fn write_command(&mut self, cmd: &RawServoCommand) {
        SERVO_BUS_SLOT.write_command(cmd);
    }

    fn publish_telemetry(&mut self, telem: McuToHost) {
        HOST_LINK_MAILBOX.publish_tx_telem(telem);
    }

    fn post_tick(&mut self, now_ms: u32) {
        // Physical safety mode LED.
        let led_mode = current_led_mode();
        if led_mode.is_lit(now_ms) {
            self.led.set_high();
        } else {
            self.led.set_low();
        }

        // Feed hardware watchdog only after a clean control cycle. A panic or
        // stall before this point leaves the watchdog to force a safe reset.
        self.watchdog.feed(self.wd_timeout);
    }
}

/// Thin board wrapper around the shared 200 Hz control loop.
///
/// The control logic (kernel stepping, dt, tick fan-out) lives exclusively in
/// `rk_fw_core::control_task::control_task`, so firmware and simulation execute
/// the exact same code path. This task only supplies the board I/O adapter and
/// starts the watchdog.
#[embassy_executor::task]
async fn control_task(
    led: Output<'static>,
    watchdog: Peri<'static, WATCHDOG>,
    boot_config: Option<PersistedConfig>,
    skill_slot_mask: u8,
) {
    let wd_timeout = Duration::from_millis(HW_WATCHDOG_TIMEOUT_MS);
    let mut hw_watchdog = Watchdog::new(watchdog);
    hw_watchdog.start(wd_timeout);

    let io = HardwareRobotIo {
        ticker: Ticker::every(Duration::from_millis(CONTROL_PERIOD_MS)),
        led,
        watchdog: hw_watchdog,
        wd_timeout,
        boot_config,
        skill_slot_mask,
    };

    info!("Embassy control runtime started @ 200 Hz (5 ms period) in Teach mode");

    shared_control_task(io).await;
}

#[embassy_executor::main(executor = "embassy_rp::executor::Executor", entry = "cortex_m_rt::entry")]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // Boot reset-reason telemetry (before the hardware watchdog is started
    // in `control_task`): distinguish a 250 ms watchdog timeout (`TIMER`)
    // from a software-forced reset (`FORCE`) and from POWMAN-level causes
    // (power-on/brown-out/run-pin/watchdog-through-powman) in bench logs.
    {
        let reason = embassy_rp::pac::WATCHDOG.reason().read();
        let chip_reset = embassy_rp::pac::POWMAN.chip_reset().read();
        info!(
            "boot reset: watchdog_timer={} watchdog_force={} powman_chip_reset=0x{:08x} por={} bor={} run_low={} dp_reset_req={} rescue={} wd_powman_async={} wd_powman={} wd_swcore={} wd_rsm={} glitch={}",
            reason.timer(),
            reason.force(),
            chip_reset.0,
            chip_reset.had_por(),
            chip_reset.had_bor(),
            chip_reset.had_run_low(),
            chip_reset.had_dp_reset_req(),
            chip_reset.had_rescue(),
            chip_reset.had_watchdog_reset_powman_async(),
            chip_reset.had_watchdog_reset_powman(),
            chip_reset.had_watchdog_reset_swcore(),
            chip_reset.had_watchdog_reset_rsm(),
            chip_reset.had_glitch_detect(),
        );
    }

    info!("Rocky Humanoid RP2350 Firmware booting (embassy-rp)");

    // 1. Status LED (Pico 2 onboard LED on GPIO25) owned by the control task.
    let status_led = Output::new(p.PIN_25, Level::Low);

    // 2. Bind Servo Bus (Milestone 2.1: BenchLoopbackBus default; Milestone 2.2: UART0 1 Mbps)
    #[cfg(feature = "uart-servo-bus")]
    servo_uart::init_uart_servo_bus(p.UART0, p.PIN_0, p.PIN_1);

    // 2b. Optional Bosch BNO055 9-Axis IMU over I2C0 (GPIO4 SDA / GPIO5 SCL @ 400 kHz).
    // Suppressed when the high-rate LSM6DSV is enabled (magnetometer disturbed by motor currents).
    #[cfg(all(feature = "imu-bno055", not(feature = "imu-lsm6dsv")))]
    imu_bno055::spawn_bno055(&spawner, p.I2C0, p.PIN_5, p.PIN_4, Irqs);

    // 2c. Optional ST LSM6DSV16X 6-axis IMU over dedicated SPI1 @ 960 Hz FIFO / 200 Hz bursts.
    #[cfg(feature = "imu-lsm6dsv")]
    imu_lsm6dsv::spawn_lsm6dsv(
        &spawner,
        p.SPI1,
        p.PIN_10,
        p.PIN_11,
        p.PIN_8,
        p.PIN_9,
        p.DMA_CH0,
        p.DMA_CH1,
    );

    // 3. Bring up wired USB transport FIRST so 1200-baud BOOTSEL is always reachable
    // even if downstream hardware buses stall.
    let usb_driver = UsbDriver::new(p.USB, Irqs);
    #[cfg(feature = "usb-cdc")]
    {
        info!("Transport: Wired USB CDC-ACM (postcard COBS)");
        usb_cdc::spawn_usb_cdc(&spawner, usb_driver);
    }
    #[cfg(all(feature = "usb-net", not(feature = "usb-cdc")))]
    {
        info!("Transport: Wired USB Networking CDC-NCM (10.42.0.2:7777 UDP)");
        usb_net::spawn_usb_net(&spawner, usb_driver);
    }

    // 2d. SimpleFOC I3C servo bus adapter + RP2350 PIO2 I3C SDR master.
    // Auto-probes (GPIO11 SCL / GPIO10 SDA) vs (GPIO10 SCL / GPIO11 SDA) on bus_id = 1.
    #[cfg(feature = "i3c-servo-bus")]
    {
        static PIO_I3C_BUS1: static_cell::StaticCell<pio_i3c::Rp2350PioI3c> =
            static_cell::StaticCell::new();
        let bus1 = PIO_I3C_BUS1.init(pio_i3c::Rp2350PioI3c::init_auto_pins(
            pio_i3c::DEFAULT_I3C_SCL_PIN,
            pio_i3c::DEFAULT_I3C_SDA_PIN,
            pio_i3c::DEFAULT_I3C_FREQ_KHZ,
        ));
        i3c_simplefoc::set_i3c_bus_transport(1, bus1);
        i3c_simplefoc::init_i3c_servo_bus();
    }

    // 2e. Native hardware I2C servo buses, Fm+ @ 1 MHz:
    //   Bus 0 = Lower Body, I2C1 GPIO10/SDA + GPIO11/SCL (bench wiring:
    //   the shared FishyServo bus uses GPIO11 SCL / GPIO10 SDA).
    //   Bus 1 = Upper Body, I2C0 GPIO0/SDA + GPIO1/SCL.
    #[cfg(feature = "i2c-servo-bus")]
    {
        let frequency =
            hardware_i2c::Rp2350I2cMaster::checked_frequency(hardware_i2c::SERVO_I2C_FREQ_HZ);

        static BUS0: static_cell::StaticCell<hardware_i2c::Rp2350I2cMaster> =
            static_cell::StaticCell::new();
        static BUS1: static_cell::StaticCell<hardware_i2c::Rp2350I2cMaster> =
            static_cell::StaticCell::new();

        // I2C1 owns the physical lower-body bus (GPIO11 SCL / GPIO10 SDA).
        // The masters drive the `DW_apb_i2c` PAC registers directly with a
        // bounded synchronous deadline loop (see `hardware_i2c`).
        i3c_simplefoc::set_i3c_bus_transport(
            0,
            BUS0.init(hardware_i2c::Rp2350I2cMaster::new_i2c1(
                p.I2C1, p.PIN_11, p.PIN_10, 11, 10, frequency,
            )),
        );
        i3c_simplefoc::set_i3c_bus_transport(
            1,
            BUS1.init(hardware_i2c::Rp2350I2cMaster::new_i2c0(
                p.I2C0, p.PIN_1, p.PIN_0, 1, 0, frequency,
            )),
        );
        i3c_simplefoc::init_i3c_servo_bus();
        info!("Two-bus static I2C servo transport registered @ {} Hz", frequency);
    }

    // 3b. Load persisted calibration & tuning from QSPI flash before starting control_task,
    // then hand the flash peripheral to the async writer task.
    let mut qspi_flash = Flash::<_, Blocking, { flash_store::FLASH_SIZE_BYTES }>::new_blocking(p.FLASH);
    let boot_config = flash_store::load_boot_config(&mut qspi_flash);
    let skill_dir = flash_store::scan_boot_skills(&mut qspi_flash);
    info!(
        "Skill store boot scan: {} valid skill(s) (slot_mask=0b{:08b})",
        skill_dir.valid_count(),
        skill_dir.slot_mask()
    );
    spawner
        .spawn(flash_store::flash_writer_task(qspi_flash).expect("spawn flash_writer_task"));

    // 4. Spawn the single deterministic control task. Embassy owns all scheduling.
    spawner.spawn(
        control_task(status_led, p.WATCHDOG, boot_config, skill_dir.slot_mask())
            .expect("spawn control_task"),
    );
}
