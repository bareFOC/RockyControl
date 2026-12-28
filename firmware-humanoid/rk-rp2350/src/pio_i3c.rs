//! RP2350 MIPI I3C SDR master on `PIO2` SM0, adapted from `AgentLA-rust`.
//!
//! Implements [`rk_multibus::PioI3c`] using synchronous `PIO2` FIFO polling
//! (no `.await` inside bus transactions). Requires an **adjacent** GPIO pair
//! `(scl, sda)` where `|scl - sda| == 1` (default: `GPIO3` = SCL, `GPIO2` = SDA).

#![cfg(feature = "i3c-servo-bus")]

use core::sync::atomic::{AtomicU32, Ordering};
use defmt::info;
use embassy_rp::clocks::clk_sys_freq;
use embassy_rp::pac;
use embassy_rp::pio::program::pio_asm;
use rk_multibus::{PioError, PioI3c};

static LAST_ARB_DIAG: AtomicU32 = AtomicU32::new(0);
static LAST_ADDR_ST: AtomicU32 = AtomicU32::new(0);
static I2C_PROBE_BITS: AtomicU32 = AtomicU32::new(0);

/// Returns packed `(i2c_probe << 24) | (arb_st << 16) | (addr_st << 8) | d1`.
pub fn last_arb_diag() -> u32 {
    (I2C_PROBE_BITS.load(Ordering::Relaxed) << 24)
        | (LAST_ARB_DIAG.load(Ordering::Relaxed) & 0x00FF_00FF)
        | ((LAST_ADDR_ST.load(Ordering::Relaxed) & 0xFF) << 8)
}

/// Default I3C pins for 1-leg bench testing on Pi Pico 2 (confirmed `AgentLA`
/// wiring: `GPIO11` = SCL, `GPIO10` = SDA; conflicts with `imu-lsm6dsv` SPI1 on GPIO8..11).
pub const DEFAULT_I3C_SCL_PIN: u32 = 11;
pub const DEFAULT_I3C_SDA_PIN: u32 = 10;
pub const DEFAULT_I3C_FREQ_KHZ: u32 = 100;

const FUNCSEL_PIO2: u8 = 8;

const ST_OK: i8 = 0;
const ST_IBI: i8 = 1;
const ST_NAK_ARBHDR: i8 = 2;
const ST_NAK_ADDR: i8 = 3;

#[derive(Clone, Copy)]
struct Programs {
    sdr: [u16; 32],
    sdr_len: usize,
    overlay: [u16; 32],
    overlay_len: usize,
    helper: [u16; 16],
    off_stop: u32,
    off_restart: u32,
    off_scl0: u32,
    off_exec: u32,
    off_xfer: u32,
    off_overlay_restart: u32,
}

fn build_programs() -> Programs {
    let sdr = pio_asm!(
        ".side_set 1 opt",
        ".wrap_target",
        "inst_parser:",
        "    pull block",
        "    out pc, 5",
        "PUBLIC cmd_stop:",
        "    out y, 10    side 0",
        "    set pins, 0",
        "    set pindirs, 1 [4]",
        "stop_delay:",
        "    jmp y--, stop_delay",
        "    nop side 1 [2]",
        "    set pindirs, 0",
        "    jmp inst_parser",
        "PUBLIC cmd_restart:",
        "    nop side 0 [0]",
        "    set pins, 1",
        "    set pindirs, 1 [4]",
        "    nop side 1 [4]",
        "    set pins, 0 [4]",
        "    jmp inst_parser",
        "PUBLIC cmd_scl0:",
        "    nop",
        "    jmp inst_parser side 0 [0]",
        "PUBLIC cmd_exec:",
        "    out exec, 16",
        "    jmp inst_parser",
        "    nop",
        "PUBLIC cmd_xfer_bits:",
        "    out x, 3",
        "    jmp fastentry side 0",
        "nextbit:",
        "    nop [2]",
        "fastentry:",
        "    out pindirs, 1 side 0 [0]",
        "    out pins, 1 side 0 [0]",
        "    out y, 1",
        "    jmp !y, skipdelay",
        "    set y, 1 [3]",
        "delay:",
        "    jmp y--, delay [7]",
        "skipdelay:",
        "    in pins, 1 [0]",
        "    out pindirs, 1 side 1",
        "    jmp x-- nextbit [0]",
        ".wrap",
    );

    let overlay = pio_asm!(
        ".side_set 1 opt",
        ".wrap_target",
        "inst_parser:",
        "    nop",
        "    nop",
        "    nop",
        "    nop",
        "    nop",
        "    nop",
        "    nop",
        "    nop",
        "    nop",
        "PUBLIC cmd_restart:",
        "    nop",
        "    nop side 0 [2]",
        "    in pins, 1",
        "    jmp pin, target_wants_to_continue",
        "    out NULL, 2",
        "target_wants_to_continue:",
        "    out pindirs, 1 side 1 [1]",
        "    out pindirs, 1 [2]",
        "    nop side 0",
        "    set pindirs, 0 [4]",
        "    jmp inst_parser side 0 [1]",
        ".wrap",
    );

    let helper = pio_asm!(
        ".side_set 1 opt",
        "    set pindirs, 1 side 1 [3]",
        "    out pindirs, 2 side 1",
        "    nop side 0",
        "    out pindirs, 1 [0]",
        "    out pins, 1 [0]",
        "    nop side 1 [0]",
        "    nop side 1 [7]",
        "    nop side 0 [7]",
        "    out x, 5",
    );

    let mut sdr_arr = [0u16; 32];
    for (i, &w) in sdr.program.code.iter().enumerate() {
        sdr_arr[i] = w;
    }
    let mut ov_arr = [0u16; 32];
    for (i, &w) in overlay.program.code.iter().enumerate() {
        ov_arr[i] = w;
    }
    let mut hp_arr = [0u16; 16];
    for (i, &w) in helper.program.code.iter().enumerate() {
        hp_arr[i] = w;
    }

    Programs {
        sdr: sdr_arr,
        sdr_len: sdr.program.code.len(),
        overlay: ov_arr,
        overlay_len: overlay.program.code.len(),
        helper: hp_arr,
        off_stop: sdr.public_defines.cmd_stop as u32,
        off_restart: sdr.public_defines.cmd_restart as u32,
        off_scl0: sdr.public_defines.cmd_scl0 as u32,
        off_exec: sdr.public_defines.cmd_exec as u32,
        off_xfer: sdr.public_defines.cmd_xfer_bits as u32,
        off_overlay_restart: overlay.public_defines.cmd_restart as u32,
    }
}

#[inline(always)]
fn wait_tx_empty() {
    for _ in 0..100_000u32 {
        if pac::PIO2.fstat().read().txempty() & 1 != 0 {
            return;
        }
    }
}

#[inline(always)]
fn wait_idle() {
    for _ in 0..100_000u32 {
        if pac::PIO2.sm(0).addr().read().addr() == 0 {
            return;
        }
    }
}

#[inline(always)]
fn put32(word: u32) {
    for _ in 0..100_000u32 {
        if pac::PIO2.fstat().read().txfull() & 1 == 0 {
            break;
        }
    }
    pac::PIO2.txf(0).write_value(word);
}

#[inline(always)]
fn put32_no_check(word: u32) {
    pac::PIO2.txf(0).write_value(word);
}

#[inline(always)]
fn get32() -> u32 {
    for _ in 0..100_000u32 {
        if pac::PIO2.fstat().read().rxempty() & 1 == 0 {
            return pac::PIO2.rxf(0).read();
        }
    }
    0xFFFF_FFFF
}

#[inline(always)]
fn set_autopush(bits: u8) {
    pac::PIO2.sm(0).shiftctrl().write(|w| {
        w.set_pull_thresh(0);
        w.set_out_shiftdir(true);
        w.set_in_shiftdir(false);
        w.set_push_thresh(bits);
        w.set_autopush(true);
        w.set_autopull(false);
    });
}

fn set_clkdiv(freq_khz: u32) {
    let freq_khz = freq_khz.clamp(40, 12_500);
    let sys = clk_sys_freq() as u64;
    let pio_clk = (freq_khz as u64) * 10_000;
    let div_x256 = ((sys * 256) / pio_clk).max(256);
    let int = (div_x256 / 256) as u16;
    let frac = (div_x256 % 256) as u8;
    pac::PIO2.sm(0).clkdiv().write(|w| {
        w.set_int(int);
        w.set_frac(frac);
    });
}

fn configure_pins(scl: u32, sda: u32) {
    for &pin in &[scl, sda] {
        pac::IO_BANK0.gpio(pin as usize).ctrl().write(|w| {
            w.set_funcsel(FUNCSEL_PIO2);
        });
        pac::PADS_BANK0.gpio(pin as usize).modify(|w| {
            w.set_iso(false);
            w.set_ie(true);
            w.set_od(false);
            w.set_pue(true);
            w.set_pde(false);
            // Low drive + slow slew prevents SCL ringing / double-edge WKPF on jumpers.
            w.set_slewfast(false);
            w.set_drive(pac::pads::vals::Drive::_2M_A);
        });
    }
}

fn pinctrl_initial(scl: u32, sda: u32) {
    let base = scl.min(sda);
    pac::PIO2.sm(0).pinctrl().write(|w| {
        w.set_set_count(1);
        w.set_set_base(scl as u8);
        w.set_out_count(2);
        w.set_out_base(base as u8);
        w.set_in_base(sda as u8);
        w.set_sideset_count(2);
        w.set_sideset_base(scl as u8);
    });
}

fn pinctrl_normal(scl: u32, sda: u32) {
    pac::PIO2.sm(0).pinctrl().write(|w| {
        w.set_set_count(1);
        w.set_set_base(sda as u8);
        w.set_out_count(1);
        w.set_out_base(sda as u8);
        w.set_in_base(sda as u8);
        w.set_sideset_count(2);
        w.set_sideset_base(scl as u8);
    });
}

#[inline(always)]
fn opcode_xfer(bitcount: u32, v: [u32; 6], p: &Programs) -> u32 {
    p.off_xfer
        | ((bitcount - 1) << 5)
        | (v[0] << 8)
        | (v[1] << 12)
        | (v[2] << 16)
        | (v[3] << 20)
        | (v[4] << 24)
        | (v[5] << 28)
}

#[inline(always)]
fn opcode_setdir(dirscl: u32, dirsda: u32, p: &Programs) -> u32 {
    ((p.helper[1] as u32) << 5) | (dirscl << 21) | (dirsda << 22) | p.off_exec
}

#[inline(always)]
fn opcode_start(p: &Programs) -> u32 {
    ((p.helper[0] as u32) << 5) | p.off_exec
}
#[inline(always)]
fn opcode_stop(p: &Programs) -> u32 {
    p.off_stop
}
#[inline(always)]
fn opcode_restart(p: &Programs) -> u32 {
    p.off_restart
}
#[inline(always)]
fn opcode_scl0(p: &Programs) -> u32 {
    p.off_scl0
}
#[inline(always)]
fn opcode_t_bit(controller_abort: bool, p: &Programs) -> u32 {
    (1 << 8) | (1 << 7) | ((controller_abort as u32) << 6) | p.off_overlay_restart
}

#[inline(always)]
fn sdr_wbit(v: u32) -> u32 {
    (v << 1) | 1 | (1 << 3)
}
#[inline(always)]
fn od_wbit(v: u32) -> u32 {
    ((v ^ 1) << 0) | ((v ^ 1) << 3) | (1 << 2)
}
#[inline(always)]
const fn od_rbit() -> u32 {
    1 << 2
}
#[inline(always)]
const fn od_rackbit() -> u32 {
    1 << 2
}
#[inline(always)]
fn sdr_rbit(end: u32) -> u32 {
    end << 3
}

struct Hal<'a> {
    p: &'a Programs,
}

impl<'a> Hal<'a> {
    #[inline(always)]
    fn start(&self) {
        put32(opcode_start(self.p));
    }
    #[inline(always)]
    fn restart(&self) {
        put32(opcode_restart(self.p));
        put32(opcode_scl0(self.p));
    }
    #[inline(always)]
    fn stop(&self) {
        put32(opcode_stop(self.p));
        wait_tx_empty();
        wait_idle();
        cortex_m::asm::delay(3000); // 20 us t_FREE / t_BUF for STM32H503 I3C2_TIMINGR1
    }

    fn overlay(&self, on: bool) {
        wait_tx_empty();
        wait_idle();
        let start = self.p.off_overlay_restart as usize;
        if on {
            for i in start..self.p.overlay_len {
                pac::PIO2.instr_mem(i).write(|w| w.set_instr_mem(self.p.overlay[i]));
            }
        } else {
            for i in start..self.p.overlay_len {
                pac::PIO2.instr_mem(i).write(|w| w.set_instr_mem(self.p.sdr[i]));
            }
        }
    }

    fn sdr_write_addr(&self, value: u8) -> i8 {
        wait_tx_empty();
        set_autopush(9);
        let v = value as u32;
        let c0 = opcode_xfer(
            6,
            [
                sdr_wbit((v >> 7) & 1),
                sdr_wbit((v >> 6) & 1),
                sdr_wbit((v >> 5) & 1),
                sdr_wbit((v >> 4) & 1),
                sdr_wbit((v >> 3) & 1),
                sdr_wbit((v >> 2) & 1),
            ],
            self.p,
        );
        let c1 = opcode_xfer(
            3,
            [
                sdr_wbit((v >> 1) & 1),
                sdr_wbit(v & 1),
                od_rackbit(),
                0,
                0,
                0,
            ],
            self.p,
        );
        put32_no_check(c0);
        put32_no_check(c1);
        put32_no_check(opcode_scl0(self.p));
        let resp = get32();
        let st = if resp & 1 != 0 { ST_NAK_ADDR } else { ST_OK };
        LAST_ADDR_ST.store(st as u8 as u32, Ordering::Relaxed);
        st
    }

    fn sdr_write(&self, value: u8) {
        wait_tx_empty();
        set_autopush(9);
        let v = value as u32;
        let tbit = ((v.count_ones() & 1) ^ 1) as u32;
        let c0 = opcode_xfer(
            6,
            [
                sdr_wbit((v >> 7) & 1),
                sdr_wbit((v >> 6) & 1),
                sdr_wbit((v >> 5) & 1),
                sdr_wbit((v >> 4) & 1),
                sdr_wbit((v >> 3) & 1),
                sdr_wbit((v >> 2) & 1),
            ],
            self.p,
        );
        let c1 = opcode_xfer(
            3,
            [
                sdr_wbit((v >> 1) & 1),
                sdr_wbit(v & 1),
                sdr_wbit(tbit),
                0,
                0,
                0,
            ],
            self.p,
        );
        put32_no_check(c0);
        put32_no_check(c1);
        put32_no_check(opcode_scl0(self.p));
        let _ = get32();
    }

    fn sdr_read(&self, continue_transfer: bool) -> u32 {
        wait_tx_empty();
        set_autopush(9);
        let c0 = opcode_xfer(
            6,
            [
                sdr_rbit(0),
                sdr_rbit(0),
                sdr_rbit(0),
                sdr_rbit(0),
                sdr_rbit(0),
                sdr_rbit(0),
            ],
            self.p,
        );
        let c1 = opcode_xfer(2, [sdr_rbit(0), sdr_rbit(0), 0, 0, 0, 0], self.p);
        put32_no_check(c0);
        put32_no_check(c1);
        put32_no_check(opcode_t_bit(continue_transfer, self.p));
        get32()
    }

    fn od_read8(&self) -> u8 {
        wait_tx_empty();
        set_autopush(8);
        let c0 = opcode_xfer(
            6,
            [
                od_rbit(),
                od_rbit(),
                od_rbit(),
                od_rbit(),
                od_rbit(),
                od_rbit(),
            ],
            self.p,
        );
        let c1 = opcode_xfer(2, [od_rbit(), od_rbit(), 0, 0, 0, 0], self.p);
        put32_no_check(c0);
        put32_no_check(c1);
        put32_no_check(opcode_scl0(self.p));
        get32() as u8
    }

    fn arbhdr(&self) -> (i8, u8) {
        wait_tx_empty();
        set_autopush(6);
        let c0 = opcode_xfer(
            6,
            [
                od_wbit(1),
                od_wbit(1),
                od_wbit(1),
                od_wbit(1),
                od_wbit(1),
                od_wbit(1),
            ],
            self.p,
        );
        let c1 = opcode_xfer(3, [od_wbit(0), od_wbit(0), od_rackbit(), 0, 0, 0], self.p);
        let c2 = opcode_xfer(3, [od_wbit(1), od_wbit(1), od_wbit(0), 0, 0, 0], self.p);
        put32_no_check(c0);
        put32_no_check(opcode_scl0(self.p));
        let d0 = get32();
        set_autopush(3);
        let (st, d1) = if d0 == 0x3f {
            put32_no_check(c1);
            put32_no_check(opcode_scl0(self.p));
            let d = get32();
            (if d & 1 != 0 { ST_NAK_ARBHDR } else { ST_OK }, d)
        } else {
            put32_no_check(c2);
            put32_no_check(opcode_scl0(self.p));
            (ST_IBI, get32())
        };
        let arbdata = ((d0 << 2) | (d1 >> 1)) as u8;
        LAST_ARB_DIAG.store(
            ((st as u8 as u32) << 16) | ((d0 & 0xFF) << 8) | (d1 & 0xFF),
            Ordering::Relaxed,
        );
        (st, arbdata)
    }
}

fn do_write(h: &Hal<'_>, addr: u8, data: &[u8]) -> i8 {
    h.start();
    let (arb_st, _) = h.arbhdr();
    if arb_st != ST_OK {
        h.stop();
        return arb_st;
    }
    h.restart();
    let result = h.sdr_write_addr(addr << 1);
    if result == ST_OK {
        for &b in data {
            h.sdr_write(b);
        }
    }
    h.stop();
    result
}

fn do_read(h: &Hal<'_>, addr: u8, rx: &mut [u8]) -> i8 {
    h.start();
    let (arb_st, _) = h.arbhdr();
    if arb_st != ST_OK {
        h.stop();
        return arb_st;
    }
    h.restart();
    let addr_st = h.sdr_write_addr((addr << 1) | 1);
    if addr_st == ST_OK {
        h.overlay(true);
        for i in 0..rx.len() {
            let v = h.sdr_read(i + 1 == rx.len());
            rx[i] = (v >> 1) as u8;
        }
        h.overlay(false);
    }
    h.stop();
    addr_st
}

fn do_rstdaa(h: &Hal<'_>) -> i8 {
    h.start();
    let (st, _) = h.arbhdr();
    if st == ST_OK {
        h.sdr_write(0x06);
    }
    h.stop();
    st
}

fn do_entdaa(h: &Hal<'_>, proposed: u8) -> i8 {
    h.start();
    let (st, _) = h.arbhdr();
    if st != ST_OK {
        h.stop();
        return st;
    }
    h.sdr_write(0x07);
    h.restart();
    let a_st = h.sdr_write_addr((0x7e << 1) | 1);
    if a_st != ST_OK {
        h.stop();
        return a_st;
    }
    for _ in 0..8 {
        let _ = h.od_read8();
    }
    let shifted = (proposed as u32) << 1;
    let par = (shifted.count_ones() & 1) ^ 1;
    let w_st = h.sdr_write_addr((shifted | par) as u8);
    h.stop();
    w_st
}

/// Assigns consecutive dynamic addresses `base_addr, base_addr + 1, ...` using
/// individual `ENTDAA` frames (`START + 0x7E + W + 0x07 + RESTART + 0x7E + R ... STOP`)
/// because STM32H503 targets that lose PID arbitration require a clean `STOP`/`START`
/// before participating in the next `ENTDAA`. Returns assigned count.
fn do_entdaa_multi(h: &Hal<'_>, base_addr: u8, max_targets: u8) -> u8 {
    let mut assigned = 0u8;
    while assigned < max_targets {
        let proposed = base_addr.saturating_add(assigned);
        if proposed > 0x77 {
            break;
        }
        let mut st = do_entdaa(h, proposed);
        if st != ST_OK && assigned > 0 {
            // Give a PID-arbitration loser extra time to re-arm I3C2 before retrying.
            cortex_m::asm::delay(300_000); // 2 ms @ 150 MHz
            st = do_entdaa(h, proposed);
        }
        if st != ST_OK {
            break;
        }
        assigned += 1;
        cortex_m::asm::delay(450_000); // 3 ms @ 150 MHz between ENTDAA frames
    }
    assigned
}

/// RP2350 PIO2 SM0 MIPI I3C SDR master implementing [`PioI3c`].
pub struct Rp2350PioI3c {
    programs: Programs,
    scl_pin: u32,
    sda_pin: u32,
}

impl Rp2350PioI3c {
    /// Initializes `PIO2` SM0 for I3C SDR on adjacent pins `(scl_pin, sda_pin)`.
    pub fn init(scl_pin: u32, sda_pin: u32, freq_khz: u32) -> Self {
        // Ensure PIO2 is out of reset even on cold power-up.
        pac::RESETS.reset().modify(|w| w.set_pio2(false));
        while !pac::RESETS.reset_done().read().pio2() {}

        // Issue a clean 100 kHz open-drain STOP/idle pulse before handing pins to PIO2.
        let _ = bitbang_i2c_probe(scl_pin, sda_pin, 0x40);

        let programs = build_programs();
        pac::PIO2.ctrl().modify(|w| w.set_sm_enable(0));

        for i in 0..programs.sdr_len {
            pac::PIO2.instr_mem(i).write(|w| w.set_instr_mem(programs.sdr[i]));
        }

        pac::PIO2.sm(0).execctrl().write(|w| {
            w.set_wrap_top((programs.sdr_len - 1) as u8);
            w.set_wrap_bottom(0);
            w.set_side_en(true);
            w.set_jmp_pin(sda_pin as u8);
        });
        set_autopush(0);
        pinctrl_initial(scl_pin, sda_pin);
        configure_pins(scl_pin, sda_pin);
        pac::PIO2
            .input_sync_bypass()
            .write_value((1u32 << sda_pin) | (1u32 << scl_pin));
        set_clkdiv(freq_khz);

        pac::PIO2.ctrl().modify(|w| w.set_sm_enable(1));

        let (dirs0, dirs1) = if scl_pin < sda_pin { (1, 0) } else { (0, 1) };
        put32(opcode_setdir(dirs0, dirs1, &programs));
        wait_tx_empty();
        wait_idle();
        pinctrl_normal(scl_pin, sda_pin);

        info!(
            "RP2350 PIO2 I3C SDR master initialized (SCL=GPIO{}, SDA=GPIO{}, {} kHz)",
            scl_pin, sda_pin, freq_khz
        );

        Self {
            programs,
            scl_pin,
            sda_pin,
        }
    }

    /// Probes `(scl_pin, sda_pin)` and `(sda_pin, scl_pin)` across leg node
    /// addresses (`0x20..=0x26`) and BareBoot (`0x40`), selecting whichever
    /// orientation receives an ACK. Falls back to `(scl_pin, sda_pin)`.
    pub fn init_auto_pins(scl_pin: u32, sda_pin: u32, freq_khz: u32) -> Self {
        let mut drv = Self::init(scl_pin, sda_pin, freq_khz);
        if drv.probe_targets().is_some() {
            return drv;
        }
        let mut swapped = Self::init(sda_pin, scl_pin, freq_khz);
        if let Some(addr) = swapped.probe_targets() {
            info!(
                "PIO2 I3C auto-detected swapped pins: SCL=GPIO{}, SDA=GPIO{} (ACK from 0x{:02x})",
                sda_pin, scl_pin, addr
            );
            return swapped;
        }
        defmt::warn!(
            "PIO2 I3C: no ACK on 0x20..=0x26 / 0x40 in either orientation; defaulting to SCL=GPIO{}, SDA=GPIO{}",
            scl_pin, sda_pin
        );
        Self::init(scl_pin, sda_pin, freq_khz)
    }

    fn probe_targets(&mut self) -> Option<u8> {
        let mut bits = 0u32;
        if bitbang_i2c_probe(self.scl_pin, self.sda_pin, 0x7E) {
            bits |= 1;
        }
        I2C_PROBE_BITS.store(bits, Ordering::Relaxed);
        configure_pins(self.scl_pin, self.sda_pin);

        let h = Hal { p: &self.programs };
        let _ = do_rstdaa(&h);
        cortex_m::asm::delay(15_000);
        if do_entdaa_multi(&h, 0x40, 8) > 0 {
            return Some(0x40);
        }
        let mut buf = [0u8; 2];
        for addr in (0x20u8..=0x26u8).chain(core::iter::once(0x40u8)) {
            if self.transaction(addr, &[0x00, 0x00], &mut buf).is_ok() {
                return Some(addr);
            }
        }
        None
    }
}

impl PioI3c for Rp2350PioI3c {
    fn probe(&mut self, address: u8) -> Result<(), PioError> {
        if address < 0x08 || (address ^ 0x7E).count_ones() <= 1 {
            return Err(PioError::NoAcknowledge);
        }
        let h = Hal { p: &self.programs };
        let mut st = do_write(&h, address, &[0x00, 0x00]);
        if st == ST_NAK_ADDR {
            cortex_m::asm::delay(15_000); // ~100 us turnaround retry
            st = do_write(&h, address, &[0x00, 0x00]);
        }
        match st {
            ST_OK => Ok(()),
            ST_NAK_ADDR | ST_NAK_ARBHDR => Err(PioError::NoAcknowledge),
            ST_IBI => Err(PioError::ArbitrationLoss),
            _ => Err(PioError::Bus),
        }
    }

    fn transaction(&mut self, address: u8, tx: &[u8], rx: &mut [u8]) -> Result<(), PioError> {
        let h = Hal { p: &self.programs };
        if address == 0x7E {
            let st = match tx {
                [0x06] | [0x06, _] => do_rstdaa(&h),
                [0x07, proposed] => do_entdaa(&h, *proposed),
                [0x08, base] => {
                    if do_entdaa_multi(&h, *base, 8) > 0 {
                        ST_OK
                    } else {
                        ST_NAK_ADDR
                    }
                }
                _ => return Err(PioError::Bus),
            };
            return if st == ST_OK {
                Ok(())
            } else {
                Err(PioError::NoAcknowledge)
            };
        }
        // Never transmit MIPI I3C reserved addresses (< 0x08 or 1-bit Hamming distance
        // from 0x7E: 0x3E, 0x5E, 0x6E, 0x76, 0x7A, 0x7C, 0x7F), as STM32H503 I3C2
        // treats them as a corrupted 0x7E broadcast and locks out until HDR exit.
        if address < 0x08 || (address ^ 0x7E).count_ones() <= 1 {
            return Err(PioError::NoAcknowledge);
        }
        // Raw transfers pass their bytes through verbatim (including `0xFFFF`).
        if !tx.is_empty() {
            let wire_tx = if tx == [0xF0, 0x00] && rx.is_empty() {
                &[0xF0u8][..]
            } else {
                tx
            };
            let mut st = do_write(&h, address, wire_tx);
            let mut retries = 0u8;
            while st == ST_NAK_ADDR && retries < 5 {
                cortex_m::asm::delay(30_000); // ~200 us @ 150 MHz for STM32H503 ISR/task turnaround
                st = do_write(&h, address, wire_tx);
                retries += 1;
            }
            if st != ST_OK {
                return Err(match st {
                    ST_NAK_ADDR | ST_NAK_ARBHDR => PioError::NoAcknowledge,
                    ST_IBI => PioError::ArbitrationLoss,
                    _ => PioError::Bus,
                });
            }
            if !rx.is_empty() {
                // Allow STM32H503 I3C2_EV ISR to finish preload_read() for the new
                // register pointer before issuing the read frame so stale TXFIFO bytes
                // from the previous pointer are never returned.
                cortex_m::asm::delay(60_000); // ~400 us @ 150 MHz
            }
        }
        if !rx.is_empty() {
            let mut st = do_read(&h, address, rx);
            let mut retries = 0u8;
            while st == ST_NAK_ADDR && retries < 30 {
                cortex_m::asm::delay(30_000); // ~200 us @ 150 MHz for STM32H503 ISR turnaround
                st = do_read(&h, address, rx);
                retries += 1;
            }
            if st != ST_OK {
                return Err(match st {
                    ST_NAK_ADDR | ST_NAK_ARBHDR => PioError::NoAcknowledge,
                    ST_IBI => PioError::ArbitrationLoss,
                    _ => PioError::Bus,
                });
            }
        }
        Ok(())
    }
}

fn bitbang_i2c_probe(scl: u32, sda: u32, addr7: u8) -> bool {
    let scl_m = 1u32 << scl;
    let sda_m = 1u32 << sda;
    for &pin in &[scl, sda] {
        pac::IO_BANK0.gpio(pin as usize).ctrl().write(|w| w.set_funcsel(5));
        pac::PADS_BANK0.gpio(pin as usize).modify(|w| {
            w.set_iso(false);
            w.set_ie(true);
            w.set_od(false);
            w.set_pue(true);
            w.set_pde(false);
        });
    }
    pac::SIO.gpio_oe(0).value_clr().write_value(scl_m | sda_m);
    pac::SIO.gpio_out(0).value_clr().write_value(scl_m | sda_m);
    let dly = || cortex_m::asm::delay(750); // ~5 us @ 150 MHz (~100 kHz)
    dly();
    // START: SDA low while SCL high
    pac::SIO.gpio_oe(0).value_set().write_value(sda_m);
    dly();
    pac::SIO.gpio_oe(0).value_set().write_value(scl_m);
    dly();
    let byte = addr7 << 1;
    for i in (0..8).rev() {
        if (byte >> i) & 1 != 0 {
            pac::SIO.gpio_oe(0).value_clr().write_value(sda_m);
        } else {
            pac::SIO.gpio_oe(0).value_set().write_value(sda_m);
        }
        dly();
        pac::SIO.gpio_oe(0).value_clr().write_value(scl_m);
        dly();
        pac::SIO.gpio_oe(0).value_set().write_value(scl_m);
        dly();
    }
    // Release SDA for ACK
    pac::SIO.gpio_oe(0).value_clr().write_value(sda_m);
    dly();
    pac::SIO.gpio_oe(0).value_clr().write_value(scl_m);
    dly();
    let ack = (pac::SIO.gpio_in(0).read() & sda_m) == 0;
    pac::SIO.gpio_oe(0).value_set().write_value(scl_m);
    dly();
    // STOP: SDA low, SCL high, SDA high
    pac::SIO.gpio_oe(0).value_set().write_value(sda_m);
    dly();
    pac::SIO.gpio_oe(0).value_clr().write_value(scl_m);
    dly();
    pac::SIO.gpio_oe(0).value_clr().write_value(sda_m);
    dly();
    ack
}
