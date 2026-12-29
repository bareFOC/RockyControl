//! Int8-quantized internal-SRAM MLP inference accelerated by ESP32-S3 PIE SIMD.
//!
//! Quantizes any `SkillArch::MlpF32` `.rkskill` v1 blob (up to `384 -> 128 -> 128 -> 22`)
//! into 16-byte-aligned **internal SRAM** (~72 KiB total, zero Flash XIP wait-states,
//! zero heap) with symmetric per-row `int8` weights and dynamic `int8` activations.
//!
//! On Xtensa LX7 (`ESP32-S3`), [`dot_i8_pie`] uses the 128-bit PIE vector unit
//! (`ee.vld.128.ip` + `ee.vmulas.s8.accx` + `rur.accx_0`) to execute **16 signed
//! `int8 × int8` MACs per cycle**.

use core::arch::asm;

use rk_control::skill_runtime::{SKILL_OBS_NORM_CLIP, read_f32_le};
use rk_proto::skill::{SKILL_HEADER_BYTES, SkillArch, SkillFaultCode, SkillHeader};

pub const MAX_Q8_OBS_PAD: usize = 384; // >= 380, multiple of 16
pub const MAX_Q8_HID_PAD: usize = 128; // == 128, multiple of 16
pub const MAX_Q8_ACT: usize = 24; // >= 22

/// 16-byte-aligned internal-SRAM quantized MLP (~72 KiB).
#[repr(C, align(16))]
pub struct MlpQ8 {
    pub w0: [i8; MAX_Q8_HID_PAD * MAX_Q8_OBS_PAD], // 49,152 B
    pub w1: [i8; MAX_Q8_HID_PAD * MAX_Q8_HID_PAD], // 16,384 B
    pub w2: [i8; MAX_Q8_ACT * MAX_Q8_HID_PAD],     //  3,072 B
    pub mean: [f32; MAX_Q8_OBS_PAD],
    pub inv_std: [f32; MAX_Q8_OBS_PAD],
    pub s0: [f32; MAX_Q8_HID_PAD],
    pub b0: [f32; MAX_Q8_HID_PAD],
    pub s1: [f32; MAX_Q8_HID_PAD],
    pub b1: [f32; MAX_Q8_HID_PAD],
    pub s2: [f32; MAX_Q8_ACT],
    pub b2: [f32; MAX_Q8_ACT],
    pub obs_dim: usize,
    pub obs_pad: usize,
    pub hid_dim: usize,
    pub hid_pad: usize,
    pub act_dim: usize,
}

impl MlpQ8 {
    pub const fn zeroed() -> Self {
        Self {
            w0: [0; MAX_Q8_HID_PAD * MAX_Q8_OBS_PAD],
            w1: [0; MAX_Q8_HID_PAD * MAX_Q8_HID_PAD],
            w2: [0; MAX_Q8_ACT * MAX_Q8_HID_PAD],
            mean: [0.0; MAX_Q8_OBS_PAD],
            inv_std: [0.0; MAX_Q8_OBS_PAD],
            s0: [0.0; MAX_Q8_HID_PAD],
            b0: [0.0; MAX_Q8_HID_PAD],
            s1: [0.0; MAX_Q8_HID_PAD],
            b1: [0.0; MAX_Q8_HID_PAD],
            s2: [0.0; MAX_Q8_ACT],
            b2: [0.0; MAX_Q8_ACT],
            obs_dim: 0,
            obs_pad: 0,
            hid_dim: 0,
            hid_pad: 0,
            act_dim: 0,
        }
    }

    /// Quantizes a validated `SkillArch::MlpF32` `.rkskill` blob from Flash XIP into SRAM.
    pub fn load_from_rkskill(&mut self, blob: &[u8]) -> Result<(), SkillFaultCode> {
        let header = SkillHeader::validate_blob(blob)?;
        if header.arch != SkillArch::MlpF32 {
            return Err(SkillFaultCode::UnsupportedArch);
        }
        let obs_dim = header.obs_dim as usize;
        let hid_dim = header.hidden_dim as usize;
        let act_dim = header.act_dim as usize;
        let obs_pad = (obs_dim + 15) & !15;
        let hid_pad = (hid_dim + 15) & !15;
        if obs_pad > MAX_Q8_OBS_PAD || hid_pad > MAX_Q8_HID_PAD || act_dim > MAX_Q8_ACT {
            return Err(SkillFaultCode::DimOverflow);
        }

        let p = &blob[SKILL_HEADER_BYTES..];
        let mean_off = 0usize;
        let inv_std_off = mean_off + obs_dim;
        let w0_off = inv_std_off + obs_dim;
        let b0_off = w0_off + hid_dim * obs_dim;
        let w1_off = b0_off + hid_dim;
        let b1_off = w1_off + hid_dim * hid_dim;
        let w2_off = b1_off + hid_dim;
        let b2_off = w2_off + act_dim * hid_dim;

        for i in 0..obs_dim {
            self.mean[i] = read_f32_le(p, mean_off + i);
            self.inv_std[i] = read_f32_le(p, inv_std_off + i);
        }
        quantize_matrix(p, w0_off, b0_off, hid_dim, obs_dim, obs_pad, &mut self.w0, &mut self.s0, &mut self.b0);
        quantize_matrix(p, w1_off, b1_off, hid_dim, hid_dim, hid_pad, &mut self.w1, &mut self.s1, &mut self.b1);
        quantize_matrix(p, w2_off, b2_off, act_dim, hid_dim, hid_pad, &mut self.w2, &mut self.s2, &mut self.b2);

        self.obs_dim = obs_dim;
        self.obs_pad = obs_pad;
        self.hid_dim = hid_dim;
        self.hid_pad = hid_pad;
        self.act_dim = act_dim;
        Ok(())
    }

    /// Forward pass using **ESP32-S3 Xtensa LX7 PIE SIMD** (`ee.vmulas.s8.accx`).
    #[inline(never)]
    pub fn forward_pie(&self, obs: &[f32], out: &mut [f32]) {
        self.forward_impl(obs, out, true);
    }

    /// Forward pass using **portable scalar `i32` MAC** in internal SRAM (for A/B timing).
    #[inline(never)]
    pub fn forward_scalar(&self, obs: &[f32], out: &mut [f32]) {
        self.forward_impl(obs, out, false);
    }

    fn forward_impl(&self, obs: &[f32], out: &mut [f32], use_pie: bool) {
        #[repr(C, align(16))]
        struct AlignedVec<const N: usize>([i8; N]);

        let mut x_q = AlignedVec([0i8; MAX_Q8_OBS_PAD]);
        let mut h0_q = AlignedVec([0i8; MAX_Q8_HID_PAD]);
        let mut h1_q = AlignedVec([0i8; MAX_Q8_HID_PAD]);
        let mut fbuf = [0.0_f32; MAX_Q8_OBS_PAD];

        // Normalize & clip observations
        let mut max_abs = 0.0_f32;
        for i in 0..self.obs_dim {
            let v = ((obs[i] - self.mean[i]) * self.inv_std[i])
                .clamp(-SKILL_OBS_NORM_CLIP, SKILL_OBS_NORM_CLIP);
            fbuf[i] = v;
            let a = if v < 0.0 { -v } else { v };
            if a > max_abs {
                max_abs = a;
            }
        }
        let sx = quantize_vec(max_abs, &fbuf[..self.obs_dim], &mut x_q.0[..self.obs_pad]);

        // Layer 0: obs_pad -> hid_dim
        let chunks0 = self.obs_pad >> 4;
        let mut h0_max = 0.0_f32;
        for r in 0..self.hid_dim {
            let w_row = &self.w0[r * self.obs_pad..];
            let acc = if use_pie {
                unsafe { dot_i8_pie(w_row.as_ptr(), x_q.0.as_ptr(), chunks0) }
            } else {
                dot_i8_scalar(w_row, &x_q.0, self.obs_pad)
            };
            let v = fast_tanh((acc as f32) * (self.s0[r] * sx) + self.b0[r]);
            fbuf[r] = v;
            let a = if v < 0.0 { -v } else { v };
            if a > h0_max {
                h0_max = a;
            }
        }
        let sh0 = quantize_vec(h0_max, &fbuf[..self.hid_dim], &mut h0_q.0[..self.hid_pad]);

        // Layer 1: hid_pad -> hid_dim
        let chunks1 = self.hid_pad >> 4;
        let mut h1_max = 0.0_f32;
        for r in 0..self.hid_dim {
            let w_row = &self.w1[r * self.hid_pad..];
            let acc = if use_pie {
                unsafe { dot_i8_pie(w_row.as_ptr(), h0_q.0.as_ptr(), chunks1) }
            } else {
                dot_i8_scalar(w_row, &h0_q.0, self.hid_pad)
            };
            let v = fast_tanh((acc as f32) * (self.s1[r] * sh0) + self.b1[r]);
            fbuf[r] = v;
            let a = if v < 0.0 { -v } else { v };
            if a > h1_max {
                h1_max = a;
            }
        }
        let sh1 = quantize_vec(h1_max, &fbuf[..self.hid_dim], &mut h1_q.0[..self.hid_pad]);

        // Layer 2: hid_pad -> act_dim
        for r in 0..self.act_dim {
            let w_row = &self.w2[r * self.hid_pad..];
            let acc = if use_pie {
                unsafe { dot_i8_pie(w_row.as_ptr(), h1_q.0.as_ptr(), chunks1) }
            } else {
                dot_i8_scalar(w_row, &h1_q.0, self.hid_pad)
            };
            out[r] = fast_tanh((acc as f32) * (self.s2[r] * sh1) + self.b2[r]);
        }
    }
}

fn quantize_matrix(
    payload: &[u8],
    w_off: usize,
    b_off: usize,
    rows: usize,
    cols: usize,
    cols_pad: usize,
    w_dst: &mut [i8],
    s_dst: &mut [f32],
    b_dst: &mut [f32],
) {
    for r in 0..rows {
        let mut max_abs = 0.0_f32;
        for c in 0..cols {
            let v = read_f32_le(payload, w_off + r * cols + c);
            let a = if v < 0.0 { -v } else { v };
            if a > max_abs {
                max_abs = a;
            }
        }
        let scale = if max_abs > 0.0 { max_abs / 127.0 } else { 1.0 };
        let inv_scale = 1.0 / scale;
        s_dst[r] = scale;
        b_dst[r] = read_f32_le(payload, b_off + r);
        let row_dst = &mut w_dst[r * cols_pad..(r + 1) * cols_pad];
        for c in 0..cols {
            let q = round_i8(read_f32_le(payload, w_off + r * cols + c) * inv_scale);
            row_dst[c] = q;
        }
        for c in cols..cols_pad {
            row_dst[c] = 0;
        }
    }
}

#[inline(always)]
fn quantize_vec(max_abs: f32, src: &[f32], dst: &mut [i8]) -> f32 {
    let scale = if max_abs > 0.0 { max_abs / 127.0 } else { 1.0 };
    let inv = 1.0 / scale;
    for i in 0..src.len() {
        dst[i] = round_i8(src[i] * inv);
    }
    for i in src.len()..dst.len() {
        dst[i] = 0;
    }
    scale
}

#[inline(always)]
fn round_i8(v: f32) -> i8 {
    let r = if v >= 0.0 { (v + 0.5) as i32 } else { (v - 0.5) as i32 };
    r.clamp(-127, 127) as i8
}

/// Fast rational `tanh(x)` approximation (max err `< 0.001` vs libm, ~10× faster).
#[inline(always)]
fn fast_tanh(x: f32) -> f32 {
    if x >= 4.0 {
        return 1.0;
    }
    if x <= -4.0 {
        return -1.0;
    }
    let x2 = x * x;
    let a = x * (135135.0 + x2 * (17325.0 + x2 * (378.0 + x2)));
    let b = 135135.0 + x2 * (62370.0 + x2 * (3150.0 + x2 * 28.0));
    a / b
}

#[inline(always)]
fn dot_i8_scalar(a: &[i8], b: &[i8], len: usize) -> i32 {
    let mut acc = 0i32;
    for i in 0..len {
        acc += (a[i] as i32) * (b[i] as i32);
    }
    acc
}

/// ESP32-S3 Xtensa LX7 PIE 128-bit SIMD signed `int8` dot product with
/// zero-overhead hardware loop (`loopnez`).
///
/// Safety: `a` and `b` MUST be **16-byte aligned** and valid for `chunks16 * 16` bytes.
#[inline(always)]
unsafe fn dot_i8_pie(a: *const i8, b: *const i8, chunks16: usize) -> i32 {
    let mut acc: i32;
    unsafe {
        asm!(
            "ee.zero.accx",
            "loopnez {n}, 1f",
            "ee.vld.128.ip q0, {a}, 16",
            "ee.vld.128.ip q1, {b}, 16",
            "ee.vmulas.s8.accx q0, q1",
            "1:",
            "rur.accx_0 {out}",
            a = inout(reg) a => _,
            b = inout(reg) b => _,
            n = in(reg) chunks16,
            out = out(reg) acc,
            options(nostack, preserves_flags),
        );
    }
    acc
}
