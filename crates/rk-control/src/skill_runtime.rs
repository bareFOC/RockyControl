//! Generalized `#![no_std]` skill policy runtime for `.rkskill` v1 blobs (zero heap).
//!
//! Reads little-endian `f32` weights directly from XIP Flash or RAM slices via
//! unaligned-safe [`read_f32_le`], eliminating alignment UB and SRAM copies.
//!
//! # `.rkskill` v1 Payload Layouts (all `f32` little-endian, row-major `(out, in)`)
//!
//! ## `SkillArch::MlpF32`
//! Matches `training/export_policy_to_rust.py` verbatim. Hidden layers and output
//! use `tanhf`, with observation normalization clamped to `[-5.0, 5.0]`:
//!
//! | Order | Tensor        | Shape                         | Floats                  |
//! |-------|---------------|-------------------------------|-------------------------|
//! | 1     | `obs_mean`    | `[obs_dim]`                   | `obs_dim`               |
//! | 2     | `obs_inv_std` | `[obs_dim]`                   | `obs_dim`               |
//! | 3     | `w0`          | `[hidden_dim, obs_dim]`       | `hidden_dim * obs_dim`  |
//! | 4     | `b0`          | `[hidden_dim]`                | `hidden_dim`            |
//! | 5     | `w1`          | `[hidden_dim, hidden_dim]`    | `hidden_dim * hidden_dim`|
//! | 6     | `b1`          | `[hidden_dim]`                | `hidden_dim`            |
//! | 7     | `w2`          | `[act_dim, hidden_dim]`       | `act_dim * hidden_dim`  |
//! | 8     | `b2`          | `[act_dim]`                   | `act_dim`               |
//!
//! Total size:
//! `total_floats = 2*obs_dim + hidden_dim*obs_dim + hidden_dim + hidden_dim*hidden_dim + hidden_dim + act_dim*hidden_dim + act_dim`,
//! `payload_len_bytes == total_floats * 4`.
//!
//! ## `SkillArch::GruMlpF32`
//! Single-layer GRU encoder (`input_dim = obs_dim`, `h = hidden_dim`) in standard
//! PyTorch/JAX gate order (`r, z, n`), followed by a `tanhf` linear head:
//!
//! | Order | Tensor        | Shape                  | Floats              |
//! |-------|---------------|------------------------|---------------------|
//! | 1     | `obs_mean`    | `[obs_dim]`            | `obs_dim`           |
//! | 2     | `obs_inv_std` | `[obs_dim]`            | `obs_dim`           |
//! | 3     | `w_ir`        | `[h, obs_dim]`         | `h * obs_dim`       |
//! | 4     | `b_ir`        | `[h]`                  | `h`                 |
//! | 5     | `w_hr`        | `[h, h]`               | `h * h`             |
//! | 6     | `b_hr`        | `[h]`                  | `h`                 |
//! | 7     | `w_iz`        | `[h, obs_dim]`         | `h * obs_dim`       |
//! | 8     | `b_iz`        | `[h]`                  | `h`                 |
//! | 9     | `w_hz`        | `[h, h]`               | `h * h`             |
//! | 10    | `b_hz`        | `[h]`                  | `h`                 |
//! | 11    | `w_in`        | `[h, obs_dim]`         | `h * obs_dim`       |
//! | 12    | `b_in`        | `[h]`                  | `h`                 |
//! | 13    | `w_hn`        | `[h, h]`               | `h * h`             |
//! | 14    | `b_hn`        | `[h]`                  | `h`                 |
//! | 15    | `w_out`       | `[act_dim, h]`         | `act_dim * h`       |
//! | 16    | `b_out`       | `[act_dim]`            | `act_dim`           |
//!
//! GRU equations (PyTorch `nn.GRU` convention):
//! ```text
//! x = clamp((obs - obs_mean) * obs_inv_std, -5.0, 5.0)
//! r = sigmoid(w_ir * x + b_ir + w_hr * h_prev + b_hr)
//! z = sigmoid(w_iz * x + b_iz + w_hz * h_prev + b_hz)
//! n = tanh(w_in * x + b_in + r * (w_hn * h_prev + b_hn))
//! h = (1 - z) * n + z * h_prev
//! y = tanh(w_out * h + b_out)
//! ```
//!
//! Total size:
//! `total_floats = 2*obs_dim + 3*(h*obs_dim + h + h*h + h) + act_dim*h + act_dim`,
//! `payload_len_bytes == total_floats * 4`.
//!
//! ## `SkillArch::MlpI8Quantized`
//! Currently rejected with [`SkillFaultCode::UnsupportedArch`].

use libm::{expf, tanhf};
use rk_proto::{
    MAX_SKILL_SLOTS, SKILL_HEADER_BYTES, SKILL_SLOT_BASELINE, SkillArch, SkillFaultCode,
    SkillHeader, SkillMode, SkillTelemetry,
};

/// Maximum supported observation vector width (supports stacked history).
pub const MAX_SKILL_OBS_DIM: usize = 512;
/// Maximum supported hidden layer width for [`SkillArch::MlpF32`].
pub const MAX_SKILL_HIDDEN_DIM: usize = 128;
/// Maximum supported hidden state width for [`SkillArch::GruMlpF32`].
pub const MAX_SKILL_GRU_HIDDEN_DIM: usize = 64;
/// Maximum supported action vector width.
pub const MAX_SKILL_ACT_DIM: usize = 28;
/// Clamp bound applied after `(obs - mean) * inv_std`.
pub const SKILL_OBS_NORM_CLIP: f32 = 5.0_f32;

/// Zero-copy little-endian `f32` reader safe for unaligned XIP Flash slices.
#[inline]
pub fn read_f32_le(bytes: &[u8], float_idx: usize) -> f32 {
    let off = float_idx * 4;
    f32::from_le_bytes([
        bytes[off],
        bytes[off + 1],
        bytes[off + 2],
        bytes[off + 3],
    ])
}

#[inline]
fn sigmoidf(x: f32) -> f32 {
    if x >= 0.0_f32 {
        let e = expf(-x);
        1.0_f32 / (1.0_f32 + e)
    } else {
        let e = expf(x);
        e / (1.0_f32 + e)
    }
}

/// Computes the exact expected payload byte length for a `.rkskill` v1 header,
/// verifying architecture support and runtime dimension limits.
pub fn expected_payload_bytes(header: &SkillHeader) -> Result<usize, SkillFaultCode> {
    let obs_dim = header.obs_dim as usize;
    let hidden_dim = header.hidden_dim as usize;
    let act_dim = header.act_dim as usize;

    if obs_dim == 0 || hidden_dim == 0 || act_dim == 0 {
        return Err(SkillFaultCode::InvalidHeader);
    }
    if obs_dim > MAX_SKILL_OBS_DIM || act_dim > MAX_SKILL_ACT_DIM {
        return Err(SkillFaultCode::DimOverflow);
    }

    let total_floats = match header.arch {
        SkillArch::MlpF32 => {
            if hidden_dim > MAX_SKILL_HIDDEN_DIM {
                return Err(SkillFaultCode::DimOverflow);
            }
            let norm = obs_dim
                .checked_mul(2)
                .ok_or(SkillFaultCode::DimOverflow)?;
            let l0_w = hidden_dim
                .checked_mul(obs_dim)
                .ok_or(SkillFaultCode::DimOverflow)?;
            let l1_w = hidden_dim
                .checked_mul(hidden_dim)
                .ok_or(SkillFaultCode::DimOverflow)?;
            let l2_w = act_dim
                .checked_mul(hidden_dim)
                .ok_or(SkillFaultCode::DimOverflow)?;
            norm.checked_add(l0_w)
                .and_then(|v| v.checked_add(hidden_dim))
                .and_then(|v| v.checked_add(l1_w))
                .and_then(|v| v.checked_add(hidden_dim))
                .and_then(|v| v.checked_add(l2_w))
                .and_then(|v| v.checked_add(act_dim))
                .ok_or(SkillFaultCode::DimOverflow)?
        }
        SkillArch::GruMlpF32 => {
            if hidden_dim > MAX_SKILL_GRU_HIDDEN_DIM {
                return Err(SkillFaultCode::DimOverflow);
            }
            let norm = obs_dim
                .checked_mul(2)
                .ok_or(SkillFaultCode::DimOverflow)?;
            let gate_in = hidden_dim
                .checked_mul(obs_dim)
                .ok_or(SkillFaultCode::DimOverflow)?;
            let gate_h = hidden_dim
                .checked_mul(hidden_dim)
                .ok_or(SkillFaultCode::DimOverflow)?;
            let per_gate = gate_in
                .checked_add(hidden_dim)
                .and_then(|v| v.checked_add(gate_h))
                .and_then(|v| v.checked_add(hidden_dim))
                .ok_or(SkillFaultCode::DimOverflow)?;
            let gru_total = per_gate
                .checked_mul(3)
                .ok_or(SkillFaultCode::DimOverflow)?;
            let out_w = act_dim
                .checked_mul(hidden_dim)
                .ok_or(SkillFaultCode::DimOverflow)?;
            norm.checked_add(gru_total)
                .and_then(|v| v.checked_add(out_w))
                .and_then(|v| v.checked_add(act_dim))
                .ok_or(SkillFaultCode::DimOverflow)?
        }
        SkillArch::MlpI8Quantized => return Err(SkillFaultCode::UnsupportedArch),
    };

    total_floats
        .checked_mul(4)
        .ok_or(SkillFaultCode::DimOverflow)
}

/// Validated zero-copy view of a `.rkskill` v1 header and weight payload slice.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SkillSlotView<'a> {
    header: SkillHeader,
    payload: &'a [u8],
}

impl<'a> SkillSlotView<'a> {
    /// Validates magic, schema, mode/arch, CRC-32, dimension bounds, and exact
    /// payload byte length without copying or allocating.
    pub fn from_blob(blob: &'a [u8]) -> Result<Self, SkillFaultCode> {
        let header = SkillHeader::validate_blob(blob)?;
        let expected_bytes = expected_payload_bytes(&header)?;
        if header.payload_len_bytes as usize != expected_bytes {
            return Err(SkillFaultCode::InvalidHeader);
        }
        let end = SKILL_HEADER_BYTES
            .checked_add(expected_bytes)
            .ok_or(SkillFaultCode::InvalidHeader)?;
        if blob.len() < end {
            return Err(SkillFaultCode::InvalidHeader);
        }
        Ok(Self {
            header,
            payload: &blob[SKILL_HEADER_BYTES..end],
        })
    }

    #[inline]
    pub const fn header(&self) -> &SkillHeader {
        &self.header
    }

    #[inline]
    pub const fn payload(&self) -> &'a [u8] {
        self.payload
    }
}

/// Evaluates one forward pass of a [`SkillArch::MlpF32`] payload.
pub fn step_mlp_f32(
    header: &SkillHeader,
    payload: &[u8],
    obs: &[f32],
    out: &mut [f32],
) -> Result<(), SkillFaultCode> {
    if header.arch != SkillArch::MlpF32 {
        return Err(SkillFaultCode::UnsupportedArch);
    }
    let expected = expected_payload_bytes(header)?;
    if payload.len() < expected {
        return Err(SkillFaultCode::InvalidHeader);
    }
    let obs_dim = header.obs_dim as usize;
    let hidden_dim = header.hidden_dim as usize;
    let act_dim = header.act_dim as usize;
    if obs.len() < obs_dim || out.len() < act_dim {
        return Err(SkillFaultCode::DimOverflow);
    }

    let mean_off = 0usize;
    let inv_std_off = mean_off + obs_dim;
    let w0_off = inv_std_off + obs_dim;
    let b0_off = w0_off + hidden_dim * obs_dim;
    let w1_off = b0_off + hidden_dim;
    let b1_off = w1_off + hidden_dim * hidden_dim;
    let w2_off = b1_off + hidden_dim;
    let b2_off = w2_off + act_dim * hidden_dim;

    let mut norm = [0.0_f32; MAX_SKILL_OBS_DIM];
    for i in 0..obs_dim {
        let mean = read_f32_le(payload, mean_off + i);
        let inv_std = read_f32_le(payload, inv_std_off + i);
        let v = ((obs[i] - mean) * inv_std).clamp(-SKILL_OBS_NORM_CLIP, SKILL_OBS_NORM_CLIP);
        norm[i] = v;
    }

    let mut h0 = [0.0_f32; MAX_SKILL_HIDDEN_DIM];
    for r in 0..hidden_dim {
        let row = w0_off + r * obs_dim;
        let mut acc = read_f32_le(payload, b0_off + r);
        for c in 0..obs_dim {
            acc += read_f32_le(payload, row + c) * norm[c];
        }
        h0[r] = tanhf(acc);
    }

    let mut h1 = [0.0_f32; MAX_SKILL_HIDDEN_DIM];
    for r in 0..hidden_dim {
        let row = w1_off + r * hidden_dim;
        let mut acc = read_f32_le(payload, b1_off + r);
        for c in 0..hidden_dim {
            acc += read_f32_le(payload, row + c) * h0[c];
        }
        h1[r] = tanhf(acc);
    }

    for r in 0..act_dim {
        let row = w2_off + r * hidden_dim;
        let mut acc = read_f32_le(payload, b2_off + r);
        for c in 0..hidden_dim {
            acc += read_f32_le(payload, row + c) * h1[c];
        }
        let y = tanhf(acc);
        if !y.is_finite() {
            return Err(SkillFaultCode::NonFiniteOutput);
        }
        out[r] = y;
    }
    Ok(())
}

/// Evaluates one forward pass of a [`SkillArch::GruMlpF32`] payload, updating
/// `gru_state[..header.hidden_dim]` in place.
pub fn step_gru_mlp_f32(
    header: &SkillHeader,
    payload: &[u8],
    obs: &[f32],
    gru_state: &mut [f32],
    out: &mut [f32],
) -> Result<(), SkillFaultCode> {
    if header.arch != SkillArch::GruMlpF32 {
        return Err(SkillFaultCode::UnsupportedArch);
    }
    let expected = expected_payload_bytes(header)?;
    if payload.len() < expected {
        return Err(SkillFaultCode::InvalidHeader);
    }
    let obs_dim = header.obs_dim as usize;
    let h_dim = header.hidden_dim as usize;
    let act_dim = header.act_dim as usize;
    if obs.len() < obs_dim || gru_state.len() < h_dim || out.len() < act_dim {
        return Err(SkillFaultCode::DimOverflow);
    }

    let mean_off = 0usize;
    let inv_std_off = mean_off + obs_dim;

    let w_ir_off = inv_std_off + obs_dim;
    let b_ir_off = w_ir_off + h_dim * obs_dim;
    let w_hr_off = b_ir_off + h_dim;
    let b_hr_off = w_hr_off + h_dim * h_dim;

    let w_iz_off = b_hr_off + h_dim;
    let b_iz_off = w_iz_off + h_dim * obs_dim;
    let w_hz_off = b_iz_off + h_dim;
    let b_hz_off = w_hz_off + h_dim * h_dim;

    let w_in_off = b_hz_off + h_dim;
    let b_in_off = w_in_off + h_dim * obs_dim;
    let w_hn_off = b_in_off + h_dim;
    let b_hn_off = w_hn_off + h_dim * h_dim;

    let w_out_off = b_hn_off + h_dim;
    let b_out_off = w_out_off + act_dim * h_dim;

    let mut norm = [0.0_f32; MAX_SKILL_OBS_DIM];
    for i in 0..obs_dim {
        let mean = read_f32_le(payload, mean_off + i);
        let inv_std = read_f32_le(payload, inv_std_off + i);
        norm[i] = ((obs[i] - mean) * inv_std).clamp(-SKILL_OBS_NORM_CLIP, SKILL_OBS_NORM_CLIP);
    }

    let mut h_new = [0.0_f32; MAX_SKILL_GRU_HIDDEN_DIM];
    for r in 0..h_dim {
        let row_in = r * obs_dim;
        let row_h = r * h_dim;

        // r = sigmoid(W_ir x + b_ir + W_hr h + b_hr)
        let mut r_in = read_f32_le(payload, b_ir_off + r);
        for c in 0..obs_dim {
            r_in += read_f32_le(payload, w_ir_off + row_in + c) * norm[c];
        }
        let mut r_h = read_f32_le(payload, b_hr_off + r);
        for c in 0..h_dim {
            r_h += read_f32_le(payload, w_hr_off + row_h + c) * gru_state[c];
        }
        let r_gate = sigmoidf(r_in + r_h);

        // z = sigmoid(W_iz x + b_iz + W_hz h + b_hz)
        let mut z_in = read_f32_le(payload, b_iz_off + r);
        for c in 0..obs_dim {
            z_in += read_f32_le(payload, w_iz_off + row_in + c) * norm[c];
        }
        let mut z_h = read_f32_le(payload, b_hz_off + r);
        for c in 0..h_dim {
            z_h += read_f32_le(payload, w_hz_off + row_h + c) * gru_state[c];
        }
        let z_gate = sigmoidf(z_in + z_h);

        // n = tanh(W_in x + b_in + r * (W_hn h + b_hn))
        let mut n_in = read_f32_le(payload, b_in_off + r);
        for c in 0..obs_dim {
            n_in += read_f32_le(payload, w_in_off + row_in + c) * norm[c];
        }
        let mut n_h = read_f32_le(payload, b_hn_off + r);
        for c in 0..h_dim {
            n_h += read_f32_le(payload, w_hn_off + row_h + c) * gru_state[c];
        }
        let n_gate = tanhf(n_in + r_gate * n_h);

        let h_val = (1.0_f32 - z_gate) * n_gate + z_gate * gru_state[r];
        if !h_val.is_finite() {
            return Err(SkillFaultCode::NonFiniteOutput);
        }
        h_new[r] = h_val;
    }

    gru_state[..h_dim].copy_from_slice(&h_new[..h_dim]);

    for r in 0..act_dim {
        let row = w_out_off + r * h_dim;
        let mut acc = read_f32_le(payload, b_out_off + r);
        for c in 0..h_dim {
            acc += read_f32_le(payload, row + c) * gru_state[c];
        }
        let y = tanhf(acc);
        if !y.is_finite() {
            return Err(SkillFaultCode::NonFiniteOutput);
        }
        out[r] = y;
    }
    Ok(())
}

/// Validates and evaluates a single `.rkskill` v1 blob once.
///
/// Designed for host/MCU parity tests and Track D tooling.
pub fn eval_blob_once(
    blob: &[u8],
    obs: &[f32],
    gru_state: Option<&mut [f32]>,
    out: &mut [f32],
) -> Result<SkillHeader, SkillFaultCode> {
    let view = SkillSlotView::from_blob(blob)?;
    match view.header.arch {
        SkillArch::MlpF32 => step_mlp_f32(&view.header, view.payload, obs, out)?,
        SkillArch::GruMlpF32 => {
            let state = gru_state.ok_or(SkillFaultCode::DimOverflow)?;
            step_gru_mlp_f32(&view.header, view.payload, obs, state, out)?;
        }
        SkillArch::MlpI8Quantized => return Err(SkillFaultCode::UnsupportedArch),
    }
    Ok(view.header)
}

/// Maximum supported single-frame locomotion observation width (`grav(3)+gyro(3)+q(22)+dq(22)+prev_act(22)+cmd(4)`).
pub const SKILL_LOCO_FRAME_DIM: usize = 76;
/// Maximum stacked observation history length held on-device inside [`SkillRuntime`].
pub const MAX_SKILL_HISTORY_LEN: usize = 8;
/// Skill IDs trained for prone/belly-down postures where upright `TILT_FALL_CUTOFF` must relax.
pub const SKILL_ID_CRAWL: u16 = 12;
pub const SKILL_ID_MILITARY_CRAWL: u16 = 16;
pub const SKILL_ID_LYING_TO_CRAWL: u16 = 21;

/// Returns the default nominal target height (m) matching `train_mjx_locomotion.py` presets.
#[inline]
pub const fn default_skill_target_height_m(skill_id: u16) -> f32 {
    match skill_id {
        SKILL_ID_CRAWL | SKILL_ID_LYING_TO_CRAWL => 0.13_f32,
        SKILL_ID_MILITARY_CRAWL => 0.072_f32,
        10 => 0.215_f32, // walk_rough
        11 => 0.165_f32, // crouch
        13 => 0.220_f32, // jog
        14 => 0.222_f32, // run
        15 => 0.172_f32, // fight
        17 => 0.210_f32, // walk_slippery
        18 => 0.120_f32, // sit
        19 => 0.155_f32, // squat_hold
        20 => 0.220_f32, // stairs_blind
        _ => 0.210_f32,
    }
}

/// Stateful onboard skill policy runtime supporting smooth cross-fade blending,
/// decimated inference, GRU hidden state, and non-finite output protection.
#[derive(Clone, Debug)]
pub struct SkillRuntime {
    active_slot: u8,
    target_slot: u8,
    blend_progress: f32,
    blend_duration_sec: f32,
    prev_out: [f32; MAX_SKILL_ACT_DIM],
    curr_out: [f32; MAX_SKILL_ACT_DIM],
    gru_hidden: [f32; MAX_SKILL_GRU_HIDDEN_DIM],
    obs_hist: [[f32; SKILL_LOCO_FRAME_DIM]; MAX_SKILL_HISTORY_LEN],
    obs_hist_primed: bool,
    last_action: [f32; MAX_SKILL_ACT_DIM],
    active_skill_id: u16,
    decim_counter: u8,
    fault_code: SkillFaultCode,
    last_inference_us: u16,
    slot_mask: u8,
}

impl Default for SkillRuntime {
    fn default() -> Self {
        Self::new()
    }
}

impl SkillRuntime {
    /// Creates a new runtime defaulting to [`SKILL_SLOT_BASELINE`].
    pub const fn new() -> Self {
        Self {
            active_slot: SKILL_SLOT_BASELINE,
            target_slot: SKILL_SLOT_BASELINE,
            blend_progress: 0.0_f32,
            blend_duration_sec: 0.0_f32,
            prev_out: [0.0_f32; MAX_SKILL_ACT_DIM],
            curr_out: [0.0_f32; MAX_SKILL_ACT_DIM],
            gru_hidden: [0.0_f32; MAX_SKILL_GRU_HIDDEN_DIM],
            obs_hist: [[0.0_f32; SKILL_LOCO_FRAME_DIM]; MAX_SKILL_HISTORY_LEN],
            obs_hist_primed: false,
            last_action: [0.0_f32; MAX_SKILL_ACT_DIM],
            active_skill_id: 0,
            decim_counter: 0,
            fault_code: SkillFaultCode::None,
            last_inference_us: 0,
            slot_mask: 0,
        }
    }

    /// Resets the runtime to [`SKILL_SLOT_BASELINE`] and clears all buffers.
    pub fn reset(&mut self) {
        self.active_slot = SKILL_SLOT_BASELINE;
        self.target_slot = SKILL_SLOT_BASELINE;
        self.blend_progress = 0.0_f32;
        self.blend_duration_sec = 0.0_f32;
        self.prev_out = [0.0_f32; MAX_SKILL_ACT_DIM];
        self.curr_out = [0.0_f32; MAX_SKILL_ACT_DIM];
        self.gru_hidden = [0.0_f32; MAX_SKILL_GRU_HIDDEN_DIM];
        self.obs_hist = [[0.0_f32; SKILL_LOCO_FRAME_DIM]; MAX_SKILL_HISTORY_LEN];
        self.obs_hist_primed = false;
        self.last_action = [0.0_f32; MAX_SKILL_ACT_DIM];
        self.active_skill_id = 0;
        self.decim_counter = 0;
        self.fault_code = SkillFaultCode::None;
        self.last_inference_us = 0;
    }

    #[inline]
    pub const fn active_slot(&self) -> u8 {
        self.active_slot
    }

    #[inline]
    pub const fn target_slot(&self) -> u8 {
        self.target_slot
    }

    #[inline]
    pub const fn blend_progress(&self) -> f32 {
        self.blend_progress
    }

    #[inline]
    pub const fn fault_code(&self) -> SkillFaultCode {
        self.fault_code
    }

    #[inline]
    pub const fn slot_mask(&self) -> u8 {
        self.slot_mask
    }

    #[inline]
    pub const fn last_inference_us(&self) -> u16 {
        self.last_inference_us
    }

    #[inline]
    pub fn set_slot_mask(&mut self, mask: u8) {
        self.slot_mask = mask;
    }

    #[inline]
    pub fn set_fault_code(&mut self, code: SkillFaultCode) {
        self.fault_code = code;
    }

    #[inline]
    pub fn set_last_inference_us(&mut self, us: u16) {
        self.last_inference_us = us;
    }

    #[inline]
    pub const fn active_skill_id(&self) -> u16 {
        self.active_skill_id
    }

    #[inline]
    pub fn set_active_skill_id(&mut self, skill_id: u16) {
        self.active_skill_id = skill_id;
    }

    /// True when the active or targeted skill is an intentional prone/belly-down posture
    /// (`crawl` / `military_crawl`), relaxing upright `TILT_FALL_CUTOFF`.
    #[inline]
    pub const fn is_prone_skill(&self) -> bool {
        (self.active_slot != SKILL_SLOT_BASELINE || self.target_slot != SKILL_SLOT_BASELINE)
            && matches!(
                self.active_skill_id,
                SKILL_ID_CRAWL | SKILL_ID_MILITARY_CRAWL | SKILL_ID_LYING_TO_CRAWL
            )
    }

    #[inline]
    pub const fn last_action(&self) -> &[f32; MAX_SKILL_ACT_DIM] {
        &self.last_action
    }

    #[inline]
    pub fn set_last_action(&mut self, action: &[f32]) {
        let n = action.len().min(MAX_SKILL_ACT_DIM);
        self.last_action = [0.0_f32; MAX_SKILL_ACT_DIM];
        for k in 0..n {
            self.last_action[k] = if action[k].is_finite() {
                action[k].clamp(-1.0_f32, 1.0_f32)
            } else {
                0.0_f32
            };
        }
    }

    /// Pushes one single-frame observation into the fixed-capacity ring buffer and flattens
    /// the last `history_len` frames row-major into `out` (matching `train_mjx_locomotion.py`).
    ///
    /// On the first call after reset or skill switch, tiles `frame` across all rows so there
    /// is no artificial zero-step spike.
    pub fn push_obs_frame_and_flatten(
        &mut self,
        frame: &[f32],
        history_len: usize,
        out: &mut [f32],
    ) {
        let h = history_len.clamp(1, MAX_SKILL_HISTORY_LEN);
        let f = frame.len().min(SKILL_LOCO_FRAME_DIM);
        if !self.obs_hist_primed {
            for r in 0..h {
                self.obs_hist[r][..f].copy_from_slice(&frame[..f]);
            }
            self.obs_hist_primed = true;
        } else {
            for r in 0..(h - 1) {
                self.obs_hist[r] = self.obs_hist[r + 1];
            }
            self.obs_hist[h - 1][..f].copy_from_slice(&frame[..f]);
        }
        let mut idx = 0;
        for r in 0..h {
            for c in 0..f {
                if idx < out.len() {
                    out[idx] = self.obs_hist[r][c];
                    idx += 1;
                }
            }
        }
    }

    /// Captures the current blended output into `prev_out`.
    fn snapshot_current_output(&mut self) {
        let a = self.blend_progress.clamp(0.0_f32, 1.0_f32);
        for k in 0..MAX_SKILL_ACT_DIM {
            self.prev_out[k] = self.prev_out[k] + (self.curr_out[k] - self.prev_out[k]) * a;
        }
    }

    /// Requests a transition to `slot` over `blend_ms` milliseconds.
    ///
    /// Passing [`SKILL_SLOT_BASELINE`] smoothly cross-fades back to the compiled-in
    /// baseline controller. Resets GRU hidden state and decimation counter on every
    /// accepted transition.
    pub fn select_skill(&mut self, slot: u8, blend_ms: u16, slot_valid: bool) {
        if slot == SKILL_SLOT_BASELINE {
            self.fault_code = SkillFaultCode::None;
            self.gru_hidden = [0.0_f32; MAX_SKILL_GRU_HIDDEN_DIM];
            self.decim_counter = 0;
            if blend_ms == 0 || self.active_slot == SKILL_SLOT_BASELINE && self.target_slot == SKILL_SLOT_BASELINE {
                self.active_slot = SKILL_SLOT_BASELINE;
                self.target_slot = SKILL_SLOT_BASELINE;
                self.active_skill_id = 0;
                self.obs_hist_primed = false;
                self.last_action = [0.0_f32; MAX_SKILL_ACT_DIM];
                self.blend_duration_sec = 0.0_f32;
                self.blend_progress = 0.0_f32;
                self.prev_out = [0.0_f32; MAX_SKILL_ACT_DIM];
                self.curr_out = [0.0_f32; MAX_SKILL_ACT_DIM];
            } else {
                self.snapshot_current_output();
                self.curr_out = [0.0_f32; MAX_SKILL_ACT_DIM];
                self.target_slot = SKILL_SLOT_BASELINE;
                self.blend_duration_sec = (blend_ms as f32) * 0.001_f32;
                self.blend_progress = 0.0_f32;
            }
            return;
        }

        if (slot as usize) >= MAX_SKILL_SLOTS || !slot_valid {
            self.fault_code = SkillFaultCode::SlotEmpty;
            return;
        }

        self.fault_code = SkillFaultCode::None;
        self.snapshot_current_output();
        self.gru_hidden = [0.0_f32; MAX_SKILL_GRU_HIDDEN_DIM];
        self.obs_hist_primed = false;
        self.last_action = [0.0_f32; MAX_SKILL_ACT_DIM];
        self.decim_counter = 0;
        self.target_slot = slot;
        self.blend_duration_sec = (blend_ms as f32) * 0.001_f32;
        if blend_ms == 0 {
            self.active_slot = slot;
            self.blend_progress = 1.0_f32;
        } else {
            self.blend_progress = 0.0_f32;
        }
    }

    /// Reverts immediately to baseline with the given fault code and zeroes output.
    fn revert_with_fault(&mut self, fault: SkillFaultCode, out: &mut [f32]) {
        self.fault_code = fault;
        self.active_slot = SKILL_SLOT_BASELINE;
        self.target_slot = SKILL_SLOT_BASELINE;
        self.blend_progress = 0.0_f32;
        self.blend_duration_sec = 0.0_f32;
        self.prev_out = [0.0_f32; MAX_SKILL_ACT_DIM];
        self.curr_out = [0.0_f32; MAX_SKILL_ACT_DIM];
        self.gru_hidden = [0.0_f32; MAX_SKILL_GRU_HIDDEN_DIM];
        self.decim_counter = 0;
        out.fill(0.0_f32);
    }

    /// Steps the active skill policy and writes cross-faded actions into `out`.
    ///
    /// If any inference output is non-finite (`NaN`/`Inf`), immediately sets
    /// [`SkillFaultCode::NonFiniteOutput`], reverts to [`SKILL_SLOT_BASELINE`],
    /// zeroes `out`, and returns `Err(SkillFaultCode::NonFiniteOutput)`.
    pub fn step_active(
        &mut self,
        slot_view: Option<&SkillSlotView<'_>>,
        obs: &[f32],
        dt_sec: f32,
        out: &mut [f32],
    ) -> Result<SkillMode, SkillFaultCode> {
        let dt = if dt_sec.is_finite() && dt_sec > 0.0_f32 {
            dt_sec
        } else {
            0.0_f32
        };

        // Transitioning back to baseline: cross-fade `prev_out` -> 0.
        if self.target_slot == SKILL_SLOT_BASELINE {
            if self.active_slot == SKILL_SLOT_BASELINE {
                out.fill(0.0_f32);
                return Ok(SkillMode::ResidualOnUvc);
            }
            if self.blend_duration_sec > 0.0_f32 {
                self.blend_progress =
                    (self.blend_progress + dt / self.blend_duration_sec).clamp(0.0_f32, 1.0_f32);
            } else {
                self.blend_progress = 1.0_f32;
            }
            let a = self.blend_progress;
            let n = out.len().min(MAX_SKILL_ACT_DIM);
            for k in 0..n {
                out[k] = self.prev_out[k] * (1.0_f32 - a);
            }
            if n < out.len() {
                out[n..].fill(0.0_f32);
            }
            if self.blend_progress >= 1.0_f32 {
                self.active_slot = SKILL_SLOT_BASELINE;
                self.blend_progress = 0.0_f32;
                self.blend_duration_sec = 0.0_f32;
                self.prev_out = [0.0_f32; MAX_SKILL_ACT_DIM];
                self.curr_out = [0.0_f32; MAX_SKILL_ACT_DIM];
            }
            return Ok(SkillMode::ResidualOnUvc);
        }

        let Some(view) = slot_view else {
            self.revert_with_fault(SkillFaultCode::SlotEmpty, out);
            return Err(SkillFaultCode::SlotEmpty);
        };

        let header = &view.header;
        let act_dim = header.act_dim as usize;
        if act_dim > MAX_SKILL_ACT_DIM || out.len() < act_dim {
            self.revert_with_fault(SkillFaultCode::DimOverflow, out);
            return Err(SkillFaultCode::DimOverflow);
        }

        // Run inference on decimation boundary.
        if self.decim_counter == 0 {
            let mut tmp = [0.0_f32; MAX_SKILL_ACT_DIM];
            let res = match header.arch {
                SkillArch::MlpF32 => step_mlp_f32(header, view.payload, obs, &mut tmp[..act_dim]),
                SkillArch::GruMlpF32 => step_gru_mlp_f32(
                    header,
                    view.payload,
                    obs,
                    &mut self.gru_hidden,
                    &mut tmp[..act_dim],
                ),
                SkillArch::MlpI8Quantized => Err(SkillFaultCode::UnsupportedArch),
            };
            if let Err(err) = res {
                self.revert_with_fault(err, out);
                return Err(err);
            }
            for k in 0..act_dim {
                if !tmp[k].is_finite() {
                    self.revert_with_fault(SkillFaultCode::NonFiniteOutput, out);
                    return Err(SkillFaultCode::NonFiniteOutput);
                }
                self.curr_out[k] = tmp[k];
            }
            if act_dim < MAX_SKILL_ACT_DIM {
                self.curr_out[act_dim..].fill(0.0_f32);
            }
        }

        let decim = header.decimation_ticks.max(1);
        self.decim_counter = (self.decim_counter + 1) % decim;

        // Advance cross-fade progress.
        if self.blend_duration_sec > 0.0_f32 {
            self.blend_progress =
                (self.blend_progress + dt / self.blend_duration_sec).clamp(0.0_f32, 1.0_f32);
        } else {
            self.blend_progress = 1.0_f32;
        }
        let a = self.blend_progress;
        for k in 0..act_dim {
            let y = self.prev_out[k] + (self.curr_out[k] - self.prev_out[k]) * a;
            if !y.is_finite() {
                self.revert_with_fault(SkillFaultCode::NonFiniteOutput, out);
                return Err(SkillFaultCode::NonFiniteOutput);
            }
            out[k] = y;
        }
        if act_dim < out.len() {
            out[act_dim..].fill(0.0_f32);
        }

        if self.blend_progress >= 1.0_f32 {
            self.active_slot = self.target_slot;
        }

        Ok(header.mode)
    }

    /// Returns a snapshot of the runtime telemetry for `McuToHost`.
    pub fn telemetry(&self) -> SkillTelemetry {
        let pct = (self.blend_progress.clamp(0.0_f32, 1.0_f32) * 100.0_f32) as u8;
        SkillTelemetry {
            active_slot: self.active_slot,
            target_slot: self.target_slot,
            blend_progress_pct: pct,
            fault_code: self.fault_code,
            slot_mask: self.slot_mask,
            last_inference_us: self.last_inference_us,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rk_proto::{SKILL_MAGIC, SKILL_SCHEMA_VERSION, crc32_header_and_payload};

    fn pack_blob(header: SkillHeader, floats: &[f32]) -> Vec<u8> {
        let mut payload = Vec::with_capacity(floats.len() * 4);
        for &v in floats {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        let mut hdr = header;
        hdr.magic = SKILL_MAGIC;
        hdr.schema_version = SKILL_SCHEMA_VERSION;
        hdr.payload_len_bytes = payload.len() as u32;
        hdr.crc32 = 0;

        let mut hdr_bytes = [0u8; SKILL_HEADER_BYTES];
        hdr.encode(&mut hdr_bytes);
        let crc = crc32_header_and_payload(&hdr_bytes, &payload);
        hdr_bytes[28..32].copy_from_slice(&crc.to_le_bytes());

        let mut blob = Vec::with_capacity(SKILL_HEADER_BYTES + payload.len());
        blob.extend_from_slice(&hdr_bytes);
        blob.extend_from_slice(&payload);
        blob
    }

    fn make_mlp_blob(
        obs_dim: usize,
        hidden_dim: usize,
        act_dim: usize,
        fill_fn: impl Fn(usize) -> f32,
    ) -> Vec<u8> {
        let total = 2 * obs_dim
            + hidden_dim * obs_dim
            + hidden_dim
            + hidden_dim * hidden_dim
            + hidden_dim
            + act_dim * hidden_dim
            + act_dim;
        let floats: Vec<f32> = (0..total).map(fill_fn).collect();
        let header = SkillHeader {
            skill_id: 7,
            mode: SkillMode::ResidualOnUvc,
            arch: SkillArch::MlpF32,
            obs_dim: obs_dim as u16,
            history_len: 1,
            hidden_dim: hidden_dim as u16,
            act_dim: act_dim as u16,
            decimation_ticks: 1,
            max_action_rad: 0.35,
            name: SkillHeader::name_from_str("test_mlp"),
            ..Default::default()
        };
        pack_blob(header, &floats)
    }

    fn make_gru_blob(
        obs_dim: usize,
        h_dim: usize,
        act_dim: usize,
        fill_fn: impl Fn(usize) -> f32,
    ) -> Vec<u8> {
        let per_gate = h_dim * obs_dim + h_dim + h_dim * h_dim + h_dim;
        let total = 2 * obs_dim + 3 * per_gate + act_dim * h_dim + act_dim;
        let floats: Vec<f32> = (0..total).map(fill_fn).collect();
        let header = SkillHeader {
            skill_id: 8,
            mode: SkillMode::DirectPdTarget,
            arch: SkillArch::GruMlpF32,
            obs_dim: obs_dim as u16,
            history_len: 1,
            hidden_dim: h_dim as u16,
            act_dim: act_dim as u16,
            decimation_ticks: 1,
            max_action_rad: 0.5,
            name: SkillHeader::name_from_str("test_gru"),
            ..Default::default()
        };
        pack_blob(header, &floats)
    }

    #[test]
    fn mlp_f32_eval_matches_reference() {
        // 2 -> 2 -> 2 -> 1 MLP with known values.
        let obs_dim = 2;
        let h_dim = 2;
        let act_dim = 1;
        let floats: Vec<f32> = vec![
            // obs_mean, obs_inv_std
            0.0, 0.0, 1.0, 1.0, // w0 (2x2), b0 (2)
            0.5, -0.25, 0.1, 0.4, 0.05, -0.1, // w1 (2x2), b1 (2)
            0.3, 0.2, -0.4, 0.6, 0.0, 0.1, // w2 (1x2), b2 (1)
            0.7, -0.5, 0.2,
        ];
        let header = SkillHeader {
            skill_id: 1,
            mode: SkillMode::ResidualOnUvc,
            arch: SkillArch::MlpF32,
            obs_dim: obs_dim as u16,
            history_len: 1,
            hidden_dim: h_dim as u16,
            act_dim: act_dim as u16,
            decimation_ticks: 1,
            max_action_rad: 0.35,
            ..Default::default()
        };
        let blob = pack_blob(header, &floats);
        let obs = [1.0_f32, -2.0_f32];
        let mut out = [0.0_f32; 1];
        let h = eval_blob_once(&blob, &obs, None, &mut out).expect("valid mlp eval");
        assert_eq!(h.skill_id, 1);

        // Manual reference:
        let h0_0 = tanhf(0.5 * 1.0 + (-0.25) * (-2.0) + 0.05);
        let h0_1 = tanhf(0.1 * 1.0 + 0.4 * (-2.0) + (-0.1));
        let h1_0 = tanhf(0.3 * h0_0 + 0.2 * h0_1);
        let h1_1 = tanhf((-0.4) * h0_0 + 0.6 * h0_1 + 0.1);
        let expected = tanhf(0.7 * h1_0 + (-0.5) * h1_1 + 0.2);
        assert!((out[0] - expected).abs() < 1e-6);
    }

    #[test]
    fn gru_mlp_f32_updates_hidden_state() {
        let obs_dim = 2;
        let h_dim = 2;
        let act_dim = 1;
        // Build deterministic weights where GRU clearly depends on history.
        let blob = make_gru_blob(obs_dim, h_dim, act_dim, |i| {
            if i < obs_dim {
                0.0 // mean
            } else if i < 2 * obs_dim {
                1.0 // inv_std
            } else {
                0.25 * libm::sinf((i as f32) * 0.7)
            }
        });
        let obs = [0.8_f32, -0.4_f32];
        let mut state = [0.0_f32; 2];
        let mut out1 = [0.0_f32; 1];
        let mut out2 = [0.0_f32; 1];

        let h = eval_blob_once(&blob, &obs, Some(&mut state), &mut out1).expect("gru step 1");
        assert_eq!(h.arch, SkillArch::GruMlpF32);
        assert!(state.iter().any(|&v| v.abs() > 1e-4));

        eval_blob_once(&blob, &obs, Some(&mut state), &mut out2).expect("gru step 2");
        assert!((out2[0] - out1[0]).abs() > 1e-4, "GRU output should evolve with state");
        assert!(out2[0].is_finite() && out2[0].abs() <= 1.0);
    }

    #[test]
    fn validation_rejects_bad_crc_dims_length_and_arch() {
        // Valid baseline MLP blob
        let blob = make_mlp_blob(4, 4, 2, |_| 0.01);
        assert!(SkillSlotView::from_blob(&blob).is_ok());

        // Bad CRC
        let mut bad_crc = blob.clone();
        bad_crc[SKILL_HEADER_BYTES] ^= 0x01;
        assert_eq!(SkillSlotView::from_blob(&bad_crc), Err(SkillFaultCode::BadCrc));

        // Exact payload_len_bytes mismatch (extra 4 bytes with recomputed CRC)
        let extra_floats = vec![0.0_f32; (2 * 4 + 4 * 4 + 4 + 4 * 4 + 4 + 2 * 4 + 2) + 1];
        let bad_len_hdr = SkillHeader {
            arch: SkillArch::MlpF32,
            obs_dim: 4,
            hidden_dim: 4,
            act_dim: 2,
            decimation_ticks: 1,
            max_action_rad: 0.2,
            ..Default::default()
        };
        let bad_len_blob = pack_blob(bad_len_hdr, &extra_floats);
        assert_eq!(
            SkillSlotView::from_blob(&bad_len_blob),
            Err(SkillFaultCode::InvalidHeader)
        );

        // Dim overflow (obs_dim > MAX_SKILL_OBS_DIM)
        let dim_hdr = SkillHeader {
            arch: SkillArch::MlpF32,
            obs_dim: (MAX_SKILL_OBS_DIM + 1) as u16,
            hidden_dim: 4,
            act_dim: 2,
            decimation_ticks: 1,
            max_action_rad: 0.2,
            ..Default::default()
        };
        let dim_blob = pack_blob(dim_hdr, &[]);
        assert_eq!(
            SkillSlotView::from_blob(&dim_blob),
            Err(SkillFaultCode::DimOverflow)
        );

        // Unsupported arch (MlpI8Quantized)
        let i8_hdr = SkillHeader {
            arch: SkillArch::MlpI8Quantized,
            obs_dim: 4,
            hidden_dim: 4,
            act_dim: 2,
            decimation_ticks: 1,
            max_action_rad: 0.2,
            ..Default::default()
        };
        let i8_blob = pack_blob(i8_hdr, &[]);
        assert_eq!(
            SkillSlotView::from_blob(&i8_blob),
            Err(SkillFaultCode::UnsupportedArch)
        );
    }

    #[test]
    fn non_finite_output_reverts_to_baseline() {
        let obs_dim = 2;
        let h_dim = 2;
        let act_dim = 2;
        let total = 2 * obs_dim + h_dim * obs_dim + h_dim + h_dim * h_dim + h_dim + act_dim * h_dim + act_dim;
        let mut floats = vec![0.0_f32; total];
        // Set inv_std to 1.0
        floats[2] = 1.0;
        floats[3] = 1.0;
        // Inject NaN into final bias b2[0] (note: tanh(NaN) == NaN)
        floats[total - 2] = f32::NAN;

        let hdr = SkillHeader {
            arch: SkillArch::MlpF32,
            obs_dim: obs_dim as u16,
            hidden_dim: h_dim as u16,
            act_dim: act_dim as u16,
            decimation_ticks: 1,
            max_action_rad: 0.35,
            ..Default::default()
        };
        let blob = pack_blob(hdr, &floats);
        let view = SkillSlotView::from_blob(&blob).expect("valid crc even with nan weight");

        let mut rt = SkillRuntime::new();
        rt.set_slot_mask(0b0001);
        rt.select_skill(0, 0, true);

        let obs = [0.5_f32, -0.5_f32];
        let mut out = [1.0_f32; 2];
        let res = rt.step_active(Some(&view), &obs, 0.005, &mut out);
        assert_eq!(res, Err(SkillFaultCode::NonFiniteOutput));
        assert_eq!(rt.active_slot(), SKILL_SLOT_BASELINE);
        assert_eq!(rt.target_slot(), SKILL_SLOT_BASELINE);
        assert_eq!(rt.fault_code(), SkillFaultCode::NonFiniteOutput);
        assert_eq!(out, [0.0_f32; 2]);
    }

    #[test]
    fn smooth_cross_fade_blending_interpolates_linearly() {
        // MLP whose output is saturated to tanh(10.0) ~= +1.0
        let obs_dim = 2;
        let h_dim = 2;
        let act_dim = 2;
        let total = 2 * obs_dim + h_dim * obs_dim + h_dim + h_dim * h_dim + h_dim + act_dim * h_dim + act_dim;
        let mut floats = vec![0.0_f32; total];
        floats[2] = 1.0;
        floats[3] = 1.0;
        floats[total - 2] = 10.0;
        floats[total - 1] = 10.0;

        let hdr = SkillHeader {
            arch: SkillArch::MlpF32,
            obs_dim: obs_dim as u16,
            hidden_dim: h_dim as u16,
            act_dim: act_dim as u16,
            decimation_ticks: 1,
            max_action_rad: 0.35,
            ..Default::default()
        };
        let blob = pack_blob(hdr, &floats);
        let view = SkillSlotView::from_blob(&blob).expect("valid view");

        let mut rt = SkillRuntime::new();
        rt.set_slot_mask(0b0001);
        rt.select_skill(0, 100, true); // 100 ms cross-fade
        assert_eq!(rt.active_slot(), SKILL_SLOT_BASELINE);
        assert_eq!(rt.target_slot(), 0);

        let obs = [0.0_f32; 2];
        let mut out = [0.0_f32; 2];

        // Halfway (50 ms)
        rt.step_active(Some(&view), &obs, 0.050, &mut out)
            .expect("blend 50%");
        assert!((out[0] - 0.5).abs() < 1e-3, "got {}", out[0]);
        assert_eq!(rt.telemetry().blend_progress_pct, 50);

        // Complete (100 ms)
        rt.step_active(Some(&view), &obs, 0.050, &mut out)
            .expect("blend 100%");
        assert!((out[0] - 1.0).abs() < 1e-3, "got {}", out[0]);
        assert_eq!(rt.active_slot(), 0);
        assert_eq!(rt.telemetry().blend_progress_pct, 100);

        // Fade back to baseline over 100 ms
        rt.select_skill(SKILL_SLOT_BASELINE, 100, true);
        rt.step_active(None, &obs, 0.050, &mut out)
            .expect("fade out 50%");
        assert!((out[0] - 0.5).abs() < 1e-3, "got {}", out[0]);
        rt.step_active(None, &obs, 0.050, &mut out)
            .expect("fade out 100%");
        assert_eq!(out, [0.0_f32; 2]);
        assert_eq!(rt.active_slot(), SKILL_SLOT_BASELINE);
    }
}
