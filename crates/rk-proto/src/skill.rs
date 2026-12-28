//! `.rkskill` v1 binary header/codec and skill telemetry wire types (`#![no_std]`, zero heap).
//!
//! # Binary Layout (`SKILL_HEADER_BYTES = 56`, all multi-byte integers little-endian)
//!
//! Python `struct` format string: `<4sHHBBHHHHBBfII24s`
//!
//! | Offset | Size | Type        | Field              | Notes                                                 |
//! |--------|------|-------------|--------------------|-------------------------------------------------------|
//! | 0..4   | 4    | `[u8; 4]`   | `magic`            | Fixed `b"RKSK"`                                       |
//! | 4..6   | 2    | `u16` LE    | `schema_version`   | Must equal `SKILL_SCHEMA_VERSION` (`1`)               |
//! | 6..8   | 2    | `u16` LE    | `skill_id`         | Opaque skill identifier                               |
//! | 8..9   | 1    | `u8`        | `mode`             | `SkillMode` (`0 = ResidualOnUvc`, `1 = DirectPdTarget`) |
//! | 9..10  | 1    | `u8`        | `arch`             | `SkillArch` (`0 = MlpF32`, `1 = GruMlpF32`, `2 = MlpI8Quantized`) |
//! | 10..12 | 2    | `u16` LE    | `obs_dim`          | Observation vector width                              |
//! | 12..14 | 2    | `u16` LE    | `history_len`      | Observation history stack length                      |
//! | 14..16 | 2    | `u16` LE    | `hidden_dim`       | Hidden layer width                                    |
//! | 16..18 | 2    | `u16` LE    | `act_dim`          | Action vector width                                   |
//! | 18..19 | 1    | `u8`        | `decimation_ticks` | Control ticks per policy inference                    |
//! | 19..20 | 1    | `u8`        | `reserved`         | Alignment padding; encoded as `0`                     |
//! | 20..24 | 4    | `f32` LE    | `max_action_rad`   | Output action clamp in radians (must be finite & >=0) |
//! | 24..28 | 4    | `u32` LE    | `payload_len_bytes`| Byte length of weight payload following header        |
//! | 28..32 | 4    | `u32` LE    | `crc32`            | IEEE 802.3 CRC-32 over header `[0..56]` with `[28..32]` zeroed, then payload |
//! | 32..56 | 24   | `[u8; 24]`  | `name`             | UTF-8 skill name, zero-padded                         |
//!
//! # CRC-32 Rule
//!
//! Compute IEEE 802.3 CRC-32 (`0xEDB8_8320`, init `0xFFFF_FFFF`, xorout `0xFFFF_FFFF`) over:
//! 1. Header bytes `0..28`
//! 2. Four zero bytes `[0, 0, 0, 0]` (replacing the `crc32` field at `28..32`)
//! 3. Header bytes `32..56` (`name`)
//! 4. Payload bytes `56..56 + payload_len_bytes`

use serde::{Deserialize, Serialize};

/// Magic tag identifying a `.rkskill` binary blob.
pub const SKILL_MAGIC: [u8; 4] = *b"RKSK";

/// Current `.rkskill` header schema version.
pub const SKILL_SCHEMA_VERSION: u16 = 1;

/// Fixed little-endian serialized size of [`SkillHeader`] in bytes.
///
/// Matches Python `struct.calcsize("<4sHHBBHHHHBBfII24s") == 56`.
pub const SKILL_HEADER_BYTES: usize = 56;

/// Maximum UTF-8 byte length of [`SkillHeader::name`].
pub const SKILL_NAME_MAX_BYTES: usize = 24;

/// Maximum payload bytes carried in a single `ConfigCmd::SkillUploadChunk`.
pub const SKILL_UPLOAD_CHUNK_BYTES: usize = 256;

/// Sentinel slot index representing the compiled-in baseline UVC controller.
pub const SKILL_SLOT_BASELINE: u8 = 255;

/// Number of onboard skill flash slots (`0..MAX_SKILL_SLOTS`).
pub const MAX_SKILL_SLOTS: usize = 8;

/// Byte offset of the `crc32` field within the serialized [`SkillHeader`].
const CRC_OFFSET: usize = 28;

/// Pure `#![no_std]` IEEE 802.3 CRC-32 helper (reuses [`crate::crc32`]).
#[inline]
pub const fn crc32_ieee(data: &[u8]) -> u32 {
    crate::crc32(data)
}

#[inline]
const fn crc32_update(mut crc: u32, bytes: &[u8]) -> u32 {
    let mut i = 0usize;
    while i < bytes.len() {
        crc ^= bytes[i] as u32;
        let mut bit = 0;
        while bit < 8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320_u32 & mask);
            bit += 1;
        }
        i += 1;
    }
    crc
}

/// Computes the `.rkskill` IEEE 802.3 CRC-32 over `header` (with bytes `28..32` zeroed)
/// followed immediately by `payload`, without heap allocation or copying.
pub const fn crc32_header_and_payload(
    header: &[u8; SKILL_HEADER_BYTES],
    payload: &[u8],
) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    let mut i = 0usize;
    while i < CRC_OFFSET {
        crc ^= header[i] as u32;
        let mut bit = 0;
        while bit < 8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320_u32 & mask);
            bit += 1;
        }
        i += 1;
    }
    // Treat header bytes [28..32] (the crc32 field itself) as zero.
    crc = crc32_update(crc, &[0u8; 4]);
    i = CRC_OFFSET + 4;
    while i < SKILL_HEADER_BYTES {
        crc ^= header[i] as u32;
        let mut bit = 0;
        while bit < 8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320_u32 & mask);
            bit += 1;
        }
        i += 1;
    }
    crc = crc32_update(crc, payload);
    !crc
}

/// Control mode specifying how a skill's output vector is applied.
#[repr(u8)]
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum SkillMode {
    /// Additive residual offsets layered onto the baseline UVC controller.
    #[default]
    ResidualOnUvc = 0,
    /// Direct joint PD target positions replacing the baseline generator.
    DirectPdTarget = 1,
}

impl SkillMode {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::ResidualOnUvc),
            1 => Some(Self::DirectPdTarget),
            _ => None,
        }
    }
}

/// Neural network architecture encoded in a `.rkskill` payload.
#[repr(u8)]
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum SkillArch {
    /// Feed-forward MLP with `f32` weights.
    #[default]
    MlpF32 = 0,
    /// GRU encoder followed by MLP head with `f32` weights.
    GruMlpF32 = 1,
    /// Feed-forward MLP with quantized `i8` weights.
    MlpI8Quantized = 2,
}

impl SkillArch {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::MlpF32),
            1 => Some(Self::GruMlpF32),
            2 => Some(Self::MlpI8Quantized),
            _ => None,
        }
    }
}

/// Fault status reported by the onboard skill runtime and uploader.
#[repr(u8)]
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum SkillFaultCode {
    #[default]
    None = 0,
    InvalidHeader = 1,
    BadCrc = 2,
    UnsupportedArch = 3,
    DimOverflow = 4,
    NonFiniteOutput = 5,
    SlotEmpty = 6,
    UploadRejectedDriveMode = 7,
    FlashIoError = 8,
}

impl SkillFaultCode {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::None),
            1 => Some(Self::InvalidHeader),
            2 => Some(Self::BadCrc),
            3 => Some(Self::UnsupportedArch),
            4 => Some(Self::DimOverflow),
            5 => Some(Self::NonFiniteOutput),
            6 => Some(Self::SlotEmpty),
            7 => Some(Self::UploadRejectedDriveMode),
            8 => Some(Self::FlashIoError),
            _ => None,
        }
    }
}

/// Fixed-size binary header at the start of every `.rkskill` v1 blob.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SkillHeader {
    pub magic: [u8; 4],
    pub schema_version: u16,
    pub skill_id: u16,
    pub mode: SkillMode,
    pub arch: SkillArch,
    pub obs_dim: u16,
    pub history_len: u16,
    pub hidden_dim: u16,
    pub act_dim: u16,
    pub decimation_ticks: u8,
    pub max_action_rad: f32,
    pub payload_len_bytes: u32,
    pub crc32: u32,
    pub name: [u8; SKILL_NAME_MAX_BYTES],
}

impl Default for SkillHeader {
    fn default() -> Self {
        Self {
            magic: SKILL_MAGIC,
            schema_version: SKILL_SCHEMA_VERSION,
            skill_id: 0,
            mode: SkillMode::ResidualOnUvc,
            arch: SkillArch::MlpF32,
            obs_dim: 0,
            history_len: 1,
            hidden_dim: 0,
            act_dim: 0,
            decimation_ticks: 1,
            max_action_rad: 0.0,
            payload_len_bytes: 0,
            crc32: 0,
            name: [0u8; SKILL_NAME_MAX_BYTES],
        }
    }
}

impl SkillHeader {
    /// Encodes this header into exactly [`SKILL_HEADER_BYTES`] (56) little-endian bytes.
    pub fn encode(&self, out: &mut [u8; SKILL_HEADER_BYTES]) {
        out[0..4].copy_from_slice(&self.magic);
        out[4..6].copy_from_slice(&self.schema_version.to_le_bytes());
        out[6..8].copy_from_slice(&self.skill_id.to_le_bytes());
        out[8] = self.mode as u8;
        out[9] = self.arch as u8;
        out[10..12].copy_from_slice(&self.obs_dim.to_le_bytes());
        out[12..14].copy_from_slice(&self.history_len.to_le_bytes());
        out[14..16].copy_from_slice(&self.hidden_dim.to_le_bytes());
        out[16..18].copy_from_slice(&self.act_dim.to_le_bytes());
        out[18] = self.decimation_ticks;
        out[19] = 0; // reserved alignment byte
        out[20..24].copy_from_slice(&self.max_action_rad.to_le_bytes());
        out[24..28].copy_from_slice(&self.payload_len_bytes.to_le_bytes());
        out[28..32].copy_from_slice(&self.crc32.to_le_bytes());
        out[32..56].copy_from_slice(&self.name);
    }

    /// Decodes a [`SkillHeader`] from the first [`SKILL_HEADER_BYTES`] (56) bytes of `bytes`.
    ///
    /// Returns `None` if `bytes` is shorter than [`SKILL_HEADER_BYTES`] or contains
    /// an unrecognized `mode` or `arch` discriminant.
    pub fn decode(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < SKILL_HEADER_BYTES {
            return None;
        }
        let magic = [bytes[0], bytes[1], bytes[2], bytes[3]];
        let schema_version = u16::from_le_bytes([bytes[4], bytes[5]]);
        let skill_id = u16::from_le_bytes([bytes[6], bytes[7]]);
        let mode = SkillMode::from_u8(bytes[8])?;
        let arch = SkillArch::from_u8(bytes[9])?;
        let obs_dim = u16::from_le_bytes([bytes[10], bytes[11]]);
        let history_len = u16::from_le_bytes([bytes[12], bytes[13]]);
        let hidden_dim = u16::from_le_bytes([bytes[14], bytes[15]]);
        let act_dim = u16::from_le_bytes([bytes[16], bytes[17]]);
        let decimation_ticks = bytes[18];
        let max_action_rad = f32::from_le_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]);
        let payload_len_bytes = u32::from_le_bytes([bytes[24], bytes[25], bytes[26], bytes[27]]);
        let crc32 = u32::from_le_bytes([bytes[28], bytes[29], bytes[30], bytes[31]]);
        let mut name = [0u8; SKILL_NAME_MAX_BYTES];
        name.copy_from_slice(&bytes[32..56]);

        Some(Self {
            magic,
            schema_version,
            skill_id,
            mode,
            arch,
            obs_dim,
            history_len,
            hidden_dim,
            act_dim,
            decimation_ticks,
            max_action_rad,
            payload_len_bytes,
            crc32,
            name,
        })
    }

    /// Validates a full `.rkskill` blob (header + payload) in zero heap memory.
    ///
    /// Checks header length, magic, schema version, valid mode/arch discriminants,
    /// finite non-negative `max_action_rad`, non-zero `decimation_ticks`, exact
    /// payload length, and IEEE 802.3 CRC-32 (computed with header bytes `28..32` zeroed).
    pub fn validate_blob(blob: &[u8]) -> Result<Self, SkillFaultCode> {
        if blob.len() < SKILL_HEADER_BYTES {
            return Err(SkillFaultCode::InvalidHeader);
        }
        let header_bytes: &[u8; SKILL_HEADER_BYTES] = blob[..SKILL_HEADER_BYTES]
            .try_into()
            .map_err(|_| SkillFaultCode::InvalidHeader)?;

        // Check magic & schema first so unknown arch/mode reports cleanly.
        if header_bytes[0..4] != SKILL_MAGIC {
            return Err(SkillFaultCode::InvalidHeader);
        }
        let schema_version = u16::from_le_bytes([header_bytes[4], header_bytes[5]]);
        if schema_version != SKILL_SCHEMA_VERSION {
            return Err(SkillFaultCode::InvalidHeader);
        }
        if SkillMode::from_u8(header_bytes[8]).is_none() {
            return Err(SkillFaultCode::InvalidHeader);
        }
        if SkillArch::from_u8(header_bytes[9]).is_none() {
            return Err(SkillFaultCode::UnsupportedArch);
        }

        let header = Self::decode(header_bytes).ok_or(SkillFaultCode::InvalidHeader)?;
        if header.decimation_ticks == 0 {
            return Err(SkillFaultCode::InvalidHeader);
        }
        if !header.max_action_rad.is_finite() || header.max_action_rad < 0.0 {
            return Err(SkillFaultCode::InvalidHeader);
        }

        let expected_total = SKILL_HEADER_BYTES
            .checked_add(header.payload_len_bytes as usize)
            .ok_or(SkillFaultCode::InvalidHeader)?;
        if blob.len() < expected_total {
            return Err(SkillFaultCode::InvalidHeader);
        }
        let payload = &blob[SKILL_HEADER_BYTES..expected_total];
        let computed = crc32_header_and_payload(header_bytes, payload);
        if computed != header.crc32 {
            return Err(SkillFaultCode::BadCrc);
        }

        Ok(header)
    }

    /// Returns the skill name as a UTF-8 slice truncated at the first NUL byte.
    pub fn name_str(&self) -> &str {
        let len = self
            .name
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(SKILL_NAME_MAX_BYTES);
        core::str::from_utf8(&self.name[..len]).unwrap_or("")
    }

    /// Helper to copy a UTF-8 name into a zero-padded fixed array.
    pub fn name_from_str(s: &str) -> [u8; SKILL_NAME_MAX_BYTES] {
        let mut out = [0u8; SKILL_NAME_MAX_BYTES];
        let bytes = s.as_bytes();
        let n = if bytes.len() < SKILL_NAME_MAX_BYTES {
            bytes.len()
        } else {
            SKILL_NAME_MAX_BYTES
        };
        out[..n].copy_from_slice(&bytes[..n]);
        out
    }
}

/// Live onboard skill runtime telemetry reported in [`crate::McuToHost`].
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub struct SkillTelemetry {
    /// Currently active skill slot (`0..8`) or [`SKILL_SLOT_BASELINE`] (`255`).
    pub active_slot: u8,
    /// Target skill slot during cross-fade blend (`0..8`) or [`SKILL_SLOT_BASELINE`] (`255`).
    pub target_slot: u8,
    /// Cross-fade blend progress in `0..=100`.
    pub blend_progress_pct: u8,
    /// Most recent skill runtime or upload fault code.
    pub fault_code: SkillFaultCode,
    /// Bitmask of valid occupied flash slots (`bit i = slot i`).
    pub slot_mask: u8,
    /// Last policy inference execution time in microseconds.
    pub last_inference_us: u16,
}

impl Default for SkillTelemetry {
    fn default() -> Self {
        Self {
            active_slot: SKILL_SLOT_BASELINE,
            target_slot: SKILL_SLOT_BASELINE,
            blend_progress_pct: 0,
            fault_code: SkillFaultCode::None,
            slot_mask: 0,
            last_inference_us: 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{ConfigCmd, HostToMcu, MAX_COBS_FRAME_BYTES, McuToHost, decode_host_cobs, decode_mcu_cobs, encode_cobs};

    fn make_valid_blob(payload: &[u8]) -> ([u8; SKILL_HEADER_BYTES], [u8; 256], usize) {
        let header = SkillHeader {
            magic: SKILL_MAGIC,
            schema_version: SKILL_SCHEMA_VERSION,
            skill_id: 0x0102,
            mode: SkillMode::ResidualOnUvc,
            arch: SkillArch::MlpI8Quantized,
            obs_dim: 48,
            history_len: 4,
            hidden_dim: 64,
            act_dim: 12,
            decimation_ticks: 4,
            max_action_rad: 0.35,
            payload_len_bytes: payload.len() as u32,
            crc32: 0,
            name: SkillHeader::name_from_str("push_recovery_v1"),
        };
        let mut hdr_bytes = [0u8; SKILL_HEADER_BYTES];
        header.encode(&mut hdr_bytes);
        let crc = crc32_header_and_payload(&hdr_bytes, payload);
        hdr_bytes[CRC_OFFSET..CRC_OFFSET + 4].copy_from_slice(&crc.to_le_bytes());

        let mut blob = [0u8; 256];
        let total = SKILL_HEADER_BYTES + payload.len();
        blob[..SKILL_HEADER_BYTES].copy_from_slice(&hdr_bytes);
        blob[SKILL_HEADER_BYTES..total].copy_from_slice(payload);
        (hdr_bytes, blob, total)
    }

    #[test]
    fn header_size_and_round_trip() {
        assert_eq!(SKILL_HEADER_BYTES, 56);
        let header = SkillHeader {
            magic: SKILL_MAGIC,
            schema_version: SKILL_SCHEMA_VERSION,
            skill_id: 42,
            mode: SkillMode::DirectPdTarget,
            arch: SkillArch::GruMlpF32,
            obs_dim: 39,
            history_len: 8,
            hidden_dim: 128,
            act_dim: 18,
            decimation_ticks: 2,
            max_action_rad: 0.75,
            payload_len_bytes: 1024,
            crc32: 0xDEAD_BEEF,
            name: SkillHeader::name_from_str("walk_agile"),
        };
        let mut buf = [0u8; SKILL_HEADER_BYTES];
        header.encode(&mut buf);

        // Verify exact byte offsets documented for Python `struct.pack("<4sHHBBHHHHBBfII24s", ...)`.
        assert_eq!(&buf[0..4], b"RKSK");
        assert_eq!(u16::from_le_bytes([buf[4], buf[5]]), 1);
        assert_eq!(u16::from_le_bytes([buf[6], buf[7]]), 42);
        assert_eq!(buf[8], SkillMode::DirectPdTarget as u8);
        assert_eq!(buf[9], SkillArch::GruMlpF32 as u8);
        assert_eq!(u16::from_le_bytes([buf[10], buf[11]]), 39);
        assert_eq!(u16::from_le_bytes([buf[12], buf[13]]), 8);
        assert_eq!(u16::from_le_bytes([buf[14], buf[15]]), 128);
        assert_eq!(u16::from_le_bytes([buf[16], buf[17]]), 18);
        assert_eq!(buf[18], 2);
        assert_eq!(buf[19], 0);
        assert_eq!(
            f32::from_le_bytes([buf[20], buf[21], buf[22], buf[23]]),
            0.75
        );
        assert_eq!(u32::from_le_bytes([buf[24], buf[25], buf[26], buf[27]]), 1024);
        assert_eq!(
            u32::from_le_bytes([buf[28], buf[29], buf[30], buf[31]]),
            0xDEAD_BEEF
        );
        assert_eq!(&buf[32..42], b"walk_agile");
        assert!(buf[42..56].iter().all(|&b| b == 0));

        let decoded = SkillHeader::decode(&buf).expect("decode header");
        assert_eq!(decoded, header);
        assert_eq!(decoded.name_str(), "walk_agile");

        // Too-short slice fails cleanly.
        assert!(SkillHeader::decode(&buf[..SKILL_HEADER_BYTES - 1]).is_none());
    }

    #[test]
    fn crc32_ieee_matches_standard_vector() {
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn validate_blob_accepts_valid_and_rejects_corruptions() {
        let payload = b"weights_payload_0123456789abcdef";
        let (hdr_bytes, blob, total) = make_valid_blob(payload);

        let parsed = SkillHeader::validate_blob(&blob[..total]).expect("valid blob");
        assert_eq!(parsed.skill_id, 0x0102);
        assert_eq!(parsed.mode, SkillMode::ResidualOnUvc);
        assert_eq!(parsed.arch, SkillArch::MlpI8Quantized);
        assert_eq!(parsed.payload_len_bytes, payload.len() as u32);
        assert_eq!(parsed.name_str(), "push_recovery_v1");

        // CRC matches computing over a flat buffer with bytes 28..32 zeroed.
        let mut flat = [0u8; 256];
        flat[..total].copy_from_slice(&blob[..total]);
        flat[CRC_OFFSET..CRC_OFFSET + 4].fill(0);
        assert_eq!(parsed.crc32, crc32_ieee(&flat[..total]));
        let _ = hdr_bytes;

        // Too short header.
        assert_eq!(
            SkillHeader::validate_blob(&blob[..SKILL_HEADER_BYTES - 1]),
            Err(SkillFaultCode::InvalidHeader)
        );

        // Bad magic.
        let mut bad_magic = blob;
        bad_magic[0] = b'X';
        assert_eq!(
            SkillHeader::validate_blob(&bad_magic[..total]),
            Err(SkillFaultCode::InvalidHeader)
        );

        // Bad schema version.
        let mut bad_schema = blob;
        bad_schema[4..6].copy_from_slice(&99u16.to_le_bytes());
        assert_eq!(
            SkillHeader::validate_blob(&bad_schema[..total]),
            Err(SkillFaultCode::InvalidHeader)
        );

        // Unsupported arch.
        let mut bad_arch = blob;
        bad_arch[9] = 99;
        assert_eq!(
            SkillHeader::validate_blob(&bad_arch[..total]),
            Err(SkillFaultCode::UnsupportedArch)
        );

        // Truncated payload.
        assert_eq!(
            SkillHeader::validate_blob(&blob[..total - 1]),
            Err(SkillFaultCode::InvalidHeader)
        );

        // Bit flip in payload -> BadCrc.
        let mut bad_crc = blob;
        bad_crc[SKILL_HEADER_BYTES + 3] ^= 0x01;
        assert_eq!(
            SkillHeader::validate_blob(&bad_crc[..total]),
            Err(SkillFaultCode::BadCrc)
        );

        // Bit flip in header (name) -> BadCrc.
        let mut bad_hdr_crc = blob;
        bad_hdr_crc[32] ^= 0x01;
        assert_eq!(
            SkillHeader::validate_blob(&bad_hdr_crc[..total]),
            Err(SkillFaultCode::BadCrc)
        );
    }

    #[test]
    fn skill_config_cmds_and_telemetry_postcard_cobs_round_trip() {
        let mut wire = [0u8; MAX_COBS_FRAME_BYTES];

        let mut chunk_data = [0u8; SKILL_UPLOAD_CHUNK_BYTES];
        for (i, b) in chunk_data.iter_mut().enumerate() {
            // Non-zero, high-entropy pattern so worst-case postcard + COBS size is exercised.
            *b = ((i.wrapping_mul(37).wrapping_add(13)) & 0xFE | 1) as u8;
        }

        let cmds = [
            ConfigCmd::SelectSkill {
                slot: 3,
                blend_ms: 400,
            },
            ConfigCmd::SkillUploadBegin {
                slot: 3,
                total_bytes: 16_384,
                crc32: 0xA5B6_C7D8,
            },
            ConfigCmd::SkillUploadChunk {
                slot: 3,
                offset: 512,
                data: chunk_data,
                len: SKILL_UPLOAD_CHUNK_BYTES as u16,
            },
            ConfigCmd::SkillUploadCommit { slot: 3 },
        ];

        for cfg in cmds {
            let mut pkt = HostToMcu {
                config: cfg,
                ..Default::default()
            };
            // Also populate worst-case float fields so size check reflects real traffic.
            pkt.target_rad = [1.2345; crate::MAX_JOINTS];
            pkt.velocity_rad_s = [-2.3456; crate::MAX_JOINTS];
            pkt.torque_limit_nm = [3.4567; crate::MAX_JOINTS];
            let encoded = encode_cobs(&pkt, &mut wire).expect("encode host skill cmd");
            let len = encoded.len();
            assert!(
                len <= MAX_COBS_FRAME_BYTES,
                "HostToMcu skill cmd exceeded MAX_COBS_FRAME_BYTES: {len} > {MAX_COBS_FRAME_BYTES}"
            );
            let decoded = decode_host_cobs(&mut wire[..len]).expect("decode host skill cmd");
            assert_eq!(decoded.config, cfg);
        }

        let telem = McuToHost {
            skill: SkillTelemetry {
                active_slot: 2,
                target_slot: 3,
                blend_progress_pct: 65,
                fault_code: SkillFaultCode::DimOverflow,
                slot_mask: 0b0000_1101,
                last_inference_us: 412,
            },
            ..Default::default()
        };
        let encoded = encode_cobs(&telem, &mut wire).expect("encode mcu skill telem");
        let len = encoded.len();
        assert!(
            len <= MAX_COBS_FRAME_BYTES,
            "McuToHost exceeded MAX_COBS_FRAME_BYTES: {len} > {MAX_COBS_FRAME_BYTES}"
        );
        let decoded = decode_mcu_cobs(&mut wire[..len]).expect("decode mcu skill telem");
        assert_eq!(decoded.skill, telem.skill);
    }

    #[test]
    fn skill_telemetry_default_is_baseline() {
        let t = SkillTelemetry::default();
        assert_eq!(t.active_slot, SKILL_SLOT_BASELINE);
        assert_eq!(t.target_slot, SKILL_SLOT_BASELINE);
        assert_eq!(t.blend_progress_pct, 0);
        assert_eq!(t.fault_code, SkillFaultCode::None);
        assert_eq!(t.slot_mask, 0);
        assert_eq!(t.last_inference_us, 0);
    }
}
