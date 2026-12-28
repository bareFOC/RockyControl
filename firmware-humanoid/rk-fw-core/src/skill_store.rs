//! Board-agnostic `#![no_std]` versioned flash skill store state machine and directory.
//!
//! Zero heap allocation. Pure upload validation and slot directory tracking live here
//! so they are 100% host-testable independently of RP2350 / ESP32-P4 QSPI flash drivers.

use rk_proto::skill::{
    MAX_SKILL_SLOTS, SKILL_HEADER_BYTES, SKILL_SCHEMA_VERSION, SkillArch, SkillFaultCode,
    SkillHeader, SkillMode, crc32_ieee,
};

/// Flash capacity reserved for each onboard `.rkskill` slot (64 KiB).
pub const SKILL_SLOT_BYTES: usize = 64 * 1024;

/// Total flash capacity reserved for all onboard skill slots (512 KiB for 8 slots).
pub const SKILL_STORE_TOTAL_BYTES: usize = MAX_SKILL_SLOTS * SKILL_SLOT_BYTES;

/// Byte offset of the `crc32` field within a serialized [`SkillHeader`].
const SKILL_CRC_OFFSET: usize = 28;

/// Incremental IEEE 802.3 CRC-32 (`0xEDB8_8320`) hasher for zero-SRAM-retention
/// streaming verification of flash-resident `.rkskill` payloads.
#[derive(Clone, Copy, Debug)]
pub struct StreamingCrc32 {
    state: u32,
}

impl Default for StreamingCrc32 {
    fn default() -> Self {
        Self::new()
    }
}

impl StreamingCrc32 {
    /// Creates a new CRC-32 accumulator initialized to `0xFFFF_FFFF`.
    pub const fn new() -> Self {
        Self { state: 0xFFFF_FFFF }
    }

    /// Feeds `bytes` into the CRC-32 accumulator.
    pub fn update(&mut self, bytes: &[u8]) {
        let mut crc = self.state;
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
        self.state = crc;
    }

    /// Feeds a 56-byte `.rkskill` header into the accumulator with its `crc32` field
    /// (`28..32`) treated as zeros, matching `rk_proto::skill::crc32_header_and_payload`.
    pub fn update_skill_header(&mut self, header: &[u8; SKILL_HEADER_BYTES]) {
        self.update(&header[..SKILL_CRC_OFFSET]);
        self.update(&[0u8; 4]);
        self.update(&header[SKILL_CRC_OFFSET + 4..SKILL_HEADER_BYTES]);
    }

    /// Finalizes and returns the inverted IEEE 802.3 CRC-32 digest.
    pub const fn finalize(self) -> u32 {
        !self.state
    }
}

/// Validates the fixed 56-byte header fields (everything except payload CRC) so a
/// flash scanner can reject blank/invalid slots before streaming payload bytes.
pub fn validate_skill_header_fields(
    header_bytes: &[u8; SKILL_HEADER_BYTES],
) -> Result<SkillHeader, SkillFaultCode> {
    if header_bytes[0..4] != rk_proto::skill::SKILL_MAGIC {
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
    let header = SkillHeader::decode(header_bytes).ok_or(SkillFaultCode::InvalidHeader)?;
    if header.decimation_ticks == 0 {
        return Err(SkillFaultCode::InvalidHeader);
    }
    if !header.max_action_rad.is_finite() || header.max_action_rad < 0.0 {
        return Err(SkillFaultCode::InvalidHeader);
    }
    let total = SKILL_HEADER_BYTES
        .checked_add(header.payload_len_bytes as usize)
        .ok_or(SkillFaultCode::InvalidHeader)?;
    if total > SKILL_SLOT_BYTES {
        return Err(SkillFaultCode::DimOverflow);
    }
    Ok(header)
}

/// State of an in-progress staged `.rkskill` upload.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum UploadState {
    #[default]
    Idle,
    Receiving {
        slot: u8,
        total_bytes: u32,
        expected_crc32: u32,
        next_offset: u32,
    },
}

/// Pure, hardware-independent state machine governing `.rkskill` slot uploads.
#[derive(Clone, Copy, Debug)]
pub struct SkillUploadManager {
    state: UploadState,
    last_fault: SkillFaultCode,
}

impl Default for SkillUploadManager {
    fn default() -> Self {
        Self::new()
    }
}

impl SkillUploadManager {
    /// Creates an idle upload manager with no recorded fault.
    pub const fn new() -> Self {
        Self {
            state: UploadState::Idle,
            last_fault: SkillFaultCode::None,
        }
    }

    /// Current upload state.
    pub const fn state(&self) -> UploadState {
        self.state
    }

    /// Most recent fault code raised by an upload operation.
    pub const fn last_fault(&self) -> SkillFaultCode {
        self.last_fault
    }

    /// Starts a staged upload into `slot`.
    ///
    /// Rejects uploads while the robot is in `Drive` mode, for out-of-range slots,
    /// or when `total_bytes` is smaller than [`SKILL_HEADER_BYTES`] or larger than
    /// [`SKILL_SLOT_BYTES`].
    pub fn begin(
        &mut self,
        slot: u8,
        total_bytes: u32,
        crc32: u32,
        is_drive_mode: bool,
    ) -> Result<(), SkillFaultCode> {
        if is_drive_mode {
            return self.fail(SkillFaultCode::UploadRejectedDriveMode);
        }
        if (slot as usize) >= MAX_SKILL_SLOTS {
            return self.fail(SkillFaultCode::InvalidHeader);
        }
        let total = total_bytes as usize;
        if total < SKILL_HEADER_BYTES || total > SKILL_SLOT_BYTES {
            return self.fail(SkillFaultCode::InvalidHeader);
        }
        self.state = UploadState::Receiving {
            slot,
            total_bytes,
            expected_crc32: crc32,
            next_offset: 0,
        };
        self.last_fault = SkillFaultCode::None;
        Ok(())
    }

    /// Validates one sequential chunk of uploaded payload bytes and advances `next_offset`.
    ///
    /// Returns the updated `next_offset` on success.
    pub fn push_chunk(
        &mut self,
        slot: u8,
        offset: u32,
        data: &[u8],
        len: usize,
    ) -> Result<usize, SkillFaultCode> {
        let UploadState::Receiving {
            slot: active_slot,
            total_bytes,
            expected_crc32,
            next_offset,
        } = self.state
        else {
            return self.fail(SkillFaultCode::InvalidHeader);
        };

        if slot != active_slot || offset != next_offset || len > data.len() {
            return self.fail(SkillFaultCode::InvalidHeader);
        }
        let len_u32 = u32::try_from(len).map_err(|_| {
            self.last_fault = SkillFaultCode::InvalidHeader;
            SkillFaultCode::InvalidHeader
        })?;
        let new_offset = next_offset
            .checked_add(len_u32)
            .filter(|&n| n <= total_bytes)
            .ok_or_else(|| {
                self.last_fault = SkillFaultCode::DimOverflow;
                SkillFaultCode::DimOverflow
            })?;

        self.state = UploadState::Receiving {
            slot: active_slot,
            total_bytes,
            expected_crc32,
            next_offset: new_offset,
        };
        self.last_fault = SkillFaultCode::None;
        Ok(new_offset as usize)
    }

    /// Finalizes and validates the complete `staged_blob` for `slot`.
    ///
    /// Checks exact byte count, [`SkillHeader::validate_blob`], and matches
    /// `expected_crc32` against either the header's `.rkskill` CRC-32 or
    /// `crc32_ieee(staged_blob)`. On any failure the upload state resets to `Idle`
    /// and the caller's existing slot contents remain untouched.
    pub fn commit(&mut self, slot: u8, staged_blob: &[u8]) -> Result<SkillHeader, SkillFaultCode> {
        let UploadState::Receiving {
            slot: active_slot,
            total_bytes,
            expected_crc32,
            next_offset,
        } = self.state
        else {
            return self.fail(SkillFaultCode::InvalidHeader);
        };

        // Always terminate the active upload session on commit attempt.
        self.state = UploadState::Idle;

        if slot != active_slot || next_offset != total_bytes {
            return self.fail(SkillFaultCode::InvalidHeader);
        }
        let total = total_bytes as usize;
        if staged_blob.len() < total {
            return self.fail(SkillFaultCode::InvalidHeader);
        }

        let blob = &staged_blob[..total];
        let header = match SkillHeader::validate_blob(blob) {
            Ok(h) => h,
            Err(code) => return self.fail(code),
        };

        let expected_blob_len = SKILL_HEADER_BYTES
            .checked_add(header.payload_len_bytes as usize)
            .ok_or_else(|| {
                self.last_fault = SkillFaultCode::InvalidHeader;
                SkillFaultCode::InvalidHeader
            })?;
        if expected_blob_len != total {
            return self.fail(SkillFaultCode::InvalidHeader);
        }

        if expected_crc32 != header.crc32 && expected_crc32 != crc32_ieee(blob) {
            return self.fail(SkillFaultCode::BadCrc);
        }

        self.last_fault = SkillFaultCode::None;
        Ok(header)
    }

    /// Commits `staged_blob` and updates `directory` only if validation succeeds.
    ///
    /// If validation fails, the previous entry in `directory` is preserved untouched.
    pub fn commit_into_directory(
        &mut self,
        slot: u8,
        staged_blob: &[u8],
        directory: &mut SkillDirectory,
    ) -> Result<SkillHeader, SkillFaultCode> {
        let header = self.commit(slot, staged_blob)?;
        directory.set(slot as usize, header);
        Ok(header)
    }

    /// Cancels any active upload and returns to [`UploadState::Idle`].
    pub fn abort(&mut self) {
        self.state = UploadState::Idle;
    }

    #[inline]
    fn fail<T>(&mut self, code: SkillFaultCode) -> Result<T, SkillFaultCode> {
        self.last_fault = code;
        Err(code)
    }
}

/// Fixed-size directory tracking validated `.rkskill` slot headers and occupancy mask.
#[derive(Clone, Copy, Debug)]
pub struct SkillDirectory {
    slot_mask: u8,
    headers: [Option<SkillHeader>; MAX_SKILL_SLOTS],
}

impl Default for SkillDirectory {
    fn default() -> Self {
        Self::new()
    }
}

impl SkillDirectory {
    /// Creates an empty directory with no valid slots.
    pub const fn new() -> Self {
        Self {
            slot_mask: 0,
            headers: [None; MAX_SKILL_SLOTS],
        }
    }

    /// Bitmask of valid occupied slots (`bit i = slot i`).
    pub const fn slot_mask(&self) -> u8 {
        self.slot_mask
    }

    /// Returns `true` if `slot` is in range and holds a validated header.
    pub const fn is_valid(&self, slot: usize) -> bool {
        slot < MAX_SKILL_SLOTS && (self.slot_mask & (1u8 << slot)) != 0
    }

    /// Returns the validated header for `slot`, if present.
    pub fn get(&self, slot: usize) -> Option<&SkillHeader> {
        if slot >= MAX_SKILL_SLOTS {
            return None;
        }
        self.headers[slot].as_ref()
    }

    /// Stores a validated header in `slot` and marks its bit in `slot_mask`.
    pub fn set(&mut self, slot: usize, header: SkillHeader) -> bool {
        if slot >= MAX_SKILL_SLOTS {
            return false;
        }
        self.headers[slot] = Some(header);
        self.slot_mask |= 1u8 << slot;
        true
    }

    /// Removes any header stored in `slot` and clears its bit in `slot_mask`.
    pub fn clear(&mut self, slot: usize) -> bool {
        if slot >= MAX_SKILL_SLOTS {
            return false;
        }
        self.headers[slot] = None;
        self.slot_mask &= !(1u8 << slot);
        true
    }

    /// Number of valid occupied slots.
    pub const fn valid_count(&self) -> usize {
        self.slot_mask.count_ones() as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rk_proto::skill::{SKILL_MAGIC, crc32_header_and_payload};

    fn build_valid_skill_blob(skill_id: u16, name: &str, payload: &[u8]) -> (Vec<u8>, SkillHeader) {
        let mut header = SkillHeader {
            magic: SKILL_MAGIC,
            schema_version: SKILL_SCHEMA_VERSION,
            skill_id,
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
            name: SkillHeader::name_from_str(name),
        };
        let mut hdr_bytes = [0u8; SKILL_HEADER_BYTES];
        header.encode(&mut hdr_bytes);
        let crc = crc32_header_and_payload(&hdr_bytes, payload);
        header.crc32 = crc;
        hdr_bytes[SKILL_CRC_OFFSET..SKILL_CRC_OFFSET + 4].copy_from_slice(&crc.to_le_bytes());

        let mut blob = Vec::with_capacity(SKILL_HEADER_BYTES + payload.len());
        blob.extend_from_slice(&hdr_bytes);
        blob.extend_from_slice(payload);
        (blob, header)
    }

    #[test]
    fn reject_upload_in_drive_mode() {
        let mut mgr = SkillUploadManager::new();
        let err = mgr.begin(0, 128, 0x1234_5678, true);
        assert_eq!(err, Err(SkillFaultCode::UploadRejectedDriveMode));
        assert_eq!(mgr.state(), UploadState::Idle);
        assert_eq!(mgr.last_fault(), SkillFaultCode::UploadRejectedDriveMode);
    }

    #[test]
    fn reject_out_of_range_slot_and_invalid_size() {
        let mut mgr = SkillUploadManager::new();

        // Out-of-range slot.
        assert_eq!(
            mgr.begin(MAX_SKILL_SLOTS as u8, 128, 0, false),
            Err(SkillFaultCode::InvalidHeader)
        );

        // Oversized blob (> 64 KiB).
        assert_eq!(
            mgr.begin(0, (SKILL_SLOT_BYTES + 1) as u32, 0, false),
            Err(SkillFaultCode::InvalidHeader)
        );

        // Smaller than header.
        assert_eq!(
            mgr.begin(0, (SKILL_HEADER_BYTES - 1) as u32, 0, false),
            Err(SkillFaultCode::InvalidHeader)
        );

        assert_eq!(mgr.state(), UploadState::Idle);
    }

    #[test]
    fn sequential_chunking_happy_path_and_commit() {
        let payload = b"quantized_mlp_weights_0123456789abcdefghijklmnopqrstuvwxyz";
        let (blob, expected_hdr) = build_valid_skill_blob(7, "stand_balance_v1", payload);
        let mut mgr = SkillUploadManager::new();
        let mut dir = SkillDirectory::new();

        mgr.begin(2, blob.len() as u32, expected_hdr.crc32, false)
            .expect("begin upload");

        let mut offset = 0usize;
        let mut staged = Vec::new();
        for chunk in blob.chunks(16) {
            let next = mgr
                .push_chunk(2, offset as u32, chunk, chunk.len())
                .expect("push chunk");
            staged.extend_from_slice(chunk);
            offset = next;
            assert_eq!(offset, staged.len());
        }

        let committed = mgr
            .commit_into_directory(2, &staged, &mut dir)
            .expect("commit valid blob");
        assert_eq!(committed, expected_hdr);
        assert_eq!(mgr.state(), UploadState::Idle);
        assert_eq!(mgr.last_fault(), SkillFaultCode::None);
        assert!(dir.is_valid(2));
        assert_eq!(dir.slot_mask(), 1 << 2);
        assert_eq!(dir.valid_count(), 1);
        assert_eq!(dir.get(2), Some(&expected_hdr));
    }

    #[test]
    fn out_of_order_chunk_rejected() {
        let payload = b"payload_bytes";
        let (blob, hdr) = build_valid_skill_blob(1, "walk", payload);
        let mut mgr = SkillUploadManager::new();
        mgr.begin(1, blob.len() as u32, hdr.crc32, false).unwrap();

        // Wrong offset.
        assert_eq!(
            mgr.push_chunk(1, 8, &blob[..8], 8),
            Err(SkillFaultCode::InvalidHeader)
        );
        // Wrong slot.
        assert_eq!(
            mgr.push_chunk(0, 0, &blob[..8], 8),
            Err(SkillFaultCode::InvalidHeader)
        );
        // Valid first chunk still succeeds because state did not advance on error.
        assert_eq!(mgr.push_chunk(1, 0, &blob[..8], 8), Ok(8));
        // Duplicate offset fails.
        assert_eq!(
            mgr.push_chunk(1, 0, &blob[..8], 8),
            Err(SkillFaultCode::InvalidHeader)
        );
        // Overflow past total_bytes fails.
        assert_eq!(
            mgr.push_chunk(1, 8, &blob, blob.len()),
            Err(SkillFaultCode::DimOverflow)
        );
    }

    #[test]
    fn corrupt_crc_rollback_preserves_previous_slot() {
        let (good_blob, good_hdr) = build_valid_skill_blob(10, "good_skill", b"good_weights");
        let (mut bad_blob, bad_hdr) = build_valid_skill_blob(11, "bad_skill", b"bad_weights!");
        // Corrupt a payload byte after header CRC was computed.
        bad_blob[SKILL_HEADER_BYTES + 2] ^= 0x55;

        let mut dir = SkillDirectory::new();
        let mut mgr = SkillUploadManager::new();

        // Seed slot 3 with a valid skill.
        mgr.begin(3, good_blob.len() as u32, good_hdr.crc32, false)
            .unwrap();
        mgr.push_chunk(3, 0, &good_blob, good_blob.len()).unwrap();
        mgr.commit_into_directory(3, &good_blob, &mut dir).unwrap();
        assert_eq!(dir.get(3), Some(&good_hdr));

        // Attempt to overwrite slot 3 with corrupt payload.
        mgr.begin(3, bad_blob.len() as u32, bad_hdr.crc32, false)
            .unwrap();
        mgr.push_chunk(3, 0, &bad_blob, bad_blob.len()).unwrap();
        let res = mgr.commit_into_directory(3, &bad_blob, &mut dir);
        assert_eq!(res, Err(SkillFaultCode::BadCrc));
        assert_eq!(mgr.state(), UploadState::Idle);
        assert_eq!(mgr.last_fault(), SkillFaultCode::BadCrc);

        // Previous valid slot entry is completely untouched.
        assert!(dir.is_valid(3));
        assert_eq!(dir.get(3), Some(&good_hdr));
        assert_eq!(dir.slot_mask(), 1 << 3);
    }

    #[test]
    fn commit_accepts_full_blob_crc32_ieee() {
        let (blob, hdr) = build_valid_skill_blob(5, "ieee_crc", b"weights_1234");
        let full_crc = crc32_ieee(&blob);
        assert_ne!(full_crc, hdr.crc32);

        let mut mgr = SkillUploadManager::new();
        mgr.begin(0, blob.len() as u32, full_crc, false).unwrap();
        mgr.push_chunk(0, 0, &blob, blob.len()).unwrap();
        assert_eq!(mgr.commit(0, &blob), Ok(hdr));
    }

    #[test]
    fn streaming_crc32_matches_rk_proto_helper() {
        let payload = b"streaming_crc_verification_payload_abcdef";
        let (blob, hdr) = build_valid_skill_blob(9, "stream_test", payload);
        let hdr_bytes: &[u8; SKILL_HEADER_BYTES] = blob[..SKILL_HEADER_BYTES].try_into().unwrap();
        let parsed = validate_skill_header_fields(hdr_bytes).expect("valid header");
        assert_eq!(parsed, hdr);

        let mut hasher = StreamingCrc32::new();
        hasher.update_skill_header(hdr_bytes);
        for chunk in payload.chunks(7) {
            hasher.update(chunk);
        }
        assert_eq!(hasher.finalize(), hdr.crc32);
    }
}
