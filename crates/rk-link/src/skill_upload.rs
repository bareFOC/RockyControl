//! Pure `.rkskill` blob validation and upload command planner.
//!
//! Converts a validated `.rkskill` byte slice into the ordered sequence of
//! [`ConfigCmd`] frames expected by the MCU skill uploader:
//! 1. [`ConfigCmd::SkillUploadBegin`]
//! 2. Zero or more [`ConfigCmd::SkillUploadChunk`] frames (up to
//!    [`SKILL_UPLOAD_CHUNK_BYTES`] bytes each)
//! 3. [`ConfigCmd::SkillUploadCommit`]

use rk_proto::{
    ConfigCmd, MAX_SKILL_SLOTS, SKILL_HEADER_BYTES, SKILL_UPLOAD_CHUNK_BYTES, SkillFaultCode,
    SkillHeader,
};

/// Ordered upload frame plan for a validated `.rkskill` binary blob.
#[derive(Clone, Debug, PartialEq)]
pub struct SkillUploadPlan {
    slot: u8,
    header: SkillHeader,
    total_bytes: usize,
    chunk_count: usize,
    commands: Vec<ConfigCmd>,
}

impl SkillUploadPlan {
    /// Validates `blob` via [`SkillHeader::validate_blob`] and builds the ordered
    /// `ConfigCmd` sequence for target `slot` (`0..MAX_SKILL_SLOTS`).
    pub fn from_blob(blob: &[u8], slot: u8) -> Result<Self, SkillFaultCode> {
        if (slot as usize) >= MAX_SKILL_SLOTS {
            return Err(SkillFaultCode::InvalidHeader);
        }

        let header = SkillHeader::validate_blob(blob)?;
        let total_bytes = SKILL_HEADER_BYTES
            .checked_add(header.payload_len_bytes as usize)
            .ok_or(SkillFaultCode::InvalidHeader)?;
        let total_bytes_u32 = u32::try_from(total_bytes).map_err(|_| SkillFaultCode::InvalidHeader)?;
        let slice = &blob[..total_bytes];

        let chunk_count = total_bytes.div_ceil(SKILL_UPLOAD_CHUNK_BYTES);
        let mut commands = Vec::with_capacity(2 + chunk_count);
        commands.push(ConfigCmd::SkillUploadBegin {
            slot,
            total_bytes: total_bytes_u32,
            crc32: header.crc32,
        });

        let mut offset = 0usize;
        for chunk in slice.chunks(SKILL_UPLOAD_CHUNK_BYTES) {
            let mut data = [0u8; SKILL_UPLOAD_CHUNK_BYTES];
            data[..chunk.len()].copy_from_slice(chunk);
            commands.push(ConfigCmd::SkillUploadChunk {
                slot,
                offset: offset as u32,
                data,
                len: chunk.len() as u16,
            });
            offset += chunk.len();
        }

        commands.push(ConfigCmd::SkillUploadCommit { slot });

        Ok(Self {
            slot,
            header,
            total_bytes,
            chunk_count,
            commands,
        })
    }

    /// Target onboard skill slot (`0..MAX_SKILL_SLOTS`).
    pub const fn slot(&self) -> u8 {
        self.slot
    }

    /// Parsed and validated `.rkskill` header.
    pub const fn header(&self) -> &SkillHeader {
        &self.header
    }

    /// Exact byte length of the serialized blob (header + payload).
    pub const fn total_bytes(&self) -> usize {
        self.total_bytes
    }

    /// Number of [`ConfigCmd::SkillUploadChunk`] frames in this plan.
    pub const fn chunk_count(&self) -> usize {
        self.chunk_count
    }

    /// Ordered `ConfigCmd` sequence (`Begin`, `Chunk*`, `Commit`).
    pub fn commands(&self) -> &[ConfigCmd] {
        &self.commands
    }

    /// Consumes the plan and returns the ordered `ConfigCmd` sequence.
    pub fn into_commands(self) -> Vec<ConfigCmd> {
        self.commands
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rk_proto::{SKILL_MAGIC, SKILL_SCHEMA_VERSION, SkillArch, SkillMode, crc32_header_and_payload};

    fn build_valid_blob(payload_len: usize) -> Vec<u8> {
        let payload: Vec<u8> = (0..payload_len)
            .map(|i| ((i.wrapping_mul(31).wrapping_add(7)) & 0xFF) as u8)
            .collect();
        let header = SkillHeader {
            magic: SKILL_MAGIC,
            schema_version: SKILL_SCHEMA_VERSION,
            skill_id: 7,
            mode: SkillMode::ResidualOnUvc,
            arch: SkillArch::MlpF32,
            obs_dim: 32,
            history_len: 1,
            hidden_dim: 64,
            act_dim: 12,
            decimation_ticks: 2,
            max_action_rad: 0.4,
            payload_len_bytes: payload.len() as u32,
            crc32: 0,
            name: SkillHeader::name_from_str("test_skill"),
        };
        let mut hdr_bytes = [0u8; SKILL_HEADER_BYTES];
        header.encode(&mut hdr_bytes);
        let crc = crc32_header_and_payload(&hdr_bytes, &payload);
        hdr_bytes[28..32].copy_from_slice(&crc.to_le_bytes());

        let mut blob = Vec::with_capacity(SKILL_HEADER_BYTES + payload.len());
        blob.extend_from_slice(&hdr_bytes);
        blob.extend_from_slice(&payload);
        blob
    }

    #[test]
    fn rejects_empty_bad_blob_and_invalid_slot() {
        assert_eq!(
            SkillUploadPlan::from_blob(&[], 0),
            Err(SkillFaultCode::InvalidHeader)
        );
        assert_eq!(
            SkillUploadPlan::from_blob(b"not a skill", 0),
            Err(SkillFaultCode::InvalidHeader)
        );

        let mut bad_crc = build_valid_blob(32);
        bad_crc[SKILL_HEADER_BYTES] ^= 0xFF;
        assert_eq!(
            SkillUploadPlan::from_blob(&bad_crc, 0),
            Err(SkillFaultCode::BadCrc)
        );

        let valid = build_valid_blob(32);
        assert_eq!(
            SkillUploadPlan::from_blob(&valid, MAX_SKILL_SLOTS as u8),
            Err(SkillFaultCode::InvalidHeader)
        );
    }

    #[test]
    fn exact_chunk_multiple() {
        // Total = 56 + 456 = 512 bytes (exactly 2 chunks of 256).
        let payload_len = (SKILL_UPLOAD_CHUNK_BYTES * 2) - SKILL_HEADER_BYTES;
        let blob = build_valid_blob(payload_len);
        assert_eq!(blob.len(), SKILL_UPLOAD_CHUNK_BYTES * 2);

        let plan = SkillUploadPlan::from_blob(&blob, 3).expect("valid plan");
        assert_eq!(plan.slot(), 3);
        assert_eq!(plan.total_bytes(), 512);
        assert_eq!(plan.chunk_count(), 2);
        assert_eq!(plan.commands().len(), 4);

        match plan.commands()[0] {
            ConfigCmd::SkillUploadBegin {
                slot,
                total_bytes,
                crc32,
            } => {
                assert_eq!(slot, 3);
                assert_eq!(total_bytes, 512);
                assert_eq!(crc32, plan.header().crc32);
            }
            other => panic!("expected SkillUploadBegin, got {other:?}"),
        }

        match plan.commands()[1] {
            ConfigCmd::SkillUploadChunk {
                slot,
                offset,
                data,
                len,
            } => {
                assert_eq!(slot, 3);
                assert_eq!(offset, 0);
                assert_eq!(len, SKILL_UPLOAD_CHUNK_BYTES as u16);
                assert_eq!(&data[..], &blob[0..256]);
            }
            other => panic!("expected first SkillUploadChunk, got {other:?}"),
        }

        match plan.commands()[2] {
            ConfigCmd::SkillUploadChunk {
                slot,
                offset,
                data,
                len,
            } => {
                assert_eq!(slot, 3);
                assert_eq!(offset, 256);
                assert_eq!(len, SKILL_UPLOAD_CHUNK_BYTES as u16);
                assert_eq!(&data[..], &blob[256..512]);
            }
            other => panic!("expected second SkillUploadChunk, got {other:?}"),
        }

        assert_eq!(plan.commands()[3], ConfigCmd::SkillUploadCommit { slot: 3 });
    }

    #[test]
    fn trailing_partial_chunk_length_and_padding() {
        // Total = 56 + 217 = 273 bytes (1 full chunk of 256 + 1 partial chunk of 17).
        let blob = build_valid_blob(217);
        assert_eq!(blob.len(), 273);

        let plan = SkillUploadPlan::from_blob(&blob, 5).expect("valid plan");
        assert_eq!(plan.chunk_count(), 2);
        assert_eq!(plan.commands().len(), 4);

        match plan.commands()[2] {
            ConfigCmd::SkillUploadChunk {
                slot,
                offset,
                data,
                len,
            } => {
                assert_eq!(slot, 5);
                assert_eq!(offset, 256);
                assert_eq!(len, 17);
                assert_eq!(&data[..17], &blob[256..273]);
                assert!(data[17..].iter().all(|&b| b == 0));
            }
            other => panic!("expected trailing partial chunk, got {other:?}"),
        }

        assert_eq!(plan.commands()[3], ConfigCmd::SkillUploadCommit { slot: 5 });
    }
}
