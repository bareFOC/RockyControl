//! Flash partition reservation for onboard neural skills on ESP32-P4.
//!
//! Unlike the RP2350 profile (tight SRAM/flash budget), the ESP32-P4 targets
//! larger external QSPI flash and 400 MHz RV32IMAFC hardware FPU headroom.
//! This module reserves a **2 MiB** contiguous flash region partitioned into
//! **16 × 128 KiB** slots for future larger MLP / GRU policy checkpoints.
//!
//! Slot binaries are written/validated by the host or bootloader outside the
//! deterministic 200 Hz control tick; this module only provides the single
//! source of truth for region bounds and slot offset math.

/// Flash byte offset where the 2 MiB skill region begins.
///
/// Default assumes a >= 8 MiB QSPI flash part with firmware/OTA partitions
/// below `0x0040_0000` (4 MiB). Override to match the target board's partition
/// table once flash layout is finalized.
pub const SKILL_REGION_BASE_OFFSET: u32 = 0x0040_0000;

/// Total reserved flash size for neural skill weights (2 MiB).
pub const SKILL_REGION_BYTES: usize = 2 * 1024 * 1024;

/// Size of each individual skill slot (128 KiB — fits larger MLPs / GRUs).
pub const SKILL_SLOT_BYTES: usize = 128 * 1024;

/// Number of addressable skill slots inside the 2 MiB region (16 slots).
pub const SKILL_SLOT_COUNT: usize = SKILL_REGION_BYTES / SKILL_SLOT_BYTES;

const _: () = assert!(SKILL_SLOT_COUNT == 16);
const _: () = assert!(SKILL_SLOT_COUNT * SKILL_SLOT_BYTES == SKILL_REGION_BYTES);

/// Returns the flash byte offset for `slot` (`0..SKILL_SLOT_COUNT`), or `None`
/// if out of bounds.
#[inline]
pub const fn slot_offset(slot: usize) -> Option<u32> {
    if slot >= SKILL_SLOT_COUNT {
        return None;
    }
    Some(SKILL_REGION_BASE_OFFSET + (slot * SKILL_SLOT_BYTES) as u32)
}

/// Returns the `[start..end)` flash byte range for `slot`, or `None` if out of
/// bounds.
#[inline]
pub const fn slot_range(slot: usize) -> Option<core::ops::Range<u32>> {
    match slot_offset(slot) {
        Some(start) => Some(start..(start + SKILL_SLOT_BYTES as u32)),
        None => None,
    }
}

/// Exclusive end offset of the reserved 2 MiB skill region.
pub const SKILL_REGION_END_OFFSET: u32 = SKILL_REGION_BASE_OFFSET + SKILL_REGION_BYTES as u32;
