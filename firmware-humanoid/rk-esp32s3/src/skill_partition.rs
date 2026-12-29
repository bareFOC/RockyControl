//! Flash partition reservation for onboard neural skills on ESP32-S3 (4 MiB embedded flash default).
//!
//! `rocky_crawl.rkskill` is `275,568` bytes (~270 KiB), which exceeds the 128 KiB slot size
//! used by the initial `rk-esp32p4` scaffold. Each ESP32-S3 slot is sized at **512 KiB**
//! (128 × 4 KiB flash sectors / 8 × 64 KiB erase blocks) to fit 270 KiB policies with ~47%
//! headroom for future MLP/GRU growth.
//!
//! Default 4 MiB flash layout (matches detected Waveshare ESP32-S3 embedded flash):
//! - `0x0000_0000..0x0020_0000` (2 MiB): bootloader, partition table, NVS, firmware
//! - `0x0020_0000..0x0040_0000` (2 MiB): **4 × 512 KiB** `.rkskill` slots
//!
//! On 8 MiB / 16 MiB ESP32-S3 boards, move `SKILL_REGION_BASE_OFFSET` to `0x0040_0000` and
//! expand `SKILL_REGION_BYTES` accordingly.

/// Flash byte offset where the 2 MiB skill region begins (2 MiB mark on 4 MiB flash).
pub const SKILL_REGION_BASE_OFFSET: u32 = 0x0020_0000;

/// Total reserved flash size for neural skill weights (2 MiB on 4 MiB flash).
pub const SKILL_REGION_BYTES: usize = 2 * 1024 * 1024;

/// Size of each individual skill slot (512 KiB — fits ~270 KiB `rocky_crawl.rkskill`).
pub const SKILL_SLOT_BYTES: usize = 512 * 1024;

/// Number of addressable skill slots inside the 2 MiB region (4 slots).
pub const SKILL_SLOT_COUNT: usize = SKILL_REGION_BYTES / SKILL_SLOT_BYTES;

const _: () = assert!(SKILL_SLOT_COUNT == 4);
const _: () = assert!(SKILL_SLOT_COUNT * SKILL_SLOT_BYTES == SKILL_REGION_BYTES);
const _: () = assert!(SKILL_SLOT_BYTES >= 275_568);

/// Returns the flash byte offset for `slot` (`0..SKILL_SLOT_COUNT`), or `None` if out of bounds.
#[inline]
pub const fn slot_offset(slot: usize) -> Option<u32> {
    if slot >= SKILL_SLOT_COUNT {
        return None;
    }
    Some(SKILL_REGION_BASE_OFFSET + (slot * SKILL_SLOT_BYTES) as u32)
}

/// Returns the `[start..end)` flash byte range for `slot`, or `None` if out of bounds.
#[inline]
pub const fn slot_range(slot: usize) -> Option<core::ops::Range<u32>> {
    match slot_offset(slot) {
        Some(start) => Some(start..(start + SKILL_SLOT_BYTES as u32)),
        None => None,
    }
}

/// Exclusive end offset of the reserved 2 MiB skill region.
pub const SKILL_REGION_END_OFFSET: u32 = SKILL_REGION_BASE_OFFSET + SKILL_REGION_BYTES as u32;
