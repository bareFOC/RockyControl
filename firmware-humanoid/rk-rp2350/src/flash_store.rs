//! RP2350 QSPI flash persistence for calibrated joint limits, balance gains,
//! UVC gait config, and combat impact config.
//!
//! Uses the last 4 KiB sector of the 2 MiB flash region (`memory.x`: `0x1FF000..0x200000`).
//! Boot reads occur before `control_task` starts; runtime `CommitFlash` writes are
//! queued via a lock-free pending flag and executed asynchronously in `flash_writer_task`
//! outside any user `critical_section`.

use core::cell::RefCell;

use critical_section::Mutex;
use defmt::{info, warn};
use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::peripherals::FLASH;
use embassy_time::Timer;
use portable_atomic::{AtomicBool, Ordering};
use rk_fw_core::flash_config::{FLASH_SECTOR_BYTES, PersistedConfig};
use rk_fw_core::skill_store::{
    SKILL_SLOT_BYTES, SKILL_STORE_TOTAL_BYTES, SkillDirectory, StreamingCrc32,
    validate_skill_header_fields,
};
use rk_proto::skill::{MAX_SKILL_SLOTS, SKILL_HEADER_BYTES};

/// 2 MiB flash size matching `memory.x` (`LENGTH = 2048K`).
pub const FLASH_SIZE_BYTES: usize = 2 * 1024 * 1024;
/// Offset of the last 4 KiB sector in QSPI flash (`0x1FF000..0x200000`).
pub const CONFIG_SECTOR_OFFSET: u32 = (FLASH_SIZE_BYTES - FLASH_SECTOR_BYTES) as u32;
/// Base offset of the 8-slot `.rkskill` flash store (`0x17F000..0x1FF000`, 512 KiB).
pub const SKILL_STORE_OFFSET: u32 = CONFIG_SECTOR_OFFSET - SKILL_STORE_TOTAL_BYTES as u32;
/// RP2350 XIP flash memory-mapped base address.
#[cfg(target_os = "none")]
pub const XIP_BASE_ADDR: u32 = 0x1000_0000;

/// Returns the QSPI flash offset for `.rkskill` slot `slot`, or `None` if out of range.
pub const fn skill_slot_offset(slot: usize) -> Option<u32> {
    if slot >= MAX_SKILL_SLOTS {
        return None;
    }
    Some(SKILL_STORE_OFFSET + (slot * SKILL_SLOT_BYTES) as u32)
}

/// Returns a read-only `'static` XIP slice covering the entire 64 KiB region for `slot`.
///
/// On RP2350, QSPI flash is memory-mapped starting at `0x1000_0000`.
#[cfg(target_os = "none")]
pub fn skill_slot_xip_slice(slot: usize) -> Option<&'static [u8]> {
    let offset = skill_slot_offset(slot)?;
    let addr = (XIP_BASE_ADDR + offset) as *const u8;
    // SAFETY: `offset` is bounded within `[SKILL_STORE_OFFSET, CONFIG_SECTOR_OFFSET)`
    // inside the 2 MiB RP2350 XIP flash window (`0x1000_0000..0x1020_0000`), and the
    // returned slice is read-only. Callers must not hold/read this slice concurrently
    // with QSPI flash erase/program operations on the same bank.
    Some(unsafe { core::slice::from_raw_parts(addr, SKILL_SLOT_BYTES) })
}

/// Scans all `MAX_SKILL_SLOTS` `.rkskill` flash slots at boot, validating each header
/// and streaming its payload CRC-32 with a small stack buffer (zero SRAM retention for payloads).
pub fn scan_boot_skills(
    flash: &mut Flash<'_, FLASH, Blocking, FLASH_SIZE_BYTES>,
) -> SkillDirectory {
    let mut dir = SkillDirectory::new();
    let mut hdr_buf = [0u8; SKILL_HEADER_BYTES];
    let mut chunk_buf = [0u8; 256];

    for slot in 0..MAX_SKILL_SLOTS {
        let Some(base_offset) = skill_slot_offset(slot) else {
            continue;
        };
        if let Err(e) = flash.blocking_read(base_offset, &mut hdr_buf) {
            warn!("Skill slot {} header read failed: {:?}", slot, e);
            continue;
        }
        let Ok(header) = validate_skill_header_fields(&hdr_buf) else {
            continue;
        };

        let mut hasher = StreamingCrc32::new();
        hasher.update_skill_header(&hdr_buf);

        let mut remaining = header.payload_len_bytes as usize;
        let mut cursor = base_offset + SKILL_HEADER_BYTES as u32;
        let mut io_ok = true;
        while remaining > 0 {
            let n = remaining.min(chunk_buf.len());
            if let Err(e) = flash.blocking_read(cursor, &mut chunk_buf[..n]) {
                warn!("Skill slot {} payload read failed: {:?}", slot, e);
                io_ok = false;
                break;
            }
            hasher.update(&chunk_buf[..n]);
            cursor += n as u32;
            remaining -= n;
        }
        if !io_ok {
            continue;
        }
        if hasher.finalize() != header.crc32 {
            warn!("Skill slot {} failed CRC-32 check at boot; ignoring", slot);
            continue;
        }
        info!("Skill slot {} valid (id={}, {} B payload)", slot, header.skill_id, header.payload_len_bytes);
        dir.set(slot, header);
    }

    dir
}

static PENDING_COMMIT: AtomicBool = AtomicBool::new(false);
static PENDING_DATA: Mutex<RefCell<Option<PersistedConfig>>> = Mutex::new(RefCell::new(None));

/// Loads persisted configuration from the last QSPI flash sector at boot.
/// Returns `None` if the sector is blank or fails magic/version/CRC-32 validation.
pub fn load_boot_config(flash: &mut Flash<'_, FLASH, Blocking, FLASH_SIZE_BYTES>) -> Option<PersistedConfig> {
    let mut buf = [0xFFu8; FLASH_SECTOR_BYTES];
    if let Err(e) = flash.blocking_read(CONFIG_SECTOR_OFFSET, &mut buf) {
        warn!("QSPI flash read failed at boot: {:?}", e);
        return None;
    }
    match PersistedConfig::decode_sector(&buf) {
        Some(cfg) => {
            info!("Loaded persisted config from QSPI flash ({} joints)", cfg.joint_count);
            Some(cfg)
        }
        None => {
            info!("QSPI flash config blank or invalid; using RobotProfile defaults");
            None
        }
    }
}

/// Queues a `PersistedConfig` snapshot for asynchronous flash write.
/// Safe to call from `control_task`: performs only a bounded copy and sets an atomic flag.
pub fn request_commit(cfg: PersistedConfig) {
    critical_section::with(|cs| {
        *PENDING_DATA.borrow_ref_mut(cs) = Some(cfg);
    });
    PENDING_COMMIT.store(true, Ordering::Release);
}

fn take_pending_commit() -> Option<PersistedConfig> {
    if !PENDING_COMMIT.swap(false, Ordering::AcqRel) {
        return None;
    }
    critical_section::with(|cs| PENDING_DATA.borrow_ref_mut(cs).take())
}

/// Background task that persists queued `CommitFlash` snapshots to QSPI flash
/// outside any user critical section.
#[embassy_executor::task]
pub async fn flash_writer_task(mut flash: Flash<'static, FLASH, Blocking, FLASH_SIZE_BYTES>) {
    let mut sector = [0xFFu8; FLASH_SECTOR_BYTES];
    loop {
        Timer::after_millis(25).await;
        if let Some(cfg) = take_pending_commit() {
            cfg.encode_sector(&mut sector);
            if let Err(e) = flash.blocking_erase(
                CONFIG_SECTOR_OFFSET,
                CONFIG_SECTOR_OFFSET + FLASH_SECTOR_BYTES as u32,
            ) {
                warn!("QSPI flash erase failed: {:?}", e);
                continue;
            }
            if let Err(e) = flash.blocking_write(CONFIG_SECTOR_OFFSET, &sector) {
                warn!("QSPI flash write failed: {:?}", e);
                continue;
            }
            info!("Committed calibration & tuning config to QSPI flash");
        }
    }
}
