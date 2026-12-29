//! On-device Rocky humanoid simulation, kinematics, and `.rkskill` benchmark
//! (`--features bench-sim`).
//!
//! Runs directly on the ESP32-S3 Xtensa LX7 (240 MHz) at boot before USB-OTG FS
//! and WDT start, storing microsecond timings for `BUS_LOCAL` readback over `if02`:
//! - `0x0060..=0x0062`: `ControlTask::step()` Teach/idle (avg, max, iters)
//! - `0x0063..=0x0065`: `ControlTask::step()` Drive/UVC walk (avg, max, iters)
//! - `0x0066..=0x0068`: `JointPlant<21>` all 21 joints (avg, max, iters)
//! - `0x0069..=0x006B`: `com_fk::compute_state()` 21-DoF CoM FK (avg, max, iters)
//! - `0x006C..=0x006E`: `SelfCollisionShield::step_and_apply()` (avg, max, iters)
//! - `0x006F..=0x0071`: `eval_blob_once(rocky_crawl.rkskill)` (avg, max, iters)
//! - `0x0072`: `rocky_crawl.rkskill` status (`0` = ok, else `SkillFaultCode`)
//! - `0x0073`: `rocky_crawl.rkskill` size in bytes

#![cfg(feature = "bench-sim")]

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_time::Instant;
use rk_control::com_fk::compute_state;
use rk_control::self_collision::SelfCollisionShield;
use rk_control::skill_runtime::eval_blob_once;
use rk_control::uvc::UvcPhase;
use rk_control::{JointCalibration, RawServoFeedback};
use rk_fw_core::config::CONTROL_DT_SEC;
use rk_fw_core::copper::ControlTask;
use rk_fw_core::joint_plant::{DEFAULT_NM_PER_AMP, JointPlant};
use rk_proto::{
    ControlMode, HostToMcu, JointCommandMode, MAX_JOINTS,
};

static ROCKY_CRAWL_RKSKILL: &[u8] =
    include_bytes!("../../../training/checkpoints/cloud/rocky_crawl.rkskill");

static mut MLP_Q8_SRAM: crate::skill_q8::MlpQ8 = crate::skill_q8::MlpQ8::zeroed();

pub const NUM_BENCH_RESULTS: usize = 8;

// [avg_us, max_us, iters] for each of the 8 benchmarks.
static BENCH_AVG_US: [AtomicU32; NUM_BENCH_RESULTS] = [const { AtomicU32::new(0) }; NUM_BENCH_RESULTS];
static BENCH_MAX_US: [AtomicU32; NUM_BENCH_RESULTS] = [const { AtomicU32::new(0) }; NUM_BENCH_RESULTS];
static BENCH_ITERS: [AtomicU32; NUM_BENCH_RESULTS] = [const { AtomicU32::new(0) }; NUM_BENCH_RESULTS];
static SKILL_STATUS: AtomicU32 = AtomicU32::new(0xFFFF_FFFF);
static Q8_LOAD_US: AtomicU32 = AtomicU32::new(0);
static Q8_MAX_ERR_E6: AtomicU32 = AtomicU32::new(0);

fn record(idx: usize, sum_us: u64, max_us: u32, iters: u32) {
    let avg = if iters > 0 { (sum_us / iters as u64) as u32 } else { 0 };
    BENCH_AVG_US[idx].store(avg, Ordering::Relaxed);
    BENCH_MAX_US[idx].store(max_us, Ordering::Relaxed);
    BENCH_ITERS[idx].store(iters, Ordering::Relaxed);
}

#[inline(never)]
pub fn run_all() {
    let profile = rk_profile_humanoid::PROFILE;
    let joint_count = profile.joint_count.min(MAX_JOINTS);
    let mut cal = [JointCalibration::default(); MAX_JOINTS];
    for i in 0..joint_count {
        cal[i].min_rad = profile.default_limits[i][0];
        cal[i].max_rad = profile.default_limits[i][1];
        cal[i].max_torque_nm = profile.max_torque_nm[i];
        cal[i].max_velocity_rad_s = profile.max_velocity_rad_s[i];
    }

    let mut control = ControlTask::new_with_profile(profile, &cal);
    let mut plant = JointPlant::<MAX_JOINTS>::new(joint_count, DEFAULT_NM_PER_AMP);
    let mut fb = RawServoFeedback::default();
    fb.imu.available = true;
    fb.imu.gravity = [0.0, -9.81, 0.0];

    let mut now_ms: u32 = 100;

    // Warm up 5 ticks
    for _ in 0..5 {
        let _ = control.step(now_ms, CONTROL_DT_SEC, None, &fb, (0, 0));
        now_ms = now_ms.wrapping_add(5);
    }

    // 0: ControlTask::step() Teach (idle)
    {
        let iters = 100u32;
        let mut sum: u64 = 0;
        let mut max_us: u32 = 0;
        for _ in 0..iters {
            let t0 = Instant::now();
            let out = control.step(now_ms, CONTROL_DT_SEC, None, &fb, (0, 0));
            let dt = t0.elapsed().as_micros() as u32;
            core::hint::black_box(&out);
            sum += dt as u64;
            if dt > max_us { max_us = dt; }
            now_ms = now_ms.wrapping_add(5);
        }
        record(0, sum, max_us, iters);
    }

    // 1: ControlTask::step() Drive (armed, active 21-DoF kernel + UVC gait)
    {
        let mut arm_cmd = HostToMcu::default();
        arm_cmd.mode = ControlMode::Drive;
        arm_cmd.torque_mask = (1u64 << joint_count) - 1;
        arm_cmd.seq = 1;
        let _ = control.step(now_ms, CONTROL_DT_SEC, Some(&arm_cmd), &fb, (0, 0));
        now_ms = now_ms.wrapping_add(5);

        let iters = 100u32;
        let mut sum: u64 = 0;
        let mut max_us: u32 = 0;
        for k in 0..iters {
            let mut cmd = HostToMcu::default();
            cmd.mode = ControlMode::Drive;
            cmd.torque_mask = (1u64 << joint_count) - 1;
            cmd.seq = k + 2;
            cmd.walk.walk_enabled = true;
            cmd.walk.balance_enabled = true;
            cmd.walk.vx = 0.5;
            let t0 = Instant::now();
            let out = control.step(now_ms, CONTROL_DT_SEC, Some(&cmd), &fb, (0, 0));
            let dt = t0.elapsed().as_micros() as u32;
            for j in 0..joint_count {
                let (pos, vel, cur, temp) = plant.step(
                    j,
                    CONTROL_DT_SEC,
                    JointCommandMode::Position,
                    out.servo_cmd.raw_target_rad[j],
                    out.servo_cmd.raw_velocity_rad_s[j],
                    out.servo_cmd.torque_nm[j],
                    false,
                );
                fb.raw_angle_rad[j] = pos;
                fb.velocity_rad_s[j] = vel;
                fb.current_ma[j] = cur;
                fb.temp_c[j] = temp as u8;
            }
            sum += dt as u64;
            if dt > max_us { max_us = dt; }
            now_ms = now_ms.wrapping_add(5);
        }
        record(1, sum, max_us, iters);
    }

    // 2: JointPlant<21>::step() across all 21 joints
    {
        let iters = 100u32;
        let mut sum: u64 = 0;
        let mut max_us: u32 = 0;
        for k in 0..iters {
            let target = 0.15_f32 * (((k % 20) as f32) * 0.05 - 0.5);
            let t0 = Instant::now();
            for j in 0..joint_count {
                let s = plant.step(
                    j,
                    CONTROL_DT_SEC,
                    JointCommandMode::Position,
                    target,
                    0.0,
                    2.5,
                    false,
                );
                core::hint::black_box(s);
            }
            let dt = t0.elapsed().as_micros() as u32;
            sum += dt as u64;
            if dt > max_us { max_us = dt; }
        }
        record(2, sum, max_us, iters);
    }

    // 3: com_fk::compute_state() (full 21-DoF Center-of-Mass Forward Kinematics)
    {
        let mut angles = [0.0_f32; MAX_JOINTS];
        let mut vels = [0.0_f32; MAX_JOINTS];
        for j in 0..joint_count {
            angles[j] = 0.01 * ((j as f32) - 10.0);
            vels[j] = 0.02 * (10.0 - (j as f32));
        }
        let iters = 100u32;
        let mut sum: u64 = 0;
        let mut max_us: u32 = 0;
        for _ in 0..iters {
            let t0 = Instant::now();
            let st = compute_state(profile, &angles, &vels);
            let dt = t0.elapsed().as_micros() as u32;
            core::hint::black_box(st);
            sum += dt as u64;
            if dt > max_us { max_us = dt; }
        }
        record(3, sum, max_us, iters);
    }

    // 4: SelfCollisionShield::step_and_apply() (capsule FK + distances)
    {
        let mut shield = SelfCollisionShield::default();
        let mut desired = [0.0_f32; MAX_JOINTS];
        let iters = 100u32;
        let mut sum: u64 = 0;
        let mut max_us: u32 = 0;
        for _ in 0..iters {
            for j in 0..joint_count {
                desired[j] = 0.015 * ((j as f32) - 10.0);
            }
            let t0 = Instant::now();
            let rep = shield.step_and_apply(
                profile,
                joint_count,
                UvcPhase::Walking,
                1,
                CONTROL_DT_SEC,
                &mut desired,
            );
            let dt = t0.elapsed().as_micros() as u32;
            core::hint::black_box(rep);
            sum += dt as u64;
            if dt > max_us { max_us = dt; }
        }
        record(4, sum, max_us, iters);
    }

    // 5: eval_blob_once(rocky_crawl.rkskill) — 275 KB real RL policy from Flash XIP
    let ref_out;
    let mut test_obs = [0.0_f32; 380];
    for i in 0..380 {
        test_obs[i] = ((i % 17) as f32 - 8.0) * 0.05;
    }
    {
        let mut out = [0.0_f32; 22];
        let mut gru = [0.0_f32; 128];
        let iters = 5u32;
        let mut sum: u64 = 0;
        let mut max_us: u32 = 0;
        let mut status: u32 = 0;
        for _ in 0..iters {
            let t0 = Instant::now();
            let res = eval_blob_once(ROCKY_CRAWL_RKSKILL, &test_obs, Some(&mut gru), &mut out);
            let dt = t0.elapsed().as_micros() as u32;
            core::hint::black_box(&out);
            match res {
                Ok(_) => {}
                Err(e) => {
                    status = e as u32 + 1;
                    break;
                }
            }
            sum += dt as u64;
            if dt > max_us { max_us = dt; }
        }
        ref_out = out;
        SKILL_STATUS.store(status, Ordering::Relaxed);
        record(5, sum, max_us, iters);
    }

    // 6 & 7: Int8 quantized internal-SRAM MLP (scalar i32 vs ESP32-S3 PIE SIMD)
    unsafe {
        let q8 = &mut *core::ptr::addr_of_mut!(MLP_Q8_SRAM);
        let t_load = Instant::now();
        let loaded = q8.load_from_rkskill(ROCKY_CRAWL_RKSKILL).is_ok();
        Q8_LOAD_US.store(t_load.elapsed().as_micros() as u32, Ordering::Relaxed);
        if loaded {
            let mut out_s = [0.0_f32; 22];
            let mut out_p = [0.0_f32; 22];

            // Warm up cache/branch predictor
            q8.forward_scalar(&test_obs, &mut out_s);
            q8.forward_pie(&test_obs, &mut out_p);

            // Parity check (PIE int8 vs f32 ref)
            let mut max_err = 0.0_f32;
            for i in 0..22 {
                let d = (out_p[i] - ref_out[i]).abs();
                if d > max_err {
                    max_err = d;
                }
            }
            Q8_MAX_ERR_E6.store((max_err * 1_000_000.0) as u32, Ordering::Relaxed);

            // 6: Scalar i32 in internal SRAM
            let iters = 100u32;
            let mut sum: u64 = 0;
            let mut max_us: u32 = 0;
            for _ in 0..iters {
                let t0 = Instant::now();
                q8.forward_scalar(&test_obs, &mut out_s);
                let dt = t0.elapsed().as_micros() as u32;
                core::hint::black_box(&out_s);
                sum += dt as u64;
                if dt > max_us { max_us = dt; }
            }
            record(6, sum, max_us, iters);

            // 7: ESP32-S3 Xtensa LX7 PIE SIMD (ee.vmulas.s8.accx) in internal SRAM
            let iters = 100u32;
            let mut sum: u64 = 0;
            let mut max_us: u32 = 0;
            for _ in 0..iters {
                let t0 = Instant::now();
                q8.forward_pie(&test_obs, &mut out_p);
                let dt = t0.elapsed().as_micros() as u32;
                core::hint::black_box(&out_p);
                sum += dt as u64;
                if dt > max_us { max_us = dt; }
            }
            record(7, sum, max_us, iters);
        }
    }
}

pub fn read_reg(reg: u16) -> Option<u32> {
    if (0x0060..=0x0071).contains(&reg) {
        let off = (reg - 0x0060) as usize;
        let idx = off / 3;
        let field = off % 3;
        let val = match field {
            0 => BENCH_AVG_US[idx].load(Ordering::Relaxed),
            1 => BENCH_MAX_US[idx].load(Ordering::Relaxed),
            _ => BENCH_ITERS[idx].load(Ordering::Relaxed),
        };
        return Some(val);
    }
    if (0x0074..=0x0079).contains(&reg) {
        let off = (reg - 0x0074) as usize;
        let idx = 6 + (off / 3);
        let field = off % 3;
        let val = match field {
            0 => BENCH_AVG_US[idx].load(Ordering::Relaxed),
            1 => BENCH_MAX_US[idx].load(Ordering::Relaxed),
            _ => BENCH_ITERS[idx].load(Ordering::Relaxed),
        };
        return Some(val);
    }
    match reg {
        0x0072 => Some(SKILL_STATUS.load(Ordering::Relaxed)),
        0x0073 => Some(ROCKY_CRAWL_RKSKILL.len() as u32),
        0x007A => Some(Q8_LOAD_US.load(Ordering::Relaxed)),
        0x007B => Some(Q8_MAX_ERR_E6.load(Ordering::Relaxed)),
        _ => None,
    }
}
