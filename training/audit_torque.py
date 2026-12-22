#!/usr/bin/env python3
"""Baseline torque-feasibility & scripted stand-up audit for Rocky Mk1.

Two modes:
  1. Analytic (no MuJoCo needed, runs anywhere with stdlib Python):
     Computes static gravity holding torques for Rocky's 1.393 kg mass across
     deep squat, rear-palm push-up, and prone push-up lever arms vs. swept
     actuator caps (0.25, 0.50, 0.90, 1.20 N·m).

  2. Full MuJoCo Rigid-Body Sweep (when `mujoco` is installed, e.g. Colab/local):
     Replays the 4-stage StandUpSit -> StandUpTuck -> StandUpSquat -> StandUpRise
     baseline trajectory in full 36-link MuJoCo physics at each torque cap and
     reports rise time, final pitch/roll, peak torques, CoM height, and pass/fail.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Dict, List

REPO_ROOT = Path(__file__).resolve().parent.parent
META_PATH = REPO_ROOT / "training" / "mujoco" / "humanoid_meta.json"
DEFAULT_XML = REPO_ROOT / "training" / "mujoco" / "humanoid.xml"
DEFAULT_TORQUE_SWEEP = [0.25, 0.50, 0.90, 1.20]

G = 9.81


def smoothstep01(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)


def lerp(a: float, b: float, u: float) -> float:
    return a + (b - a) * u


def baseline_standup_reference(
    p: float,
    pitch_rad: float,
    meta: dict,
) -> List[float]:
    """Mirror of rk-control::uvc 4-stage Supine -> Stand baseline target (28 actuator rads)."""
    role_to_idx = {a["role"]: a["index"] for a in meta["actuators"]}
    q = [0.0] * len(meta["actuators"])

    def set_r(role: str, val: float) -> None:
        if role in role_to_idx:
            q[role_to_idx[role]] = val

    def set_pair(l_role: str, r_role: str, l_val: float, r_val: float) -> None:
        set_r(l_role, l_val)
        set_r(r_role, r_val)

    # Pose 0: Flat supine rest
    s0 = dict(hy=0.0, hr=0.04, hp=-0.04, kn=0.08, ap=0.08, ar=-0.04)
    # Pose 1: Frog-splay leg clearance (ratio 0.5 -> knee_upper = 0.5 * 2.30 = 1.15)
    frog = dict(hy=1.52, hr=0.10, hp=-1.84, kn=2.30, ap=-0.35, ar=0.0)
    # Pose 2: Deep flat-sole squat (-1.35 + 2.05 - 0.70 = 0)
    squat = dict(hy=0.0, hr=0.06, hp=-1.35, kn=2.05, ap=-0.70, ar=-0.06)
    # Pose 3: Mid flat-sole squat (-0.75 + 1.45 - 0.70 = 0)
    mid = dict(hy=0.0, hr=0.05, hp=-0.75, kn=1.45, ap=-0.70, ar=-0.05)
    # Pose 4: Upright standing neutral
    stand = dict(hy=0.0, hr=0.0, hp=-0.10, kn=0.20, ap=-0.10, ar=0.0)

    def blend_leg(a: dict, b: dict, u: float) -> dict:
        return {k: lerp(a[k], b[k], u) for k in a}

    sit_wp = -0.18
    sh_press = max(0.42, min(2.02, -(pitch_rad + sit_wp) + 0.22))
    sq_wp, sq_sh, sq_el = 0.44, -0.92, -0.16

    if p < 0.16:
        u = smoothstep01(p / 0.16)
        leg = blend_leg(s0, frog, u)
        wp, hd, sh_p, sh_r, el_p = lerp(0.0, sit_wp, u), lerp(0.0, 0.22, u), lerp(0.0, sh_press, u), lerp(0.06, 0.22, u), lerp(-0.05, 0.0, u)
    elif p < 0.42:
        leg = frog
        wp, hd, sh_p, sh_r, el_p = sit_wp, 0.18, sh_press, 0.20, 0.0
    elif p < 0.66:
        u = smoothstep01((p - 0.42) / 0.24)
        leg = blend_leg(frog, squat, u)
        wp = lerp(sit_wp, sq_wp, u)
        rear_guard = max(0.25, min(1.35, -(min(0.0, pitch_rad) + wp) + 0.22))
        hd, sh_p, sh_r, el_p = lerp(0.18, -0.18, u), lerp(rear_guard, sq_sh, u), lerp(0.20, 0.16, u), lerp(0.0, sq_el, u)
    elif p < 0.82:
        u = smoothstep01((p - 0.66) / 0.16)
        leg = blend_leg(squat, mid, u)
        wp, hd, sh_p, sh_r, el_p = lerp(sq_wp, 0.26, u), lerp(-0.18, -0.12, u), lerp(sq_sh, -0.52, u), 0.15, lerp(sq_el, -0.14, u)
    else:
        u = smoothstep01((p - 0.82) / 0.18)
        leg = blend_leg(mid, stand, u)
        wp, hd, sh_p, sh_r, el_p = lerp(0.26, 0.0, u), lerp(-0.12, 0.0, u), lerp(-0.52, 0.0, u), lerp(0.15, 0.06, u), lerp(-0.14, -0.05, u)

    # Map anatomical targets -> actuator motor shaft angles (ratio = 0.5 on knees/elbows)
    set_pair("l_hip_yaw", "r_hip_yaw", leg["hy"], leg["hy"])
    set_pair("l_hip_roll", "r_hip_roll", leg["hr"], -leg["hr"])
    set_pair("l_hip_pitch", "r_hip_pitch", leg["hp"], leg["hp"])
    set_pair("l_knee_pitch", "r_knee_pitch", 0.5 * leg["kn"], 0.5 * leg["kn"])
    set_pair("l_ankle_pitch", "r_ankle_pitch", leg["ap"], leg["ap"])
    set_pair("l_ankle_roll", "r_ankle_roll", leg["ar"], -leg["ar"])

    set_r("waist_pitch", wp)
    set_r("head_pitch", hd)
    set_pair("l_shoulder_pitch", "r_shoulder_pitch", sh_p, sh_p)
    set_pair("l_shoulder_roll", "r_shoulder_roll", sh_r, -sh_r)
    set_pair("l_elbow_pitch", "r_elbow_pitch", 0.5 * el_p, 0.5 * el_p)
    return q


def run_analytic_audit(meta: dict, torque_caps: List[float]) -> dict:
    mass = float(meta["total_mass_kg"])
    weight_n = mass * G
    # Key quasi-static load cases (two limbs sharing load)
    cases = [
        ("Deep squat knee extension (bilateral)", 0.5 * weight_n * 0.065),
        ("Deep squat hip rise (bilateral)", 0.5 * weight_n * 0.055),
        ("Rear-palm supine press-up (bilateral shoulders)", 0.38 * weight_n * 0.115),
        ("Single-leg balance ankle pitch", 1.0 * weight_n * 0.032),
        ("Dynamic push-off (1.5x quasi-static)", 0.5 * weight_n * 0.098),
    ]
    print(f"=== Rocky Mk1 Analytic Torque Audit (mass={mass:.3f} kg, weight={weight_n:.2f} N) ===")
    for label, req_nm in cases:
        print(f"  {label:50s}: ~{req_nm:.3f} N·m / joint")
    print("\nFeasibility vs. torque cap:")
    summary = []
    max_quasi = max(r for _, r in cases[:4])
    for cap in torque_caps:
        passing = sum(1 for _, r in cases if r <= cap)
        ratio = cap / max_quasi
        status = "PASS" if ratio >= 1.25 else ("MARGINAL (needs momentum)" if ratio >= 0.75 else "UNDER-TORQUED")
        print(f"  cap={cap:.2f} N·m -> {passing}/{len(cases)} cases covered | margin={ratio:.2f}x | {status}")
        summary.append({"torque_cap_nm": cap, "cases_covered": passing, "total_cases": len(cases), "safety_factor": round(ratio, 3), "status": status})
    return {"mode": "analytic", "mass_kg": mass, "weight_n": round(weight_n, 4), "cases": cases, "sweep": summary}


def run_mujoco_sweep(xml_path: Path, meta: dict, torque_caps: List[float], duration_s: float = 5.0) -> dict:
    import mujoco  # type: ignore
    import numpy as np  # type: ignore

    results = []
    print(f"=== Rocky Mk1 Full MuJoCo Rigid-Body Stand-Up Audit ({duration_s:.1f}s per cap) ===")
    for cap in torque_caps:
        model = mujoco.MjModel.from_xml_path(str(xml_path))
        model.actuator_forcerange[:, 0] = -cap
        model.actuator_forcerange[:, 1] = cap
        data = mujoco.MjData(model)

        # Place flat supine on floor: pitch = -90 deg about +Y -> quat = [cos(-pi/4), 0, sin(-pi/4), 0]
        mujoco.mj_resetData(model, data)
        data.qpos[0:3] = [0.0, 0.0, 0.06]
        data.qpos[3:7] = [math.cos(-math.pi / 4.0), 0.0, math.sin(-math.pi / 4.0), 0.0]
        mujoco.mj_forward(model, data)

        dt = model.opt.timestep
        steps = int(duration_s / dt)
        standup_dur = 2.8
        peak_torque = 0.0
        peak_com_z = 0.0
        rise_time = None
        quat_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_quat")
        quat_adr = model.sensor_adr[quat_id]
        com_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "robot_com")
        com_adr = model.sensor_adr[com_id]

        for s in range(steps):
            t = s * dt
            p = min(1.0, t / standup_dur)
            qw, qx, qy, qz = data.sensordata[quat_adr : quat_adr + 4]
            # Extract pitch around Y axis from IMU quaternion
            sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
            pitch = math.asin(sinp)
            roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
            q_ref = baseline_standup_reference(p, pitch, meta)
            data.ctrl[:] = q_ref
            mujoco.mj_step(model, data)

            peak_torque = max(peak_torque, float(np.max(np.abs(data.actuator_force))))
            com_z = float(data.sensordata[com_adr + 2])
            peak_com_z = max(peak_com_z, com_z)
            if rise_time is None and com_z > 0.19 and abs(pitch) < 0.25 and abs(roll) < 0.25:
                rise_time = t

        qw, qx, qy, qz = data.sensordata[quat_adr : quat_adr + 4]
        final_pitch = math.asin(max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx))))
        final_roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
        final_com_z = float(data.sensordata[com_adr + 2])
        upright_ok = final_com_z > 0.18 and abs(final_pitch) < 0.20 and abs(final_roll) < 0.20
        rec = {
            "torque_cap_nm": cap,
            "success": upright_ok,
            "rise_time_s": round(rise_time, 3) if rise_time is not None else None,
            "final_com_z_m": round(final_com_z, 4),
            "peak_com_z_m": round(peak_com_z, 4),
            "final_pitch_deg": round(math.degrees(final_pitch), 2),
            "final_roll_deg": round(math.degrees(final_roll), 2),
            "peak_torque_nm": round(peak_torque, 4),
        }
        results.append(rec)
        print(f"  cap={cap:.2f} N·m | ok={str(upright_ok):5s} | rise={rec['rise_time_s']} s | z={final_com_z:.3f} m | pitch={rec['final_pitch_deg']:+.1f}° | peak_tau={peak_torque:.3f} N·m")

    return {"mode": "mujoco", "duration_s": duration_s, "sweep": results}


def main() -> None:
    parser = argparse.ArgumentParser(description="Rocky Mk1 torque-feasibility and scripted stand-up audit")
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--meta", type=Path, default=META_PATH)
    parser.add_argument("--analytic", action="store_true", help="Run stdlib-only static lever-arm check")
    parser.add_argument("--caps", type=float, nargs="+", default=DEFAULT_TORQUE_SWEEP)
    parser.add_argument("--out", type=Path, default=REPO_ROOT / "training" / "torque_audit_report.json")
    args = parser.parse_args()

    meta = json.loads(args.meta.read_text(encoding="utf-8"))
    if args.analytic:
        report = run_analytic_audit(meta, args.caps)
    else:
        try:
            import mujoco  # noqa: F401
        except ImportError:
            print("MuJoCo not installed locally; running analytic lever-arm audit instead.\n")
            report = run_analytic_audit(meta, args.caps)
        else:
            report = run_mujoco_sweep(args.xml, meta, args.caps)

    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"\nSaved report to {args.out}")


if __name__ == "__main__":
    main()
