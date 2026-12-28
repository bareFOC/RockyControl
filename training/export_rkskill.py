#!/usr/bin/env python3
"""Pure-stdlib `.rkskill` v1 binary exporter, verifier, and parity fixture generator.

Matches `crates/rk-proto/src/skill.rs` byte-for-byte:
  - Header struct format (56 bytes, little-endian): `<4sHHBBHHHHBBfII24s`
    0..4   (4s) : magic = b"RKSK"
    4..6   (H)  : schema_version = 1
    6..8   (H)  : skill_id
    8..9   (B)  : mode (0 = ResidualOnUvc, 1 = DirectPdTarget)
    9..10  (B)  : arch (0 = MlpF32, 1 = GruMlpF32, 2 = MlpI8Quantized)
    10..12 (H)  : obs_dim
    12..14 (H)  : history_len
    14..16 (H)  : hidden_dim
    16..18 (H)  : act_dim
    18..19 (B)  : decimation_ticks (>= 1, default 4)
    19..20 (B)  : reserved (0)
    20..24 (f)  : max_action_rad (finite, >= 0.0)
    24..28 (I)  : payload_len_bytes
    28..32 (I)  : crc32 (IEEE 802.3 over header[0..28] + b"\\x00\\x00\\x00\\x00" + header[32..56] + payload)
    32..56 (24s): name (UTF-8, zero-padded)

  - Payload layout (little-endian f32, row-major (out, in)):
    MlpF32 (arch = 0):
      obs_mean[obs], obs_inv_std[obs],
      w0[h*obs], b0[h], w1[h*h], b1[h], w2[act*h], b2[act]
    GruMlpF32 (arch = 1):
      obs_mean[obs], obs_inv_std[obs],
      w_ir[h*obs], b_ir[h], w_hr[h*h], b_hr[h],
      w_iz[h*obs], b_iz[h], w_hz[h*h], b_hz[h],
      w_in[h*obs], b_in[h], w_hn[h*h], b_hn[h],
      w_out[act*h], b_out[act]

Zero JAX/PyTorch dependencies for packing, verification, reference evaluation,
and fixture generation.
"""

from __future__ import annotations

import argparse
import json
import math
import pickle
import struct
import zlib
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

HEADER_FMT = "<4sHHBBHHHHBBfII24s"
HEADER_BYTES = struct.calcsize(HEADER_FMT)
assert HEADER_BYTES == 56, f"Expected 56-byte header, got {HEADER_BYTES}"

MAGIC = b"RKSK"
SCHEMA_VERSION = 1
NAME_MAX_BYTES = 24
CRC_OFFSET = 28

MODE_RESIDUAL_ON_UVC = 0
MODE_DIRECT_PD_TARGET = 1
MODE_NAMES = {
    MODE_RESIDUAL_ON_UVC: "ResidualOnUvc",
    MODE_DIRECT_PD_TARGET: "DirectPdTarget",
}
MODE_FROM_STR = {
    "residual": MODE_RESIDUAL_ON_UVC,
    "residual_on_uvc": MODE_RESIDUAL_ON_UVC,
    "direct": MODE_DIRECT_PD_TARGET,
    "direct_pd_target": MODE_DIRECT_PD_TARGET,
}

ARCH_MLP_F32 = 0
ARCH_GRU_MLP_F32 = 1
ARCH_MLP_I8_QUANTIZED = 2
ARCH_NAMES = {
    ARCH_MLP_F32: "MlpF32",
    ARCH_GRU_MLP_F32: "GruMlpF32",
    ARCH_MLP_I8_QUANTIZED: "MlpI8Quantized",
}

OBS_NORM_CLIP = 5.0


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def sigmoid(x: float) -> float:
    if x >= 0.0:
        z = math.exp(-x)
        return 1.0 / (1.0 + z)
    z = math.exp(x)
    return z / (1.0 + z)


def tanh(x: float) -> float:
    return math.tanh(x)


def compute_rkskill_crc32(header_bytes: bytes, payload: bytes) -> int:
    """IEEE 802.3 CRC-32 over header[0..28] + zeroed crc field + header[32..56] + payload."""
    if len(header_bytes) != HEADER_BYTES:
        raise ValueError(f"Header must be exactly {HEADER_BYTES} bytes, got {len(header_bytes)}")
    crc = zlib.crc32(header_bytes[:CRC_OFFSET], 0)
    crc = zlib.crc32(b"\x00\x00\x00\x00", crc)
    crc = zlib.crc32(header_bytes[CRC_OFFSET + 4 : HEADER_BYTES], crc)
    crc = zlib.crc32(payload, crc)
    return crc & 0xFFFFFFFF


def encode_name(name: str) -> bytes:
    raw = name.encode("utf-8")[:NAME_MAX_BYTES]
    return raw + b"\x00" * (NAME_MAX_BYTES - len(raw))


def decode_name(raw: bytes) -> str:
    nul = raw.find(b"\x00")
    trimmed = raw if nul < 0 else raw[:nul]
    return trimmed.decode("utf-8", errors="replace")


def expected_payload_floats(arch: int, obs_dim: int, hidden_dim: int, act_dim: int) -> int:
    if arch == ARCH_MLP_F32:
        # obs_mean, obs_inv_std, w0, b0, w1, b1, w2, b2
        return (
            2 * obs_dim
            + hidden_dim * obs_dim
            + hidden_dim
            + hidden_dim * hidden_dim
            + hidden_dim
            + act_dim * hidden_dim
            + act_dim
        )
    if arch == ARCH_GRU_MLP_F32:
        # obs_mean, obs_inv_std, 3*(w_i, b_i, w_h, b_h), w_out, b_out
        return (
            2 * obs_dim
            + 3 * (hidden_dim * obs_dim + hidden_dim + hidden_dim * hidden_dim + hidden_dim)
            + act_dim * hidden_dim
            + act_dim
        )
    raise ValueError(f"Unsupported float32 arch for float count: {arch}")


def pack_f32_le(values: Sequence[float]) -> bytes:
    return struct.pack(f"<{len(values)}f", *values)


def pack_rkskill(
    *,
    skill_id: int,
    name: str,
    mode: int,
    arch: int,
    obs_dim: int,
    hidden_dim: int,
    act_dim: int,
    weights: Sequence[float],
    history_len: int = 1,
    decimation_ticks: int = 4,
    max_action_rad: float = 0.35,
) -> bytes:
    """Pack a `.rkskill` v1 binary blob with IEEE 802.3 CRC-32."""
    if not (0 <= skill_id <= 0xFFFF):
        raise ValueError(f"skill_id out of u16 range: {skill_id}")
    if mode not in MODE_NAMES:
        raise ValueError(f"Invalid mode: {mode}")
    if arch not in (ARCH_MLP_F32, ARCH_GRU_MLP_F32):
        raise ValueError(f"pack_rkskill supports MlpF32 (0) and GruMlpF32 (1), got arch={arch}")
    if not (0 <= obs_dim <= 0xFFFF and 0 <= history_len <= 0xFFFF and 0 <= hidden_dim <= 0xFFFF and 0 <= act_dim <= 0xFFFF):
        raise ValueError("Dimensions must fit in u16")
    if not (1 <= decimation_ticks <= 0xFF):
        raise ValueError(f"decimation_ticks must be in 1..255, got {decimation_ticks}")
    if not math.isfinite(max_action_rad) or max_action_rad < 0.0:
        raise ValueError(f"max_action_rad must be finite and >= 0.0, got {max_action_rad}")

    exp_floats = expected_payload_floats(arch, obs_dim, hidden_dim, act_dim)
    if len(weights) != exp_floats:
        raise ValueError(
            f"Weight count mismatch for {ARCH_NAMES[arch]} "
            f"(obs={obs_dim}, h={hidden_dim}, act={act_dim}): got {len(weights)}, expected {exp_floats}"
        )

    payload = pack_f32_le(weights)
    payload_len = len(payload)
    name_bytes = encode_name(name)

    header_zero_crc = struct.pack(
        HEADER_FMT,
        MAGIC,
        SCHEMA_VERSION,
        skill_id,
        mode,
        arch,
        obs_dim,
        history_len,
        hidden_dim,
        act_dim,
        decimation_ticks,
        0,  # reserved
        float(max_action_rad),
        payload_len,
        0,  # crc placeholder
        name_bytes,
    )
    crc = compute_rkskill_crc32(header_zero_crc, payload)
    header = struct.pack(
        HEADER_FMT,
        MAGIC,
        SCHEMA_VERSION,
        skill_id,
        mode,
        arch,
        obs_dim,
        history_len,
        hidden_dim,
        act_dim,
        decimation_ticks,
        0,  # reserved
        float(max_action_rad),
        payload_len,
        crc,
        name_bytes,
    )
    return header + payload


def unpack_rkskill_header(data: bytes) -> Dict[str, Any]:
    """Unpack the 56-byte `.rkskill` v1 header into a dictionary."""
    if len(data) < HEADER_BYTES:
        raise ValueError(f"Blob too short for header: {len(data)} < {HEADER_BYTES}")
    (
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
        reserved,
        max_action_rad,
        payload_len_bytes,
        crc32,
        name_raw,
    ) = struct.unpack(HEADER_FMT, data[:HEADER_BYTES])

    return {
        "magic": magic,
        "schema_version": schema_version,
        "skill_id": skill_id,
        "mode": mode,
        "mode_name": MODE_NAMES.get(mode, f"Unknown({mode})"),
        "arch": arch,
        "arch_name": ARCH_NAMES.get(arch, f"Unknown({arch})"),
        "obs_dim": obs_dim,
        "history_len": history_len,
        "hidden_dim": hidden_dim,
        "act_dim": act_dim,
        "decimation_ticks": decimation_ticks,
        "reserved": reserved,
        "max_action_rad": max_action_rad,
        "payload_len_bytes": payload_len_bytes,
        "crc32": crc32,
        "crc32_hex": f"0x{crc32:08x}",
        "name": decode_name(name_raw),
    }


def verify_rkskill_blob(data: bytes) -> Dict[str, Any]:
    """Validate magic, schema, discriminants, constraints, payload length, and CRC-32."""
    hdr = unpack_rkskill_header(data)
    if hdr["magic"] != MAGIC:
        raise ValueError(f"Invalid magic: {hdr['magic']!r} (expected {MAGIC!r})")
    if hdr["schema_version"] != SCHEMA_VERSION:
        raise ValueError(f"Unsupported schema_version: {hdr['schema_version']} (expected {SCHEMA_VERSION})")
    if hdr["mode"] not in MODE_NAMES:
        raise ValueError(f"Unknown mode: {hdr['mode']}")
    if hdr["arch"] not in ARCH_NAMES:
        raise ValueError(f"Unsupported arch: {hdr['arch']}")
    if hdr["decimation_ticks"] == 0:
        raise ValueError("decimation_ticks must be >= 1")
    if not math.isfinite(hdr["max_action_rad"]) or hdr["max_action_rad"] < 0.0:
        raise ValueError(f"Invalid max_action_rad: {hdr['max_action_rad']}")

    expected_total = HEADER_BYTES + hdr["payload_len_bytes"]
    if len(data) != expected_total:
        raise ValueError(f"Blob length mismatch: got {len(data)} bytes, expected {expected_total}")

    header_bytes = data[:HEADER_BYTES]
    payload = data[HEADER_BYTES:expected_total]
    computed_crc = compute_rkskill_crc32(header_bytes, payload)
    if computed_crc != hdr["crc32"]:
        raise ValueError(
            f"CRC-32 mismatch: stored=0x{hdr['crc32']:08x}, computed=0x{computed_crc:08x}"
        )

    if hdr["arch"] in (ARCH_MLP_F32, ARCH_GRU_MLP_F32):
        exp_bytes = expected_payload_floats(hdr["arch"], hdr["obs_dim"], hdr["hidden_dim"], hdr["act_dim"]) * 4
        if hdr["payload_len_bytes"] != exp_bytes:
            raise ValueError(
                f"Payload byte length mismatch for {hdr['arch_name']}: "
                f"got {hdr['payload_len_bytes']}, expected {exp_bytes}"
            )

    hdr["total_bytes"] = len(data)
    hdr["computed_crc32"] = computed_crc
    return hdr


def forward_mlp_f32(
    obs: Sequence[float],
    obs_dim: int,
    hidden_dim: int,
    act_dim: int,
    obs_mean: Sequence[float],
    obs_inv_std: Sequence[float],
    w0: Sequence[float],
    b0: Sequence[float],
    w1: Sequence[float],
    b1: Sequence[float],
    w2: Sequence[float],
    b2: Sequence[float],
) -> List[float]:
    """Pure-Python reference evaluator for MlpF32 (obs norm clipped to [-5.0, 5.0])."""
    norm = [
        clamp((obs[i] - obs_mean[i]) * obs_inv_std[i], -OBS_NORM_CLIP, OBS_NORM_CLIP)
        for i in range(obs_dim)
    ]
    h0 = [
        tanh(b0[r] + sum(w0[r * obs_dim + c] * norm[c] for c in range(obs_dim)))
        for r in range(hidden_dim)
    ]
    h1 = [
        tanh(b1[r] + sum(w1[r * hidden_dim + c] * h0[c] for c in range(hidden_dim)))
        for r in range(hidden_dim)
    ]
    return [
        tanh(b2[r] + sum(w2[r * hidden_dim + c] * h1[c] for c in range(hidden_dim)))
        for r in range(act_dim)
    ]


def forward_gru_mlp_f32(
    obs: Sequence[float],
    h_prev: Sequence[float],
    obs_dim: int,
    hidden_dim: int,
    act_dim: int,
    obs_mean: Sequence[float],
    obs_inv_std: Sequence[float],
    w_ir: Sequence[float],
    b_ir: Sequence[float],
    w_hr: Sequence[float],
    b_hr: Sequence[float],
    w_iz: Sequence[float],
    b_iz: Sequence[float],
    w_hz: Sequence[float],
    b_hz: Sequence[float],
    w_in: Sequence[float],
    b_in: Sequence[float],
    w_hn: Sequence[float],
    b_hn: Sequence[float],
    w_out: Sequence[float],
    b_out: Sequence[float],
) -> Tuple[List[float], List[float]]:
    """Pure-Python reference evaluator for GruMlpF32 (obs norm clipped to [-5.0, 5.0]).

    Activations: sigmoid for reset (r) and update (z) gates, tanh for candidate (n) and output.
    """
    norm = [
        clamp((obs[i] - obs_mean[i]) * obs_inv_std[i], -OBS_NORM_CLIP, OBS_NORM_CLIP)
        for i in range(obs_dim)
    ]
    h_new: List[float] = []
    for i in range(hidden_dim):
        x_r = b_ir[i] + sum(w_ir[i * obs_dim + c] * norm[c] for c in range(obs_dim))
        h_r = b_hr[i] + sum(w_hr[i * hidden_dim + c] * h_prev[c] for c in range(hidden_dim))
        r = sigmoid(x_r + h_r)

        x_z = b_iz[i] + sum(w_iz[i * obs_dim + c] * norm[c] for c in range(obs_dim))
        h_z = b_hz[i] + sum(w_hz[i * hidden_dim + c] * h_prev[c] for c in range(hidden_dim))
        z = sigmoid(x_z + h_z)

        x_n = b_in[i] + sum(w_in[i * obs_dim + c] * norm[c] for c in range(obs_dim))
        h_n = b_hn[i] + sum(w_hn[i * hidden_dim + c] * h_prev[c] for c in range(hidden_dim))
        n = tanh(x_n + r * h_n)

        h_new.append((1.0 - z) * n + z * h_prev[i])

    out = [
        tanh(b_out[r] + sum(w_out[r * hidden_dim + c] * h_new[c] for c in range(hidden_dim)))
        for r in range(act_dim)
    ]
    return out, h_new


def _det(i: int, scale: float) -> float:
    return scale * math.sin((i + 1) * 0.37123)


def _roundtrip_f32(vals: Sequence[float]) -> List[float]:
    """Round floats to exact IEEE-754 f32 so parity vectors match serialized payload."""
    return list(struct.unpack(f"<{len(vals)}f", struct.pack(f"<{len(vals)}f", *vals)))


def generate_test_fixtures(out_dir: Path) -> Dict[str, Any]:
    """Emit deterministic MlpF32 and GruMlpF32 `.rkskill` blobs plus JSON parity fixture."""
    out_dir.mkdir(parents=True, exist_ok=True)

    # --- MLP fixture (compact, fast to verify in no_std unit tests) ---
    mlp_obs_dim, mlp_hidden_dim, mlp_act_dim = 8, 12, 4
    mlp_obs_mean = _roundtrip_f32([_det(i, 0.12) for i in range(mlp_obs_dim)])
    mlp_obs_inv_std = _roundtrip_f32([0.75 + 0.5 * abs(_det(i + 17, 1.0)) for i in range(mlp_obs_dim)])
    w0 = _roundtrip_f32([_det(i, 0.18) for i in range(mlp_hidden_dim * mlp_obs_dim)])
    b0 = _roundtrip_f32([_det(i + 3, 0.05) for i in range(mlp_hidden_dim)])
    w1 = _roundtrip_f32([_det(i + 11, 0.14) for i in range(mlp_hidden_dim * mlp_hidden_dim)])
    b1 = _roundtrip_f32([_det(i + 5, 0.04) for i in range(mlp_hidden_dim)])
    w2 = _roundtrip_f32([_det(i + 19, 0.21) for i in range(mlp_act_dim * mlp_hidden_dim)])
    b2 = _roundtrip_f32([_det(i + 7, 0.06) for i in range(mlp_act_dim)])
    mlp_weights = mlp_obs_mean + mlp_obs_inv_std + w0 + b0 + w1 + b1 + w2 + b2

    mlp_blob = pack_rkskill(
        skill_id=1,
        name="mlp_fixture_v1",
        mode=MODE_RESIDUAL_ON_UVC,
        arch=ARCH_MLP_F32,
        obs_dim=mlp_obs_dim,
        history_len=1,
        hidden_dim=mlp_hidden_dim,
        act_dim=mlp_act_dim,
        decimation_ticks=4,
        max_action_rad=0.35,
        weights=mlp_weights,
    )
    mlp_path = out_dir / "rkskill_mlp_fixture.rkskill"
    mlp_path.write_bytes(mlp_blob)
    mlp_hdr = verify_rkskill_blob(mlp_blob)

    mlp_obs = _roundtrip_f32([_det(i + 29, 0.95) for i in range(mlp_obs_dim)])
    mlp_expected = forward_mlp_f32(
        mlp_obs,
        mlp_obs_dim,
        mlp_hidden_dim,
        mlp_act_dim,
        mlp_obs_mean,
        mlp_obs_inv_std,
        w0,
        b0,
        w1,
        b1,
        w2,
        b2,
    )

    # --- GRU+MLP fixture ---
    gru_obs_dim, gru_hidden_dim, gru_act_dim = 6, 8, 4
    gru_obs_mean = _roundtrip_f32([_det(i + 2, 0.10) for i in range(gru_obs_dim)])
    gru_obs_inv_std = _roundtrip_f32([0.80 + 0.4 * abs(_det(i + 23, 1.0)) for i in range(gru_obs_dim)])
    w_ir = _roundtrip_f32([_det(i + 1, 0.15) for i in range(gru_hidden_dim * gru_obs_dim)])
    b_ir = _roundtrip_f32([_det(i + 4, 0.05) for i in range(gru_hidden_dim)])
    w_hr = _roundtrip_f32([_det(i + 7, 0.12) for i in range(gru_hidden_dim * gru_hidden_dim)])
    b_hr = _roundtrip_f32([_det(i + 10, 0.04) for i in range(gru_hidden_dim)])
    w_iz = _roundtrip_f32([_det(i + 13, 0.14) for i in range(gru_hidden_dim * gru_obs_dim)])
    b_iz = _roundtrip_f32([_det(i + 16, 0.05) for i in range(gru_hidden_dim)])
    w_hz = _roundtrip_f32([_det(i + 19, 0.11) for i in range(gru_hidden_dim * gru_hidden_dim)])
    b_hz = _roundtrip_f32([_det(i + 22, 0.04) for i in range(gru_hidden_dim)])
    w_in = _roundtrip_f32([_det(i + 25, 0.16) for i in range(gru_hidden_dim * gru_obs_dim)])
    b_in = _roundtrip_f32([_det(i + 28, 0.05) for i in range(gru_hidden_dim)])
    w_hn = _roundtrip_f32([_det(i + 31, 0.13) for i in range(gru_hidden_dim * gru_hidden_dim)])
    b_hn = _roundtrip_f32([_det(i + 34, 0.04) for i in range(gru_hidden_dim)])
    w_out = _roundtrip_f32([_det(i + 37, 0.22) for i in range(gru_act_dim * gru_hidden_dim)])
    b_out = _roundtrip_f32([_det(i + 40, 0.06) for i in range(gru_act_dim)])

    gru_weights = (
        gru_obs_mean
        + gru_obs_inv_std
        + w_ir
        + b_ir
        + w_hr
        + b_hr
        + w_iz
        + b_iz
        + w_hz
        + b_hz
        + w_in
        + b_in
        + w_hn
        + b_hn
        + w_out
        + b_out
    )
    gru_blob = pack_rkskill(
        skill_id=2,
        name="gru_fixture_v1",
        mode=MODE_DIRECT_PD_TARGET,
        arch=ARCH_GRU_MLP_F32,
        obs_dim=gru_obs_dim,
        history_len=5,
        hidden_dim=gru_hidden_dim,
        act_dim=gru_act_dim,
        decimation_ticks=4,
        max_action_rad=0.60,
        weights=gru_weights,
    )
    gru_path = out_dir / "rkskill_gru_fixture.rkskill"
    gru_path.write_bytes(gru_blob)
    gru_hdr = verify_rkskill_blob(gru_blob)

    gru_obs_0 = _roundtrip_f32([_det(i + 43, 0.85) for i in range(gru_obs_dim)])
    gru_obs_1 = _roundtrip_f32([_det(i + 59, -0.75) for i in range(gru_obs_dim)])
    h0 = [0.0] * gru_hidden_dim
    gru_out_0, h1 = forward_gru_mlp_f32(
        gru_obs_0, h0, gru_obs_dim, gru_hidden_dim, gru_act_dim,
        gru_obs_mean, gru_obs_inv_std,
        w_ir, b_ir, w_hr, b_hr, w_iz, b_iz, w_hz, b_hz, w_in, b_in, w_hn, b_hn, w_out, b_out,
    )
    gru_out_1, h2 = forward_gru_mlp_f32(
        gru_obs_1, h1, gru_obs_dim, gru_hidden_dim, gru_act_dim,
        gru_obs_mean, gru_obs_inv_std,
        w_ir, b_ir, w_hr, b_hr, w_iz, b_iz, w_hz, b_hz, w_in, b_in, w_hn, b_hn, w_out, b_out,
    )

    fixture = {
        "schema_version": SCHEMA_VERSION,
        "header_bytes": HEADER_BYTES,
        "struct_format": HEADER_FMT,
        "tolerance": 1e-5,
        "mlp": {
            "file": mlp_path.name,
            "size_bytes": len(mlp_blob),
            "crc32_hex": mlp_hdr["crc32_hex"],
            "skill_id": mlp_hdr["skill_id"],
            "mode": mlp_hdr["mode"],
            "arch": mlp_hdr["arch"],
            "obs_dim": mlp_obs_dim,
            "history_len": 1,
            "hidden_dim": mlp_hidden_dim,
            "act_dim": mlp_act_dim,
            "obs": mlp_obs,
            "expected_action": mlp_expected,
        },
        "gru": {
            "file": gru_path.name,
            "size_bytes": len(gru_blob),
            "crc32_hex": gru_hdr["crc32_hex"],
            "skill_id": gru_hdr["skill_id"],
            "mode": gru_hdr["mode"],
            "arch": gru_hdr["arch"],
            "obs_dim": gru_obs_dim,
            "history_len": 5,
            "hidden_dim": gru_hidden_dim,
            "act_dim": gru_act_dim,
            "initial_hidden": h0,
            "steps": [
                {"obs": gru_obs_0, "expected_action": gru_out_0, "expected_hidden": h1},
                {"obs": gru_obs_1, "expected_action": gru_out_1, "expected_hidden": h2},
            ],
        },
    }
    json_path = out_dir / "rkskill_parity_fixture.json"
    json_path.write_text(json.dumps(fixture, indent=2) + "\n", encoding="utf-8")
    return fixture


def export_from_pickle(
    ckpt_path: Path,
    out_path: Path,
    *,
    name: str,
    skill_id: int,
    mode: int,
    history_len: int = 1,
    decimation_ticks: int = 4,
    max_action_rad: float = 0.35,
    act_dim_override: Optional[int] = None,
) -> Dict[str, Any]:
    """Export a Brax PPO pickle checkpoint (following `export_policy_to_rust.py` conventions)."""
    import numpy as np  # type: ignore

    with ckpt_path.open("rb") as f:
        data = pickle.load(f)

    norm_params, policy_params = data["params"][0], data["params"][1]
    obs_mean = np.asarray(norm_params.mean, dtype=np.float32).reshape(-1)
    obs_std = np.asarray(norm_params.std, dtype=np.float32).reshape(-1)
    obs_inv_std = (1.0 / np.maximum(obs_std, 1e-6)).astype(np.float32)

    p = policy_params["params"]
    h0 = p["hidden_0"]
    h1 = p["hidden_1"]
    h2 = p["hidden_2"]

    # Brax MLP kernels are (in, out); transpose to row-major (out, in).
    w0_mat = np.asarray(h0["kernel"], dtype=np.float32).T
    b0 = np.asarray(h0["bias"], dtype=np.float32).reshape(-1)
    w1_mat = np.asarray(h1["kernel"], dtype=np.float32).T
    b1 = np.asarray(h1["bias"], dtype=np.float32).reshape(-1)
    w2_full = np.asarray(h2["kernel"], dtype=np.float32).T
    b2_full = np.asarray(h2["bias"], dtype=np.float32).reshape(-1)

    obs_dim = int(obs_mean.shape[0])
    hidden_dim = int(b0.shape[0])
    if w0_mat.shape != (hidden_dim, obs_dim):
        raise ValueError(f"hidden_0 shape {w0_mat.shape} != ({hidden_dim}, {obs_dim})")
    if w1_mat.shape != (hidden_dim, hidden_dim):
        raise ValueError(f"hidden_1 shape {w1_mat.shape} != ({hidden_dim}, {hidden_dim})")

    # Brax PPO policy head outputs [mean, log_std]; default to half the head rows.
    act_dim = act_dim_override if act_dim_override is not None else int(w2_full.shape[0] // 2)
    w2 = w2_full[:act_dim, :].reshape(-1)
    b2 = b2_full[:act_dim].reshape(-1)

    weights = (
        obs_mean.tolist()
        + obs_inv_std.tolist()
        + w0_mat.reshape(-1).tolist()
        + b0.tolist()
        + w1_mat.reshape(-1).tolist()
        + b1.tolist()
        + w2.tolist()
        + b2.tolist()
    )

    blob = pack_rkskill(
        skill_id=skill_id,
        name=name,
        mode=mode,
        arch=ARCH_MLP_F32,
        obs_dim=obs_dim,
        history_len=history_len,
        hidden_dim=hidden_dim,
        act_dim=act_dim,
        decimation_ticks=decimation_ticks,
        max_action_rad=max_action_rad,
        weights=weights,
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(blob)
    return verify_rkskill_blob(blob)


def main() -> None:
    parser = argparse.ArgumentParser(description="Export, verify, and test `.rkskill` v1 binary blobs")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--generate-test-fixture", action="store_true", help="Emit sample MLP & GRU .rkskill files + JSON parity fixture")
    group.add_argument("--from-pickle", type=Path, help="Export a Brax PPO pickle checkpoint to .rkskill")
    group.add_argument("--verify", type=Path, help="Verify a .rkskill file's header, length, and CRC-32")

    parser.add_argument("--out-dir", type=Path, default=Path(__file__).resolve().parent, help="Output directory for --generate-test-fixture")
    parser.add_argument("--out", type=Path, default=None, help="Output .rkskill path for --from-pickle")
    parser.add_argument("--name", type=str, default="skill_v1", help="UTF-8 skill name (max 24 bytes)")
    parser.add_argument("--skill-id", type=int, default=1, help="u16 skill identifier")
    parser.add_argument("--mode", choices=["residual", "direct"], default="residual", help="Control mode")
    parser.add_argument("--history-len", type=int, default=1, help="Observation history stack length")
    parser.add_argument("--decimation-ticks", type=int, default=4, help="Control ticks per policy step")
    parser.add_argument("--max-action-rad", type=float, default=0.35, help="Output action clamp in radians")
    parser.add_argument("--act-dim", type=int, default=None, help="Override action dim when slicing Brax PPO head")
    args = parser.parse_args()

    if args.generate_test_fixture:
        fix = generate_test_fixtures(args.out_dir)
        print(
            f"Generated {fix['mlp']['file']} ({fix['mlp']['size_bytes']} B, crc32={fix['mlp']['crc32_hex']}), "
            f"{fix['gru']['file']} ({fix['gru']['size_bytes']} B, crc32={fix['gru']['crc32_hex']}), "
            f"and rkskill_parity_fixture.json"
        )
        return

    if args.verify is not None:
        raw = args.verify.read_bytes()
        hdr = verify_rkskill_blob(raw)
        print(
            f"OK: {args.verify} | name={hdr['name']!r} id={hdr['skill_id']} "
            f"mode={hdr['mode_name']} arch={hdr['arch_name']} "
            f"dims=({hdr['obs_dim']}x{hdr['history_len']} -> {hdr['hidden_dim']} -> {hdr['act_dim']}) "
            f"decim={hdr['decimation_ticks']} max_act={hdr['max_action_rad']:.3f} "
            f"bytes={hdr['total_bytes']} (payload={hdr['payload_len_bytes']}) "
            f"crc32={hdr['crc32_hex']}"
        )
        return

    if args.out is None:
        parser.error("--out is required with --from-pickle")
    mode = MODE_FROM_STR[args.mode]
    hdr = export_from_pickle(
        args.from_pickle,
        args.out,
        name=args.name,
        skill_id=args.skill_id,
        mode=mode,
        history_len=args.history_len,
        decimation_ticks=args.decimation_ticks,
        max_action_rad=args.max_action_rad,
        act_dim_override=args.act_dim,
    )
    print(
        f"Exported {args.out} ({hdr['total_bytes']} B, payload={hdr['payload_len_bytes']} B, "
        f"crc32={hdr['crc32_hex']}, arch={hdr['arch_name']}, mode={hdr['mode_name']})"
    )


if __name__ == "__main__":
    main()
