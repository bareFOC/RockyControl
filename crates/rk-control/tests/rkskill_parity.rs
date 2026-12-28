//! Cross-language Python-to-Rust `.rkskill` v1 parity tests.
//!
//! Validates binary headers, IEEE 802.3 CRC-32, and `f32` inference outputs
//! produced by `training/export_rkskill.py` against `rk_control::skill_runtime`.

use rk_control::{SkillSlotView, eval_blob_once};
use rk_proto::{SKILL_HEADER_BYTES, SkillArch, SkillHeader, SkillMode};
use serde_json::Value;

const PARITY_JSON: &str = include_str!("../../../training/rkskill_parity_fixture.json");
const MLP_BLOB: &[u8] = include_bytes!("../../../training/rkskill_mlp_fixture.rkskill");
const GRU_BLOB: &[u8] = include_bytes!("../../../training/rkskill_gru_fixture.rkskill");

fn parse_hex_u32(s: &str) -> u32 {
    let trimmed = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")).unwrap_or(s);
    u32::from_str_radix(trimmed, 16).expect("valid hex u32")
}

fn json_f32_vec(v: &Value) -> Vec<f32> {
    v.as_array()
        .expect("JSON array")
        .iter()
        .map(|x| x.as_f64().expect("JSON number") as f32)
        .collect()
}

fn assert_header_matches_fixture(
    label: &str,
    blob: &[u8],
    header: &SkillHeader,
    fixture: &Value,
    schema_version: u16,
) {
    let expected_size = fixture["size_bytes"].as_u64().expect("size_bytes") as usize;
    let expected_crc = parse_hex_u32(fixture["crc32_hex"].as_str().expect("crc32_hex"));
    let expected_skill_id = fixture["skill_id"].as_u64().expect("skill_id") as u16;
    let expected_mode = SkillMode::from_u8(fixture["mode"].as_u64().expect("mode") as u8)
        .expect("valid SkillMode");
    let expected_arch = SkillArch::from_u8(fixture["arch"].as_u64().expect("arch") as u8)
        .expect("valid SkillArch");
    let expected_obs_dim = fixture["obs_dim"].as_u64().expect("obs_dim") as u16;
    let expected_history_len = fixture["history_len"].as_u64().expect("history_len") as u16;
    let expected_hidden_dim = fixture["hidden_dim"].as_u64().expect("hidden_dim") as u16;
    let expected_act_dim = fixture["act_dim"].as_u64().expect("act_dim") as u16;

    assert_eq!(blob.len(), expected_size, "{label}: blob size mismatch");
    assert_eq!(header.schema_version, schema_version, "{label}: schema_version mismatch");
    assert_eq!(header.skill_id, expected_skill_id, "{label}: skill_id mismatch");
    assert_eq!(header.mode, expected_mode, "{label}: mode mismatch");
    assert_eq!(header.arch, expected_arch, "{label}: arch mismatch");
    assert_eq!(header.obs_dim, expected_obs_dim, "{label}: obs_dim mismatch");
    assert_eq!(header.history_len, expected_history_len, "{label}: history_len mismatch");
    assert_eq!(header.hidden_dim, expected_hidden_dim, "{label}: hidden_dim mismatch");
    assert_eq!(header.act_dim, expected_act_dim, "{label}: act_dim mismatch");
    assert_eq!(header.crc32, expected_crc, "{label}: crc32 mismatch");
    assert_eq!(
        header.payload_len_bytes as usize,
        expected_size - SKILL_HEADER_BYTES,
        "{label}: payload_len_bytes mismatch"
    );

    // Optional fields if present in fixture (currently omitted by export_rkskill.py).
    if let Some(decim) = fixture.get("decimation_ticks").and_then(Value::as_u64) {
        assert_eq!(header.decimation_ticks, decim as u8, "{label}: decimation_ticks mismatch");
    }
    if let Some(max_act) = fixture.get("max_action_rad").and_then(Value::as_f64) {
        assert!(
            (header.max_action_rad - max_act as f32).abs() < 1e-6,
            "{label}: max_action_rad mismatch"
        );
    }
    if let Some(name) = fixture.get("name").and_then(Value::as_str) {
        assert_eq!(header.name_str(), name, "{label}: name mismatch");
    }
}

fn max_abs_err(actual: &[f32], expected: &[f32]) -> f32 {
    assert_eq!(actual.len(), expected.len(), "vector length mismatch");
    actual
        .iter()
        .zip(expected.iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f32, f32::max)
}

#[test]
fn rkskill_mlp_parity_matches_python() {
    let root: Value = serde_json::from_str(PARITY_JSON).expect("parse parity JSON");
    let schema_version = root["schema_version"].as_u64().expect("schema_version") as u16;
    let header_bytes = root["header_bytes"].as_u64().expect("header_bytes") as usize;
    let tol = root["tolerance"].as_f64().expect("tolerance") as f32;
    assert_eq!(header_bytes, SKILL_HEADER_BYTES);

    let mlp = &root["mlp"];
    let view = SkillSlotView::from_blob(MLP_BLOB).expect("MLP SkillSlotView::from_blob");
    assert_header_matches_fixture("mlp", MLP_BLOB, view.header(), mlp, schema_version);
    println!(
        "mlp header: decimation_ticks={}, max_action_rad={}, name={:?}",
        view.header().decimation_ticks,
        view.header().max_action_rad,
        view.header().name_str(),
    );

    let obs = json_f32_vec(&mlp["obs"]);
    let expected_action = json_f32_vec(&mlp["expected_action"]);
    let mut out = vec![0.0_f32; expected_action.len()];

    let eval_hdr = eval_blob_once(MLP_BLOB, &obs, None, &mut out).expect("MLP eval_blob_once");
    assert_eq!(&eval_hdr, view.header());

    let err = max_abs_err(&out, &expected_action);
    println!("mlp max_abs_err = {err:.3e} (tol = {tol:.3e})");
    assert!(
        err < tol,
        "MLP action mismatch: max_abs_err={err:e} >= {tol:e}\n  actual:   {out:?}\n  expected: {expected_action:?}"
    );
}

#[test]
fn rkskill_gru_parity_matches_python() {
    let root: Value = serde_json::from_str(PARITY_JSON).expect("parse parity JSON");
    let schema_version = root["schema_version"].as_u64().expect("schema_version") as u16;
    let header_bytes = root["header_bytes"].as_u64().expect("header_bytes") as usize;
    let tol = root["tolerance"].as_f64().expect("tolerance") as f32;
    assert_eq!(header_bytes, SKILL_HEADER_BYTES);

    let gru = &root["gru"];
    let view = SkillSlotView::from_blob(GRU_BLOB).expect("GRU SkillSlotView::from_blob");
    assert_header_matches_fixture("gru", GRU_BLOB, view.header(), gru, schema_version);
    println!(
        "gru header: decimation_ticks={}, max_action_rad={}, name={:?}",
        view.header().decimation_ticks,
        view.header().max_action_rad,
        view.header().name_str(),
    );

    let mut hidden = json_f32_vec(&gru["initial_hidden"]);
    let steps = gru["steps"].as_array().expect("gru.steps");
    assert_eq!(steps.len(), 2, "expected 2-step GRU rollout");

    for (idx, step) in steps.iter().enumerate() {
        let obs = json_f32_vec(&step["obs"]);
        let expected_action = json_f32_vec(&step["expected_action"]);
        let expected_hidden = json_f32_vec(&step["expected_hidden"]);
        let mut out = vec![0.0_f32; expected_action.len()];

        let eval_hdr = eval_blob_once(GRU_BLOB, &obs, Some(&mut hidden), &mut out)
            .unwrap_or_else(|e| panic!("GRU step {idx} eval_blob_once failed: {e:?}"));
        assert_eq!(&eval_hdr, view.header());

        let act_err = max_abs_err(&out, &expected_action);
        let hid_err = max_abs_err(&hidden, &expected_hidden);
        println!(
            "gru step {idx}: action max_abs_err = {act_err:.3e}, hidden max_abs_err = {hid_err:.3e} (tol = {tol:.3e})"
        );
        assert!(
            act_err < tol,
            "GRU step {idx} action mismatch: max_abs_err={act_err:e} >= {tol:e}\n  actual:   {out:?}\n  expected: {expected_action:?}"
        );
        assert!(
            hid_err < tol,
            "GRU step {idx} hidden mismatch: max_abs_err={hid_err:e} >= {tol:e}\n  actual:   {hidden:?}\n  expected: {expected_hidden:?}"
        );
    }
}
