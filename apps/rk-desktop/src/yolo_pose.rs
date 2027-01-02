//! Native ONNX Runtime detector for Rocky Mk1's 20-keypoint YOLO11n-Pose model.
//!
//! Runs completely off the UI thread (inside the V4L2 camera worker thread) so egui
//! stays locked at 60 Hz. Gracefully returns `None` if `rocky_pose.onnx` is missing.

use std::path::PathBuf;
use std::time::Instant;

use ort::session::Session;
use ort::value::Tensor;
use rk_ui::{POSE20_COUNT, Pose20Frame, RgbFrame};

const IMG_SIZE: usize = 640;
const CONF_THRESH: f32 = 0.35;

fn find_model_path() -> Option<PathBuf> {
    if let Ok(raw) = std::env::var("ROCKY_POSE_ONNX") {
        let p = PathBuf::from(raw);
        if p.exists() {
            return Some(p);
        }
    }
    let mut candidates = vec![
        PathBuf::from("training/vision_pose/rocky_pose.onnx"),
        PathBuf::from("../training/vision_pose/rocky_pose.onnx"),
        PathBuf::from("../../training/vision_pose/rocky_pose.onnx"),
    ];
    if let Ok(exe) = std::env::current_exe()
        && let Some(dir) = exe.parent()
    {
        candidates.push(dir.join("rocky_pose.onnx"));
        if let Some(root) = dir.parent().and_then(|p| p.parent()) {
            candidates.push(root.join("training/vision_pose/rocky_pose.onnx"));
        }
    }
    candidates.into_iter().find(|p| p.exists())
}

pub struct YoloPoseDetector {
    session: Session,
    input_name: String,
    chw_buf: Vec<f32>,
}

impl YoloPoseDetector {
    pub fn load_default() -> Option<Self> {
        let path = find_model_path()?;
        let env = match ort::init().with_name("rocky_pose").build() {
            Ok(e) => e,
            Err(e) => {
                eprintln!("[rk-desktop] failed to init ORT environment: {e}");
                return None;
            }
        };
        let session = match Session::builder(&env) {
            Ok(mut b) => match b.commit_from_file(&path) {
                Ok(s) => s,
                Err(e) => {
                    eprintln!("[rk-desktop] failed to load {}: {e}", path.display());
                    return None;
                }
            },
            Err(e) => {
                eprintln!("[rk-desktop] failed to build ORT session: {e}");
                return None;
            }
        };
        let input_name = session
            .inputs()
            .first()
            .map(|i| i.name().to_string())
            .unwrap_or_else(|| "images".to_string());
        eprintln!("[rk-desktop] YOLO11n-Pose loaded from {}", path.display());
        Some(Self {
            session,
            input_name,
            chw_buf: vec![114.0 / 255.0; 3 * IMG_SIZE * IMG_SIZE],
        })
    }

    pub fn detect(&mut self, frame: &RgbFrame) -> Option<Pose20Frame> {
        let w = frame.width as usize;
        let h = frame.height as usize;
        if w == 0 || h == 0 || frame.rgb.len() < w * h * 3 {
            return None;
        }

        // Letterbox resize (bilinear-free nearest/fast) into preallocated CHW float32 buffer.
        let scale = (IMG_SIZE as f32 / w as f32).min(IMG_SIZE as f32 / h as f32);
        let nw = ((w as f32 * scale).round() as usize).clamp(1, IMG_SIZE);
        let nh = ((h as f32 * scale).round() as usize).clamp(1, IMG_SIZE);
        let pad_x = (IMG_SIZE - nw) / 2;
        let pad_y = (IMG_SIZE - nh) / 2;

        let plane = IMG_SIZE * IMG_SIZE;
        self.chw_buf.fill(114.0 / 255.0);
        let inv_255 = 1.0_f32 / 255.0;
        for dy in 0..nh {
            let sy = ((dy as f32 + 0.5) / scale).floor().clamp(0.0, (h - 1) as f32) as usize;
            let dst_row = (pad_y + dy) * IMG_SIZE + pad_x;
            for dx in 0..nw {
                let sx = ((dx as f32 + 0.5) / scale).floor().clamp(0.0, (w - 1) as f32) as usize;
                let src = (sy * w + sx) * 3;
                let dst = dst_row + dx;
                self.chw_buf[dst] = frame.rgb[src] as f32 * inv_255;
                self.chw_buf[plane + dst] = frame.rgb[src + 1] as f32 * inv_255;
                self.chw_buf[2 * plane + dst] = frame.rgb[src + 2] as f32 * inv_255;
            }
        }

        let t0 = Instant::now();
        let tensor = Tensor::from_array(([1usize, 3, IMG_SIZE, IMG_SIZE], self.chw_buf.clone())).ok()?;
        let outputs = self
            .session
            .run(ort::inputs![self.input_name.as_str() => tensor])
            .ok()?;
        let (shape, data) = outputs[0].try_extract_tensor::<f32>().ok()?;
        let latency_ms = t0.elapsed().as_secs_f32() * 1000.0;

        // Ultralytics pose output: [1, 4 + 1 + 3*K, N]
        if shape.len() != 3 {
            return None;
        }
        let channels = shape[1] as usize;
        let num_preds = shape[2] as usize;
        let needed_channels = 5 + POSE20_COUNT * 3;
        if channels < needed_channels || num_preds == 0 || data.len() < channels * num_preds {
            return None;
        }

        let score_offset = 4 * num_preds;
        let mut best_idx = 0usize;
        let mut best_conf = 0.0_f32;
        for i in 0..num_preds {
            let s = data[score_offset + i];
            if s > best_conf {
                best_conf = s;
                best_idx = i;
            }
        }
        if best_conf < CONF_THRESH {
            return None;
        }

        let cx = data[best_idx];
        let cy = data[num_preds + best_idx];
        let bw = data[2 * num_preds + best_idx];
        let bh = data[3 * num_preds + best_idx];
        let px = pad_x as f32;
        let py = pad_y as f32;
        let bbox = [
            (cx - bw * 0.5 - px) / scale,
            (cy - bh * 0.5 - py) / scale,
            (cx + bw * 0.5 - px) / scale,
            (cy + bh * 0.5 - py) / scale,
        ];

        let mut kpts = [(0.0_f32, 0.0_f32, 0.0_f32); POSE20_COUNT];
        for k in 0..POSE20_COUNT {
            let base = (5 + k * 3) * num_preds + best_idx;
            let kx = (data[base] - px) / scale;
            let ky = (data[base + num_preds] - py) / scale;
            let kc = data[base + 2 * num_preds];
            kpts[k] = (kx, ky, kc);
        }

        Some(Pose20Frame {
            width: frame.width,
            height: frame.height,
            conf: best_conf,
            bbox,
            kpts,
            latency_ms,
        })
    }
}
