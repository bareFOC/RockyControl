//! Linux desktop live webcam `CameraFrameProvider` powered by `ffmpeg -f v4l2`.
//!
//! Spawns `ffmpeg` only while the `Camera` page is active (`set_active(true)`),
//! streams compact RGB24 frames (`270x480`, rotated upright for Rocky's vertical mount)
//! over stdout, and terminates cleanly on `set_active(false)` or `Drop`.

use std::io::Read;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;

use rk_ui::{CameraFrameProvider, LumaFrame, Pose20Frame, RgbFrame};

use crate::yolo_pose::YoloPoseDetector;

const CAM_W: u32 = 270;
const CAM_H: u32 = 480;
const FRAME_BYTES: usize = (CAM_W * CAM_H * 3) as usize;

fn pick_video_device() -> Option<String> {
    // Prefer external webcam (/dev/video3) over built-in laptop camera (/dev/video0).
    for dev in ["/dev/video3", "/dev/video2", "/dev/video0"] {
        if std::path::Path::new(dev).exists() {
            return Some(dev.to_string());
        }
    }
    None
}

pub struct DesktopV4l2Camera {
    device: Option<String>,
    active: bool,
    stop: Arc<AtomicBool>,
    child: Arc<Mutex<Option<Child>>>,
    latest: Arc<Mutex<Option<RgbFrame>>>,
    latest_pose: Arc<Mutex<Option<Pose20Frame>>>,
    worker: Option<thread::JoinHandle<()>>,
    hint: Option<String>,
}

impl Default for DesktopV4l2Camera {
    fn default() -> Self {
        let device = pick_video_device();
        let hint = if device.is_none() {
            Some("No V4L2 webcam found (/dev/video*).".to_string())
        } else {
            None
        };
        Self {
            device,
            active: false,
            stop: Arc::new(AtomicBool::new(false)),
            child: Arc::new(Mutex::new(None)),
            latest: Arc::new(Mutex::new(None)),
            latest_pose: Arc::new(Mutex::new(None)),
            worker: None,
            hint,
        }
    }
}

impl DesktopV4l2Camera {
    fn stop_stream(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Ok(mut guard) = self.child.lock()
            && let Some(mut c) = guard.take()
        {
            let _ = c.kill();
            let _ = c.wait();
        }
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
        self.active = false;
    }

    fn start_stream(&mut self) {
        if self.active {
            return;
        }
        let Some(dev) = self.device.clone() else {
            return;
        };
        self.stop.store(false, Ordering::Relaxed);
        let child_res = Command::new("ffmpeg")
            .args([
                "-loglevel",
                "quiet",
                "-f",
                "v4l2",
                "-framerate",
                "15",
                "-i",
                &dev,
                "-vf",
                &format!("transpose=2,scale={CAM_W}:{CAM_H}"),
                "-f",
                "rawvideo",
                "-pix_fmt",
                "rgb24",
                "pipe:1",
            ])
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn();

        let mut proc = match child_res {
            Ok(c) => c,
            Err(e) => {
                self.hint = Some(format!("Failed to start ffmpeg webcam feed: {e}"));
                return;
            }
        };
        let Some(mut stdout) = proc.stdout.take() else {
            let _ = proc.kill();
            self.hint = Some("ffmpeg stdout unavailable.".to_string());
            return;
        };
        if let Ok(mut guard) = self.child.lock() {
            *guard = Some(proc);
        }
        self.hint = None;
        self.active = true;

        let stop = Arc::clone(&self.stop);
        let latest = Arc::clone(&self.latest);
        let latest_pose = Arc::clone(&self.latest_pose);
        self.worker = Some(
            thread::Builder::new()
                .name("rk-v4l2-cam".to_string())
                .spawn(move || {
                    let mut detector = YoloPoseDetector::load_default();
                    let mut buf = vec![0u8; FRAME_BYTES];
                    while !stop.load(Ordering::Relaxed) {
                        if stdout.read_exact(&mut buf).is_err() {
                            break;
                        }
                        let frame = RgbFrame {
                            width: CAM_W,
                            height: CAM_H,
                            rgb: buf.clone(),
                        };
                        if let Some(det) = detector.as_mut() {
                            let pose = det.detect(&frame);
                            if let Ok(mut pslot) = latest_pose.lock() {
                                *pslot = pose;
                            }
                        }
                        if let Ok(mut slot) = latest.lock() {
                            *slot = Some(frame);
                        }
                    }
                })
                .expect("spawn v4l2 thread"),
        );
    }
}

impl Drop for DesktopV4l2Camera {
    fn drop(&mut self) {
        self.stop_stream();
    }
}

impl CameraFrameProvider for DesktopV4l2Camera {
    fn is_available(&self) -> bool {
        self.device.is_some()
    }

    fn permission_hint(&self) -> Option<&str> {
        self.hint.as_deref()
    }

    fn set_active(&mut self, active: bool) {
        if active {
            self.start_stream();
        } else {
            self.stop_stream();
        }
    }

    fn poll_latest_frame(&mut self) -> Option<LumaFrame> {
        let rgb = self.poll_latest_rgb_frame()?;
        let mut y = Vec::with_capacity((rgb.width * rgb.height) as usize);
        for px in rgb.rgb.chunks_exact(3) {
            let luma = (0.299 * px[0] as f32 + 0.587 * px[1] as f32 + 0.114 * px[2] as f32) as u8;
            y.push(luma);
        }
        Some(LumaFrame {
            width: rgb.width,
            height: rgb.height,
            y,
        })
    }

    fn poll_latest_rgb_frame(&mut self) -> Option<RgbFrame> {
        self.latest.lock().ok()?.take()
    }

    fn poll_latest_pose20(&mut self) -> Option<Pose20Frame> {
        self.latest_pose.lock().ok()?.take()
    }
}
