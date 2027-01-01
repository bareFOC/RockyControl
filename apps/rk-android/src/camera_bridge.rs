//! JNI bridge implementing `rk_ui::CameraFrameProvider` backed by `RockyCameraBridge.java`.

use rk_ui::LumaFrame;
#[cfg(target_os = "android")]
use rk_ui::CameraFrameProvider;

/// Parses packed `[w_lo, w_hi, h_lo, h_hi, y_bytes...]` emitted by
/// `RockyCameraBridge.pollLatestFrame()`.
fn parse_packed_luma_frame(bytes: &[u8]) -> Option<LumaFrame> {
    if bytes.len() < 4 {
        return None;
    }
    let width = u16::from_le_bytes([bytes[0], bytes[1]]) as u32;
    let height = u16::from_le_bytes([bytes[2], bytes[3]]) as u32;
    if width == 0 || height == 0 {
        return None;
    }
    let expected = width.checked_mul(height)? as usize;
    if bytes.len() < 4 + expected {
        return None;
    }
    Some(LumaFrame {
        width,
        height,
        y: bytes[4..4 + expected].to_vec(),
    })
}

/// Initializes `RockyCameraBridge` with the current `android.app.Activity`.
#[cfg(target_os = "android")]
pub fn init(app: &winit::platform::android::activity::AndroidApp) {
    let ctx = ndk_context::android_context();
    let vm = unsafe { jni::JavaVM::from_raw(ctx.vm().cast()) };
    let activity_ptr = app.activity_as_ptr();
    let res = vm.attach_current_thread(|env| {
        let activity = unsafe { jni::objects::JObject::from_raw(env, activity_ptr.cast()) };
        match resolve_bridge_class(env, &activity) {
            Ok(cls) => {
                let cls_ref: &jni::objects::JClass<'_> = cls.as_ref();
                if let Err(err) = env.call_static_method(
                    cls_ref,
                    jni::jni_str!("init"),
                    jni::jni_sig!("(Landroid/app/Activity;)V"),
                    &[jni::objects::JValue::Object(&activity)],
                ) {
                    let _ = env.exception_describe();
                    let _ = env.exception_clear();
                    log::error!("camera_bridge::init JNI call failed: {err:?}");
                }
            }
            Err(err) => {
                let _ = env.exception_describe();
                let _ = env.exception_clear();
                log::error!("camera_bridge::init loadClass failed: {err:?}");
            }
        }
        std::mem::forget(activity);
        Ok::<(), jni::errors::Error>(())
    });
    if let Err(err) = res {
        log::warn!("camera_bridge::init attach error: {err:?}");
    }
}

#[cfg(target_os = "android")]
fn resolve_bridge_class<'a>(
    env: &mut jni::Env<'a>,
    activity: &jni::objects::JObject<'_>,
) -> jni::errors::Result<jni::refs::Global<jni::objects::JClass<'static>>> {
    // On native-attached threads, FindClass uses the system classloader which
    // cannot see app classes in classes.dex. Load via Activity.getClassLoader().
    let loader_val = env.call_method(
        activity,
        jni::jni_str!("getClassLoader"),
        jni::jni_sig!("()Ljava/lang/ClassLoader;"),
        &[],
    )?;
    let loader = loader_val.l()?;
    let cls_name = env.new_string("com.rambros3d.rocky.RockyCameraBridge")?;
    let cls_obj = env
        .call_method(
            &loader,
            jni::jni_str!("loadClass"),
            jni::jni_sig!("(Ljava/lang/String;)Ljava/lang/Class;"),
            &[jni::objects::JValue::Object(&cls_name)],
        )?
        .l()?;
    let jcls = env.cast_local::<jni::objects::JClass<'_>>(cls_obj)?;
    let global = env.new_global_ref(&jcls)?;
    Ok(global)
}

#[cfg(target_os = "android")]
const POLL_INTERVAL: std::time::Duration = std::time::Duration::from_millis(66); // ~15 Hz

#[cfg(target_os = "android")]
const HINT_INTERVAL: std::time::Duration = std::time::Duration::from_millis(500);

#[cfg(target_os = "android")]
pub struct AndroidCameraProvider {
    bridge_class: Option<jni::refs::Global<jni::objects::JClass<'static>>>,
    has_permission: bool,
    perm_hint: Option<String>,
    active: bool,
    last_poll: Option<std::time::Instant>,
    last_hint_poll: Option<std::time::Instant>,
}

#[cfg(target_os = "android")]
impl AndroidCameraProvider {
    pub fn new() -> Self {
        let mut this = Self {
            bridge_class: None,
            has_permission: false,
            perm_hint: None,
            active: false,
            last_poll: None,
            last_hint_poll: None,
        };
        this.refresh_permission_hint();
        this
    }

    fn ensure_class(&mut self) -> bool {
        if self.bridge_class.is_some() {
            return true;
        }
        let ctx = ndk_context::android_context();
        let vm = unsafe { jni::JavaVM::from_raw(ctx.vm().cast()) };
        let mut found = None;
        let _ = vm.attach_current_thread(|env| {
            let activity = unsafe { jni::objects::JObject::from_raw(env, ctx.context().cast()) };
            match resolve_bridge_class(env, &activity) {
                Ok(g) => {
                    log::info!("AndroidCameraProvider: loaded RockyCameraBridge class");
                    found = Some(g);
                }
                Err(err) => {
                    let _ = env.exception_describe();
                    let _ = env.exception_clear();
                    log::error!("AndroidCameraProvider: loadClass failed: {err:?}");
                }
            }
            std::mem::forget(activity);
            Ok::<(), jni::errors::Error>(())
        });
        if found.is_some() {
            self.bridge_class = found;
            true
        } else {
            false
        }
    }

    fn with_bridge<F, R>(&mut self, op_name: &str, f: F) -> Option<R>
    where
        F: FnOnce(&mut jni::Env<'_>, &jni::objects::JClass<'_>) -> jni::errors::Result<R>,
    {
        if !self.ensure_class() {
            return None;
        }
        let cls = self.bridge_class.as_ref()?;
        let ctx = ndk_context::android_context();
        let vm = unsafe { jni::JavaVM::from_raw(ctx.vm().cast()) };
        let mut out = None;
        let res = vm.attach_current_thread(|env| {
            match f(env, cls.as_ref()) {
                Ok(v) => out = Some(v),
                Err(err) => {
                    let _ = env.exception_describe();
                    let _ = env.exception_clear();
                    log::error!("AndroidCameraProvider.{op_name} JNI error: {err:?}");
                }
            }
            Ok::<(), jni::errors::Error>(())
        });
        if let Err(err) = res {
            log::warn!("AndroidCameraProvider.{op_name} attach error: {err:?}");
        }
        out
    }

    fn refresh_permission_hint(&mut self) {
        let granted: Option<bool> = self.with_bridge("hasCameraPermission", |env, cls| {
            let val = env.call_static_method(
                cls,
                jni::jni_str!("hasCameraPermission"),
                jni::jni_sig!("()Z"),
                &[],
            )?;
            Ok(val.z()?)
        });
        if let Some(g) = granted {
            self.has_permission = g;
        }
        let hint: Option<Option<String>> = self.with_bridge("getPermissionHint", |env, cls| {
            let val = env.call_static_method(
                cls,
                jni::jni_str!("getPermissionHint"),
                jni::jni_sig!("()Ljava/lang/String;"),
                &[],
            )?;
            let obj = val.l()?;
            if obj.is_null() {
                return Ok(None);
            }
            let jstr = env.cast_local::<jni::objects::JString<'_>>(obj)?;
            Ok(Some(jstr.try_to_string(env)?))
        });
        if let Some(h) = hint {
            self.perm_hint = h;
        }
        self.last_hint_poll = Some(std::time::Instant::now());
    }
}

#[cfg(target_os = "android")]
impl Default for AndroidCameraProvider {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(target_os = "android")]
impl CameraFrameProvider for AndroidCameraProvider {
    fn is_available(&self) -> bool {
        self.has_permission
    }

    fn permission_hint(&self) -> Option<&str> {
        self.perm_hint.as_deref()
    }

    fn request_permission(&mut self) {
        self.with_bridge("requestCameraPermission", |env, cls| {
            env.call_static_method(
                cls,
                jni::jni_str!("requestCameraPermission"),
                jni::jni_sig!("()V"),
                &[],
            )?;
            Ok(())
        });
        self.refresh_permission_hint();
    }

    fn set_active(&mut self, active: bool) {
        if self.active == active {
            return;
        }
        self.active = active;
        self.with_bridge("setActive", |env, cls| {
            env.call_static_method(
                cls,
                jni::jni_str!("setActive"),
                jni::jni_sig!("(Z)V"),
                &[jni::objects::JValue::Bool(active)],
            )?;
            Ok(())
        });
        self.refresh_permission_hint();
    }

    fn poll_latest_frame(&mut self) -> Option<LumaFrame> {
        let now = std::time::Instant::now();
        if self
            .last_hint_poll
            .is_none_or(|t| now.duration_since(t) >= HINT_INTERVAL)
        {
            self.refresh_permission_hint();
        }
        if !self.active {
            return None;
        }
        if self
            .last_poll
            .is_some_and(|t| now.duration_since(t) < POLL_INTERVAL)
        {
            return None;
        }
        self.last_poll = Some(now);

        let raw: Option<Vec<u8>> = self.with_bridge("pollLatestFrame", |env, cls| {
            let val = env.call_static_method(
                cls,
                jni::jni_str!("pollLatestFrame"),
                jni::jni_sig!("()[B"),
                &[],
            )?;
            let obj = val.l()?;
            if obj.is_null() {
                return Ok(Vec::new());
            }
            let jarr = env.cast_local::<jni::objects::JByteArray<'_>>(obj)?;
            env.convert_byte_array(jarr)
        });
        raw.and_then(|bytes| parse_packed_luma_frame(&bytes))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_packed_luma_frame() {
        let bytes = vec![2, 0, 3, 0, 10, 20, 30, 40, 50, 60];
        let f = parse_packed_luma_frame(&bytes).expect("valid frame");
        assert_eq!(f.width, 2);
        assert_eq!(f.height, 3);
        assert_eq!(f.y, vec![10, 20, 30, 40, 50, 60]);
    }

    #[test]
    fn rejects_short_or_empty_luma_frame() {
        assert!(parse_packed_luma_frame(&[]).is_none());
        assert!(parse_packed_luma_frame(&[0, 0, 2, 0]).is_none());
        assert!(parse_packed_luma_frame(&[2, 0, 2, 0, 1, 2, 3]).is_none());
    }
}
