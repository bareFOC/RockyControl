//! JNI bridge implementing `rk_link::DiscoveryProvider` backed by `RockyBleBridge.java`.

#[cfg(target_os = "android")]
use rk_link::DiscoveryProvider;
use rk_link::{
    BoardKind, DEFAULT_DEVICE_STALE_MS, DiscoveredDevice, LinkMedium, PairState, WifiHint,
    evict_stale_devices, sort_discovered_devices,
};

#[derive(Default)]
struct ParsedSnapshot {
    scanning: bool,
    permission_hint: Option<String>,
    pair_state: PairState,
    devices: Vec<DiscoveredDevice>,
}

/// Parses the newline-delimited snapshot emitted by `RockyBleBridge.pollSnapshot()`.
fn parse_snapshot(raw: &str, now_ms: u64) -> ParsedSnapshot {
    let mut out = ParsedSnapshot::default();
    for line in raw.lines() {
        let parts: Vec<&str> = line.split('|').collect();
        match parts.first().copied() {
            Some("SCAN") => {
                out.scanning = parts.get(1).copied() == Some("1");
            }
            Some("PERM") => {
                if let Some(msg) = parts.get(1)
                    && !msg.is_empty()
                {
                    out.permission_hint = Some((*msg).to_string());
                }
            }
            Some("STATE") => {
                let st = parts.get(1).copied().unwrap_or("idle");
                let a1 = parts.get(2).copied().unwrap_or("");
                let a2 = parts.get(3).copied().unwrap_or("");
                let a3 = parts.get(4).copied().unwrap_or("");
                out.pair_state = match st {
                    "scanning" => PairState::Scanning,
                    "ble" => PairState::PairingBle {
                        device_name: a1.to_string(),
                    },
                    "wifi" => PairState::NegotiatingWifi {
                        device_name: a1.to_string(),
                        mode: match a2 {
                            "STA" => WifiHint::Sta,
                            "AP" => WifiHint::Ap,
                            _ => WifiHint::Auto,
                        },
                    },
                    "hotspot" => PairState::JoiningHotspot {
                        ssid: a1.to_string(),
                    },
                    "ready" => PairState::Ready {
                        device_name: a1.to_string(),
                        addr: a2.to_string(),
                        mode: a3.to_string(),
                    },
                    "failed" => PairState::Failed {
                        reason: a1.to_string(),
                        fallback_hint: (!a2.is_empty()).then(|| a2.to_string()),
                    },
                    _ => PairState::Idle,
                };
            }
            Some("DEV") if parts.len() >= 4 => {
                let id = parts[1].to_string();
                let name = parts[2].to_string();
                let rssi_dbm = parts[3].parse::<i8>().ok();
                let board = BoardKind::from_name(&name);
                out.devices.push(DiscoveredDevice {
                    id,
                    name,
                    board,
                    medium: LinkMedium::Ble,
                    rssi_dbm,
                    ipv4: None,
                    ctrl_port: 7777,
                    last_seen_ms: now_ms,
                    remembered: false,
                });
            }
            _ => {}
        }
    }
    evict_stale_devices(&mut out.devices, now_ms, DEFAULT_DEVICE_STALE_MS);
    sort_discovered_devices(&mut out.devices);
    out
}

#[cfg(target_os = "android")]
pub struct AndroidDiscoveryProvider {
    scanning: bool,
    devices: Vec<DiscoveredDevice>,
    pair_state: PairState,
    perm_hint_owned: Option<&'static str>,
    bridge_class: Option<jni::refs::Global<jni::objects::JClass<'static>>>,
}

#[cfg(target_os = "android")]
impl AndroidDiscoveryProvider {
    pub fn new() -> Self {
        Self {
            scanning: false,
            devices: Vec::new(),
            pair_state: PairState::Idle,
            perm_hint_owned: None,
            bridge_class: None,
        }
    }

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
        let cls_name = env.new_string("com.rambros3d.rocky.RockyBleBridge")?;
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

    fn ensure_class(&mut self) -> bool {
        if self.bridge_class.is_some() {
            return true;
        }
        let ctx = ndk_context::android_context();
        let vm = unsafe { jni::JavaVM::from_raw(ctx.vm().cast()) };
        let mut found = None;
        let _ = vm.attach_current_thread(|env| {
            let activity = unsafe { jni::objects::JObject::from_raw(env, ctx.context().cast()) };
            match Self::resolve_bridge_class(env, &activity) {
                Ok(g) => {
                    log::info!("AndroidDiscoveryProvider: loaded RockyBleBridge class");
                    found = Some(g);
                }
                Err(err) => {
                    let _ = env.exception_describe();
                    let _ = env.exception_clear();
                    log::error!("AndroidDiscoveryProvider: loadClass failed: {err:?}");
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
        F: FnOnce(
            &mut jni::Env<'_>,
            &jni::objects::JObject<'_>,
            &jni::objects::JClass<'_>,
        ) -> jni::errors::Result<R>,
    {
        if !self.ensure_class() {
            return None;
        }
        let cls = self.bridge_class.as_ref()?;
        let ctx = ndk_context::android_context();
        let vm = unsafe { jni::JavaVM::from_raw(ctx.vm().cast()) };
        let mut out = None;
        let res = vm.attach_current_thread(|env| {
            let activity = unsafe { jni::objects::JObject::from_raw(env, ctx.context().cast()) };
            match f(env, &activity, cls.as_ref()) {
                Ok(v) => out = Some(v),
                Err(err) => {
                    let _ = env.exception_describe();
                    let _ = env.exception_clear();
                    log::error!("AndroidDiscoveryProvider.{op_name} JNI error: {err:?}");
                }
            }
            std::mem::forget(activity);
            Ok::<(), jni::errors::Error>(())
        });
        if let Err(err) = res {
            log::warn!("AndroidDiscoveryProvider.{op_name} attach error: {err:?}");
        }
        out
    }
}

#[cfg(target_os = "android")]
impl Default for AndroidDiscoveryProvider {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(target_os = "android")]
impl DiscoveryProvider for AndroidDiscoveryProvider {
    fn start_scan(&mut self) {
        self.with_bridge("startScan", |env, act, cls| {
            env.call_static_method(
                cls,
                jni::jni_str!("startScan"),
                jni::jni_sig!("(Landroid/content/Context;)V"),
                &[jni::objects::JValue::Object(act)],
            )?;
            Ok(())
        });
        self.scanning = true;
    }

    fn stop_scan(&mut self) {
        self.with_bridge("stopScan", |env, act, cls| {
            env.call_static_method(
                cls,
                jni::jni_str!("stopScan"),
                jni::jni_sig!("(Landroid/content/Context;)V"),
                &[jni::objects::JValue::Object(act)],
            )?;
            Ok(())
        });
        self.scanning = false;
    }

    fn is_scanning(&self) -> bool {
        self.scanning
    }

    fn devices(&self) -> &[DiscoveredDevice] {
        &self.devices
    }

    fn pair_state(&self) -> &PairState {
        &self.pair_state
    }

    fn request_pair(
        &mut self,
        device_id: &str,
        hint: WifiHint,
        sta_ssid: Option<&str>,
        sta_pass: Option<&str>,
    ) {
        let hint_code: i32 = match hint {
            WifiHint::Auto => 0,
            WifiHint::Ap => 1,
            WifiHint::Sta => 2,
        };
        let dev_id = device_id.to_string();
        let ssid = sta_ssid.unwrap_or("").to_string();
        let pass = sta_pass.unwrap_or("").to_string();
        self.with_bridge("requestPair", |env, act, cls| {
            let j_id = env.new_string(&dev_id)?;
            let j_ssid = env.new_string(&ssid)?;
            let j_pass = env.new_string(&pass)?;
            env.call_static_method(
                cls,
                jni::jni_str!("requestPair"),
                jni::jni_sig!("(Landroid/content/Context;Ljava/lang/String;ILjava/lang/String;Ljava/lang/String;)V"),
                &[
                    jni::objects::JValue::Object(act),
                    jni::objects::JValue::Object(&j_id),
                    jni::objects::JValue::Int(hint_code),
                    jni::objects::JValue::Object(&j_ssid),
                    jni::objects::JValue::Object(&j_pass),
                ],
            )?;
            Ok(())
        });
    }

    fn cancel_pair(&mut self) {
        self.with_bridge("cancelPair", |env, act, cls| {
            env.call_static_method(
                cls,
                jni::jni_str!("cancelPair"),
                jni::jni_sig!("(Landroid/content/Context;)V"),
                &[jni::objects::JValue::Object(act)],
            )?;
            Ok(())
        });
        self.pair_state = PairState::Idle;
    }

    fn poll(&mut self, now_ms: u64) {
        let raw: Option<String> = self.with_bridge("pollSnapshot", |env, _act, cls| {
            let val = env.call_static_method(
                cls,
                jni::jni_str!("pollSnapshot"),
                jni::jni_sig!("()Ljava/lang/String;"),
                &[],
            )?;
            let obj = val.l()?;
            if obj.is_null() {
                return Ok(String::new());
            }
            let jstr = env.cast_local::<jni::objects::JString<'_>>(obj)?;
            Ok(jstr.try_to_string(env)?)
        });
        if let Some(raw) = raw {
            let parsed = parse_snapshot(&raw, now_ms);
            self.scanning = parsed.scanning;
            self.devices = parsed.devices;
            self.pair_state = parsed.pair_state;
            self.perm_hint_owned = match parsed.permission_hint.as_deref() {
                Some(s) if s.contains("Bluetooth permission") => {
                    Some("Grant Nearby devices / Bluetooth permission to discover robots.")
                }
                Some(s) if s.contains("Location permission") => {
                    Some("Grant Location permission for BLE & Wi-Fi robot discovery.")
                }
                Some(s) if s.contains("Turn on Bluetooth") => {
                    Some("Turn on Bluetooth to discover nearby Rocky robots.")
                }
                _ => None,
            };
        }
    }

    fn permission_hint(&self) -> Option<&'static str> {
        self.perm_hint_owned
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_ble_bridge_snapshot() {
        let raw = "SCAN|1\nPERM|\nSTATE|hotspot|Rocky-ESP32S3||\nDEV|53:4B:43:4F:52:C0|ROCKY-ESP32S3-001|-68|1000\n";
        let s = parse_snapshot(raw, 2000);
        assert!(s.scanning);
        assert!(s.permission_hint.is_none());
        assert_eq!(
            s.pair_state,
            PairState::JoiningHotspot {
                ssid: "Rocky-ESP32S3".to_string()
            }
        );
        assert_eq!(s.devices.len(), 1);
        assert_eq!(s.devices[0].board, BoardKind::Esp32S3);
        assert_eq!(s.devices[0].rssi_dbm, Some(-68));
    }
}
