//! Runtime-switchable Wi-Fi AP & STA transport for ESP32-S3 (`--features wireless`).
//!
//! Uses `esp-radio` + `embassy-net` to expose the exact same UDP ports as `rk-rp2350`
//! (`usb_net.rs`) and `rk-link` (`UdpTransport`):
//! - **UDP `:7777`** — `postcard` COBS-framed `HostToMcu` / `McuToHost` (`HOST_LINK_MAILBOX`)
//! - **UDP `:7779`** — `bareboot-passthrough` v1.1 frames + `BUS_LOCAL` diagnostics
//!
//! Mode switches (`StartAp`, `ConnectSta`, `StopWifi`) arrive from the BLE GATT
//! provisioning server (`crate::ble_prov`) via a shared `embassy_sync` channel so
//! the board behaves just like DJI Action/Pocket cameras.

#![cfg(feature = "wireless")]

use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, Ordering};

use critical_section::Mutex;
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_net::udp::{PacketMetadata, UdpMetadata, UdpSocket};
use embassy_net::{Config as NetConfig, Ipv4Address, Ipv4Cidr, Stack, StackResources, StaticConfigV4};
use embassy_time::{Duration, Instant, Ticker, with_timeout};
use esp_hal::peripherals::WIFI;
use esp_radio::wifi::ap::AccessPointConfig;
use esp_radio::wifi::sta::StationConfig;
use esp_radio::wifi::{
    AuthenticationMethodConfig, Config as WifiConfig, Interface, WifiController,
};
use rk_fw_core::ble_prov::{
    ProvCommand, ProvStatus, WIFI_AP_DEFAULT_IPV4, WIFI_AP_DEFAULT_PREFIX_LEN, WIFI_CTRL_UDP_PORT,
    WIFI_MAX_PASS_LEN, WIFI_MAX_SSID_LEN, WIFI_PASSTHROUGH_UDP_PORT, WifiMode, WifiState,
};
use rk_fw_core::config::CONTROL_PERIOD_MS;
use rk_fw_core::transport::{
    HOST_LINK_MAILBOX, decode_udp_host_frame, encode_telemetry_frame,
};
use rk_proto::MAX_COBS_FRAME_BYTES;
use static_cell::StaticCell;

/// Pending Wi-Fi command pushed by BLE GATT (`ble_prov.rs`).
static PENDING_CMD: Mutex<RefCell<Option<ProvCommand>>> = Mutex::new(RefCell::new(None));
static STATUS: Mutex<RefCell<ProvStatus>> = Mutex::new(RefCell::new(ProvStatus::new_idle()));
/// Last UDP `:7777` RX timestamp in ms (`0` = never). Used to gate BLE advertising for coex.
static LAST_UDP_RX_MS: AtomicU32 = AtomicU32::new(0);
const BLE_COEX_IDLE_MS: u32 = 5_000;

pub fn should_advertise_ble() -> bool {
    let last = LAST_UDP_RX_MS.load(Ordering::Relaxed);
    if last == 0 {
        return true;
    }
    let now = Instant::now().as_millis() as u32;
    now.wrapping_sub(last) > BLE_COEX_IDLE_MS
}

pub fn enqueue_command(cmd: ProvCommand) {
    critical_section::with(|cs| {
        *PENDING_CMD.borrow_ref_mut(cs) = Some(cmd);
    });
}

fn take_command() -> Option<ProvCommand> {
    critical_section::with(|cs| PENDING_CMD.borrow_ref_mut(cs).take())
}

pub fn current_status() -> ProvStatus {
    critical_section::with(|cs| *STATUS.borrow_ref(cs))
}

fn set_status(f: impl FnOnce(&mut ProvStatus)) {
    critical_section::with(|cs| f(&mut STATUS.borrow_ref_mut(cs)));
}

fn utf8_str<'a>(buf: &'a [u8], len: u8) -> &'a str {
    let n = (len as usize).min(buf.len());
    core::str::from_utf8(&buf[..n]).unwrap_or("")
}

#[embassy_executor::task]
async fn net_sta_task(mut runner: embassy_net::Runner<'static, Interface>) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn net_ap_task(mut runner: embassy_net::Runner<'static, Interface>) -> ! {
    runner.run().await
}

#[embassy_executor::task(pool_size = 2)]
async fn udp_ctrl_task(stack: Stack<'static>, is_ap: bool) -> ! {
    let mut rx_meta = [PacketMetadata::EMPTY; 4];
    let mut rx_buf = [0u8; 1024];
    let mut tx_meta = [PacketMetadata::EMPTY; 4];
    let mut tx_buf = [0u8; 1024];

    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    if socket.bind(WIFI_CTRL_UDP_PORT).is_err() {
        loop {
            embassy_time::Timer::after(Duration::from_secs(1)).await;
        }
    }

    let mut rx_pkt = [0u8; MAX_COBS_FRAME_BYTES];
    let mut wire_buf = [0u8; MAX_COBS_FRAME_BYTES];
    let mut ticker = Ticker::every(Duration::from_millis(CONTROL_PERIOD_MS));
    let mut active_peer: Option<UdpMetadata> = None;

    loop {
        match select(socket.recv_from(&mut rx_pkt), ticker.next()).await {
            Either::First(Ok((n, meta))) => match decode_udp_host_frame(&rx_pkt[..n]) {
                Ok(cmd) => {
                    LAST_UDP_RX_MS.store(Instant::now().as_millis() as u32, Ordering::Relaxed);
                    active_peer = Some(meta);
                    HOST_LINK_MAILBOX.push_rx_cmd(cmd);
                }
                Err(_) => {
                    HOST_LINK_MAILBOX.record_rx_error();
                }
            },
            Either::First(Err(_)) => {}
            Either::Second(()) => {
                // Keep status IP fresh while STA DHCP is active.
                if !is_ap {
                    if let Some(cfg) = stack.config_v4() {
                        set_status(|st| {
                            if st.mode == WifiMode::Sta {
                                st.ipv4 = cfg.address.address().octets();
                            }
                        });
                    }
                }
                let Some(peer) = active_peer else {
                    continue;
                };
                let Some(telem) = HOST_LINK_MAILBOX.take_tx_telem() else {
                    continue;
                };
                if let Ok(encoded) = encode_telemetry_frame(&telem, &mut wire_buf) {
                    let _ = socket.send_to(encoded, peer).await;
                }
            }
        }
    }
}

#[cfg(feature = "passthrough")]
#[embassy_executor::task(pool_size = 2)]
async fn udp_pt_task(stack: Stack<'static>) -> ! {
    use rk_multibus::passthrough::MAX_FRAME_LEN;

    let mut rx_meta = [PacketMetadata::EMPTY; 4];
    let mut rx_buf = [0u8; 512];
    let mut tx_meta = [PacketMetadata::EMPTY; 4];
    let mut tx_buf = [0u8; 512];

    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    if socket.bind(WIFI_PASSTHROUGH_UDP_PORT).is_err() {
        loop {
            embassy_time::Timer::after(Duration::from_secs(1)).await;
        }
    }

    let mut rx_pkt = [0u8; MAX_FRAME_LEN];
    let mut resp = [0u8; MAX_FRAME_LEN];
    let mut ticker = Ticker::every(Duration::from_millis(50));
    let mut active_peer: Option<UdpMetadata> = None;

    loop {
        match select(socket.recv_from(&mut rx_pkt), ticker.next()).await {
            Either::First(Ok((n, meta))) if n > 0 => {
                active_peer = Some(meta);
                let now_ms = Instant::now().as_millis() as u32;
                let rlen = crate::passthrough::handle_frame(&rx_pkt[..n], now_ms, &mut resp);
                if rlen > 0 {
                    let _ = socket.send_to(&resp[..rlen], meta).await;
                }
            }
            Either::First(_) => {}
            Either::Second(()) => {
                let now_ms = Instant::now().as_millis() as u32;
                if let Some(rlen) = crate::passthrough::poll_watchdog(now_ms, &mut resp) {
                    if let Some(peer) = active_peer {
                        if rlen > 0 {
                            let _ = socket.send_to(&resp[..rlen], peer).await;
                        }
                    }
                }
            }
        }
    }
}

#[embassy_executor::task]
async fn wifi_mgr_task(
    mut controller: WifiController<'static>,
    sta_stack: Stack<'static>,
    ap_stack: Stack<'static>,
) -> ! {
    let mut ticker = Ticker::every(Duration::from_millis(100));
    let mut saved_sta: Option<([u8; WIFI_MAX_SSID_LEN], u8, [u8; WIFI_MAX_PASS_LEN], u8)> = None;

    loop {
        ticker.next().await;

        if let Some(cmd) = take_command() {
            match cmd {
                ProvCommand::GetStatus => {}
                ProvCommand::RebootDownload => {
                    crate::recovery::enter_download_mode_sync();
                }
                ProvCommand::StopWifi => {
                    let _ = controller.disconnect_async().await;
                    set_status(|st| {
                        st.mode = WifiMode::Off;
                        st.state = WifiState::Idle;
                        st.ipv4 = [0; 4];
                        st.rssi = 0;
                        st.ssid_len = 0;
                    });
                    saved_sta = None;
                }
                ProvCommand::StartAp {
                    channel,
                    ssid_len,
                    pass_len,
                    ssid,
                    password,
                } => {
                    saved_sta = None;
                    let ssid_s = utf8_str(&ssid, ssid_len);
                    let pass_s = utf8_str(&password, pass_len);
                    let Ok(ssid_parsed) = ssid_s.try_into() else {
                        set_status(|st| st.state = WifiState::Failed);
                        continue;
                    };
                    let auth = if pass_len >= 8 {
                        match pass_s.try_into() {
                            Ok(pw) => AuthenticationMethodConfig::Wpa2Personal(pw),
                            Err(_) => AuthenticationMethodConfig::Open,
                        }
                    } else {
                        AuthenticationMethodConfig::Open
                    };
                    let ap_cfg = AccessPointConfig::default()
                        .with_ssid(ssid_parsed)
                        .with_channel(channel)
                        .with_authentication(auth);
                    set_status(|st| {
                        st.mode = WifiMode::Ap;
                        st.state = WifiState::Starting;
                        st.ipv4 = WIFI_AP_DEFAULT_IPV4;
                        st.rssi = 0;
                        st.set_ssid(ssid_s);
                    });
                    if controller.set_config(&WifiConfig::AccessPoint(ap_cfg)).is_ok() {
                        set_status(|st| {
                            st.state = WifiState::Connected;
                            if let Some(c) = ap_stack.config_v4() {
                                st.ipv4 = c.address.address().octets();
                            }
                        });
                    } else {
                        set_status(|st| st.state = WifiState::Failed);
                    }
                }
                ProvCommand::ConnectSta {
                    ssid_len,
                    pass_len,
                    ssid,
                    password,
                    ..
                } => {
                    let ssid_s = utf8_str(&ssid, ssid_len);
                    let pass_s = utf8_str(&password, pass_len);
                    saved_sta = Some((ssid, ssid_len, password, pass_len));
                    let Ok(ssid_parsed) = ssid_s.try_into() else {
                        set_status(|st| st.state = WifiState::Failed);
                        continue;
                    };
                    let auth = if pass_len >= 8 {
                        match pass_s.try_into() {
                            Ok(pw) => AuthenticationMethodConfig::Wpa2Personal(pw),
                            Err(_) => AuthenticationMethodConfig::Open,
                        }
                    } else {
                        AuthenticationMethodConfig::Open
                    };
                    let sta_cfg = StationConfig::default()
                        .with_ssid(ssid_parsed)
                        .with_authentication(auth);
                    set_status(|st| {
                        st.mode = WifiMode::Sta;
                        st.state = WifiState::Connecting;
                        st.ipv4 = [0; 4];
                        st.set_ssid(ssid_s);
                    });
                    if controller.set_config(&WifiConfig::Station(sta_cfg)).is_ok() {
                        match with_timeout(Duration::from_secs(8), controller.connect_async()).await
                        {
                            Ok(Ok(_)) => {
                                let rssi = controller.rssi().unwrap_or(0).clamp(-128, 127) as i8;
                                let ip = sta_stack
                                    .config_v4()
                                    .map(|c| c.address.address().octets())
                                    .unwrap_or([0; 4]);
                                set_status(|st| {
                                    st.state = WifiState::Connected;
                                    st.rssi = rssi;
                                    st.ipv4 = ip;
                                });
                            }
                            Ok(Err(_)) | Err(_) => {
                                saved_sta = None;
                                let _ = controller.disconnect_async().await;
                                set_status(|st| {
                                    st.state = WifiState::Failed;
                                    st.rssi = 0;
                                    st.ipv4 = [0; 4];
                                });
                            }
                        }
                    } else {
                        saved_sta = None;
                        set_status(|st| st.state = WifiState::Failed);
                    }
                }
            }
        }

        // Periodic RSSI + IP refresh when in STA mode.
        if let Some((ref _s, _, ref _p, _)) = saved_sta {
            if let Ok(rssi) = controller.rssi() {
                set_status(|st| {
                    if st.mode == WifiMode::Sta {
                        st.rssi = rssi.clamp(-128, 127) as i8;
                        if let Some(c) = sta_stack.config_v4() {
                            st.ipv4 = c.address.address().octets();
                        }
                    }
                });
            }
        }
    }
}

/// Minimal pure-Rust DHCPv4 responder on UDP `:67` for the SoftAP (`192.168.4.1/24`).
/// Required by Android 10–16 `WifiNetworkSpecifier` to complete IP negotiation.
#[embassy_executor::task]
async fn ap_dhcpd_task(stack: Stack<'static>) -> ! {
    let mut rx_meta = [PacketMetadata::EMPTY; 2];
    let mut rx_buf = [0u8; 640];
    let mut tx_meta = [PacketMetadata::EMPTY; 2];
    let mut tx_buf = [0u8; 640];

    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    if socket.bind(67).is_err() {
        loop {
            embassy_time::Timer::after(Duration::from_secs(1)).await;
        }
    }

    let mut pkt = [0u8; 576];
    let mut reply = [0u8; 320];
    let server_ip = WIFI_AP_DEFAULT_IPV4;
    let bcast = UdpMetadata::from(embassy_net::IpEndpoint::new(
        embassy_net::IpAddress::v4(255, 255, 255, 255),
        68,
    ));
    let mut leases: [([u8; 6], u8); 9] = [([0u8; 6], 0); 9];
    let mut next_octet: u8 = 2;

    loop {
        let Ok((n, _meta)) = socket.recv_from(&mut pkt).await else {
            continue;
        };
        if n < 244 || pkt[0] != 1 || pkt[1] != 1 || pkt[2] != 6 {
            continue;
        }
        // Check DHCP magic cookie 99.130.83.99
        if pkt[236..240] != [99, 130, 83, 99] {
            continue;
        }
        let mut msg_type = 0u8;
        let mut idx = 240;
        while idx < n {
            let opt = pkt[idx];
            if opt == 255 {
                break;
            }
            if opt == 0 {
                idx += 1;
                continue;
            }
            if idx + 1 >= n {
                break;
            }
            let len = pkt[idx + 1] as usize;
            if opt == 53 && len == 1 && idx + 2 < n {
                msg_type = pkt[idx + 2];
                break;
            }
            idx += 2 + len;
        }
        let resp_type = match msg_type {
            1 => 2u8, // DISCOVER -> OFFER
            3 => 5u8, // REQUEST -> ACK
            _ => continue,
        };

        let mut mac = [0u8; 6];
        mac.copy_from_slice(&pkt[28..34]);
        let mut assigned = 0u8;
        for (m, ip) in &leases {
            if *m == mac && *ip != 0 {
                assigned = *ip;
                break;
            }
        }
        if assigned == 0 {
            assigned = next_octet;
            let slot = (assigned - 2) as usize % leases.len();
            leases[slot] = (mac, assigned);
            next_octet = if next_octet >= 10 { 2 } else { next_octet + 1 };
        }

        reply.fill(0);
        reply[0] = 2; // BOOTREPLY
        reply[1] = 1; // Ethernet
        reply[2] = 6; // MAC len
        reply[4..8].copy_from_slice(&pkt[4..8]); // xid
        reply[10..12].copy_from_slice(&pkt[10..12]); // flags
        reply[16..20].copy_from_slice(&[server_ip[0], server_ip[1], server_ip[2], assigned]); // yiaddr
        reply[20..24].copy_from_slice(&server_ip); // siaddr
        reply[28..34].copy_from_slice(&mac); // chaddr
        reply[236..240].copy_from_slice(&[99, 130, 83, 99]); // magic cookie
        let opts: [u8; 28] = [
            53, 1, resp_type, // DHCP Message Type
            54, 4, server_ip[0], server_ip[1], server_ip[2], server_ip[3], // Server ID
            51, 4, 0, 0, 14, 16, // Lease time: 3600s
            1, 4, 255, 255, 255, 0, // Subnet mask
            3, 4, server_ip[0], server_ip[1], server_ip[2], server_ip[3], // Router
            255, // END
        ];
        reply[240..240 + opts.len()].copy_from_slice(&opts);
        let total = 240 + opts.len();
        let _ = socket.send_to(&reply[..total], bcast).await;
    }
}

/// Initializes ESP32-S3 Wi-Fi AP/STA controller + `embassy-net` UDP `:7777`/`:7779`.
pub fn spawn_wifi(spawner: &Spawner, wifi_peri: WIFI<'static>) {
    let Ok(controller) = WifiController::new(wifi_peri, Default::default()) else {
        set_status(|st| st.state = WifiState::Failed);
        return;
    };

    let sta_if = Interface::station();
    let ap_if = Interface::access_point();

    static STA_RES: StaticCell<StackResources<4>> = StaticCell::new();
    static AP_RES: StaticCell<StackResources<5>> = StaticCell::new();

    let rng = esp_hal::rng::Rng::new();
    let seed_sta = (rng.random() as u64) << 32 | (rng.random() as u64);
    let seed_ap = (rng.random() as u64) << 32 | (rng.random() as u64);

    let (sta_stack, sta_runner) = embassy_net::new(
        sta_if,
        NetConfig::dhcpv4(Default::default()),
        STA_RES.init(StackResources::new()),
        seed_sta,
    );
    let ap_ip = Ipv4Cidr::new(
        Ipv4Address::new(
            WIFI_AP_DEFAULT_IPV4[0],
            WIFI_AP_DEFAULT_IPV4[1],
            WIFI_AP_DEFAULT_IPV4[2],
            WIFI_AP_DEFAULT_IPV4[3],
        ),
        WIFI_AP_DEFAULT_PREFIX_LEN,
    );
    let (ap_stack, ap_runner) = embassy_net::new(
        ap_if,
        NetConfig::ipv4_static(StaticConfigV4 {
            address: ap_ip,
            gateway: Some(ap_ip.address()),
            dns_servers: Default::default(),
        }),
        AP_RES.init(StackResources::new()),
        seed_ap,
    );

    spawner.spawn(net_sta_task(sta_runner).expect("spawn net_sta_task"));
    spawner.spawn(net_ap_task(ap_runner).expect("spawn net_ap_task"));
    spawner.spawn(udp_ctrl_task(sta_stack, false).expect("spawn sta udp_ctrl_task"));
    spawner.spawn(udp_ctrl_task(ap_stack, true).expect("spawn ap udp_ctrl_task"));
    spawner.spawn(ap_dhcpd_task(ap_stack).expect("spawn ap_dhcpd_task"));
    #[cfg(feature = "passthrough")]
    {
        spawner.spawn(udp_pt_task(sta_stack).expect("spawn sta udp_pt_task"));
        spawner.spawn(udp_pt_task(ap_stack).expect("spawn ap udp_pt_task"));
    }
    spawner.spawn(wifi_mgr_task(controller, sta_stack, ap_stack).expect("spawn wifi_mgr_task"));
}
