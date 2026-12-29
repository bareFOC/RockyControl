//! BLE GATT provisioning server for ESP32-S3 (`--features wireless`).
//!
//! Uses `trouble-host` on `esp_radio::ble::controller::BleConnector` to expose
//! the shared `rk_fw_core::ble_prov` GATT service (`ROCKY_PROV_SERVICE_UUID`):
//! - **Status char** (`Read` + `Notify`): live `ProvStatus` (mode, state, IPv4, RSSI, ports)
//! - **Command char** (`Write`): `ProvCommand` (`GetStatus`, `StartAp`, `ConnectSta`, `StopWifi`, `RebootDownload`)
//!
//! Mirrors DJI Action/Pocket-style onboarding: connect over BLE, exchange Wi-Fi
//! details, receive the live IPv4 + UDP ports (`:7777` / `:7779`), then run high-rate
//! control & telemetry over Wi-Fi.

#![cfg(feature = "wireless")]

use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Ticker};
use esp_hal::peripherals::BT;
use esp_radio::ble::controller::BleConnector;
use rk_fw_core::ble_prov::{
    PROV_STATUS_MAX_BYTES, ProvCommand, ROCKY_PROV_CMD_CHAR_UUID_BYTES,
    ROCKY_PROV_SERVICE_UUID_BYTES, ROCKY_PROV_STATUS_CHAR_UUID_BYTES,
};
use rk_fw_core::config::USB_SERIAL_ESP32S3;
use trouble_host::prelude::*;

type BleController = ExternalController<BleConnector<'static>, 10>;

const CONNECTIONS_MAX: usize = 1;
const L2CAP_CHANNELS_MAX: usize = 2;

#[gatt_server]
struct RockyProvServer {
    prov_service: RockyProvService,
}

#[gatt_service(uuid = ROCKY_PROV_SERVICE_UUID_BYTES)]
struct RockyProvService {
    #[characteristic(uuid = ROCKY_PROV_STATUS_CHAR_UUID_BYTES, read, notify, value = [0u8; PROV_STATUS_MAX_BYTES])]
    status: [u8; PROV_STATUS_MAX_BYTES],

    #[characteristic(uuid = ROCKY_PROV_CMD_CHAR_UUID_BYTES, write, write_without_response, value = [0u8; 104])]
    command: [u8; 104],
}

#[embassy_executor::task]
async fn ble_prov_task(connector: BleConnector<'static>) -> ! {
    let controller: BleController = ExternalController::new(connector);
    let address = Address::random([0xC0, 0x52, 0x4F, 0x43, 0x4B, 0x53]);
    let mut resources: HostResources<
        BleController,
        DefaultPacketPool,
        CONNECTIONS_MAX,
        L2CAP_CHANNELS_MAX,
    > = HostResources::new();
    let stack = trouble_host::new(controller, &mut resources)
        .set_random_address(address)
        .build();
    let mut runner = stack.runner();
    let mut peripheral = stack.peripheral();

    let server = RockyProvServer::new_with_config(GapConfig::Peripheral(PeripheralConfig {
        name: USB_SERIAL_ESP32S3,
        appearance: &appearance::power_device::GENERIC_POWER_DEVICE,
    }))
    .expect("create RockyProvServer");

    let ble_runner = async {
        loop {
            let _ = runner.run().await;
        }
    };

    let adv_loop = async {
        let mut adv_data = [0u8; 31];
        let adv_len = AdStructure::encode_slice(
            &[
                AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
                AdStructure::CompleteLocalName(USB_SERIAL_ESP32S3.as_bytes()),
            ],
            &mut adv_data,
        )
        .unwrap_or(0);
        // Include the 128-bit provisioning service UUID in scan_data so Android
        // UUID-filtered ScanFilter matches discover ROCKY-ESP32S3-*.
        let mut scan_data = [0u8; 31];
        let scan_len = AdStructure::encode_slice(
            &[AdStructure::CompleteServiceUuids128(&[
                ROCKY_PROV_SERVICE_UUID_BYTES,
            ])],
            &mut scan_data,
        )
        .unwrap_or(0);

        loop {
            // Coex gate: pause BLE advertising while Wi-Fi UDP :7777 is actively streaming.
            if !crate::wifi_net::should_advertise_ble() {
                embassy_time::Timer::after(Duration::from_millis(500)).await;
                continue;
            }
            let Ok(advertiser) = peripheral
                .advertise(
                    &Default::default(),
                    Advertisement::ConnectableScannableUndirected {
                        adv_data: &adv_data[..adv_len],
                        scan_data: &scan_data[..scan_len],
                    },
                )
                .await
            else {
                embassy_time::Timer::after(Duration::from_millis(500)).await;
                continue;
            };

            let Ok(conn) = advertiser.accept().await else {
                continue;
            };
            let Ok(gatt_conn) = conn.with_attribute_server(&server) else {
                continue;
            };

            let mut ticker = Ticker::every(Duration::from_millis(500));
            let mut last_status = [0u8; PROV_STATUS_MAX_BYTES];

            loop {
                match select(gatt_conn.next(), ticker.next()).await {
                    Either::First(GattConnectionEvent::Disconnected { .. }) => break,
                    Either::First(GattConnectionEvent::Gatt { event }) => {
                        if let GattEvent::Write(write_ev) = event {
                            if write_ev.handle() == server.prov_service.command.handle {
                                write_ev.with_data(|_off, data| {
                                    if let Some(cmd) = ProvCommand::decode(data) {
                                        crate::wifi_net::enqueue_command(cmd);
                                    }
                                });
                            }
                            if let Ok(reply) = write_ev.accept() {
                                reply.send().await;
                            }
                        } else if let GattEvent::Read(read_ev) = event {
                            if read_ev.handle() == server.prov_service.status.handle {
                                let mut buf = [0u8; PROV_STATUS_MAX_BYTES];
                                let _ = crate::wifi_net::current_status().encode(&mut buf);
                                let _ = server.set(&server.prov_service.status, &buf);
                            }
                            if let Ok(reply) = read_ev.accept() {
                                reply.send().await;
                            }
                        }
                    }
                    Either::First(_) => {}
                    Either::Second(()) => {
                        let mut buf = [0u8; PROV_STATUS_MAX_BYTES];
                        let _ = crate::wifi_net::current_status().encode(&mut buf);
                        if buf != last_status {
                            last_status = buf;
                            let _ = server
                                .prov_service
                                .status
                                .notify(&gatt_conn, &buf, true)
                                .await;
                        }
                    }
                }
            }
        }
    };

    let _ = join(ble_runner, adv_loop).await;
    loop {
        embassy_time::Timer::after(Duration::from_secs(1)).await;
    }
}

/// Initializes the ESP32-S3 BLE controller and spawns the GATT provisioning task.
pub fn spawn_ble_prov(spawner: &Spawner, bt_peri: BT<'static>) {
    let Ok(connector) = BleConnector::new(bt_peri, Default::default()) else {
        return;
    };
    spawner.spawn(ble_prov_task(connector).expect("spawn ble_prov_task"));
}
