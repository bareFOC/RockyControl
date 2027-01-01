package com.rambros3d.rocky;

import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothGatt;
import android.bluetooth.BluetoothGattCallback;
import android.bluetooth.BluetoothGattCharacteristic;
import android.bluetooth.BluetoothGattDescriptor;
import android.bluetooth.BluetoothGattService;
import android.bluetooth.BluetoothManager;
import android.bluetooth.BluetoothProfile;
import android.bluetooth.le.BluetoothLeScanner;
import android.bluetooth.le.ScanCallback;
import android.bluetooth.le.ScanFilter;
import android.bluetooth.le.ScanResult;
import android.bluetooth.le.ScanSettings;
import android.content.Context;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.net.ConnectivityManager;
import android.net.Network;
import android.net.NetworkCapabilities;
import android.net.NetworkRequest;
import android.net.wifi.WifiInfo;
import android.net.wifi.WifiManager;
import android.net.wifi.WifiNetworkSpecifier;
import android.os.Build;
import android.os.Handler;
import android.os.Looper;
import android.os.ParcelUuid;
import android.util.Log;

import java.nio.charset.StandardCharsets;
import java.util.Collections;
import java.util.Map;
import java.util.UUID;
import java.util.concurrent.ConcurrentHashMap;

/**
 * Minimal BLE provisioning + WifiNetworkSpecifier bridge for Rocky Studio Android.
 *
 * Uses the exact shared contract from firmware-humanoid/rk-fw-core/src/ble_prov.rs:
 *   Service: 524b5333-0001-4d43-5501-524f434b5900
 *   Status:  524b5333-0002-4d43-5501-524f434b5900
 *   Cmd:     524b5333-0003-4d43-5501-524f434b5900
 */
public final class RockyBleBridge {
    private static final String TAG = "RockyBleBridge";

    private static final UUID SERVICE_UUID = UUID.fromString("524b5333-0001-4d43-5501-524f434b5900");
    private static final UUID STATUS_UUID  = UUID.fromString("524b5333-0002-4d43-5501-524f434b5900");
    private static final UUID CMD_UUID     = UUID.fromString("524b5333-0003-4d43-5501-524f434b5900");
    private static final UUID CCCD_UUID    = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb");

    private static final String DEFAULT_AP_SSID = "Rocky-ESP32S3";
    private static final String DEFAULT_AP_PASS = "rocky1234";
    private static final int DEFAULT_AP_CHANNEL = 6;
    private static final long SCAN_TIMEOUT_MS = 8000L;
    private static final long STA_TIMEOUT_MS = 8000L;

    private static final Handler MAIN = new Handler(Looper.getMainLooper());
    private static final Map<String, DevEntry> DEVICES = new ConcurrentHashMap<>();

    private static volatile boolean sScanning = false;
    private static volatile String sState = "idle";
    private static volatile String sArg1 = "";
    private static volatile String sArg2 = "";
    private static volatile String sArg3 = "";

    private static Context sAppCtx;
    private static BluetoothLeScanner sScanner;
    private static BluetoothGatt sGatt;
    private static BluetoothGattCharacteristic sStatusChar;
    private static BluetoothGattCharacteristic sCmdChar;
    private static ConnectivityManager.NetworkCallback sNetCb;

    private static String sTargetName = "";
    private static int sHintMode = 0; // 0=Auto, 1=Ap, 2=Sta
    private static String sStaSsid = "";
    private static String sStaPass = "";
    private static boolean sTriedSta = false;
    private static boolean sSentWifiCmd = false;
    private static Runnable sScanStopRunnable;
    private static Runnable sStaTimeoutRunnable;

    private static final class DevEntry {
        final String id;
        final String name;
        volatile int rssi;
        volatile long lastSeenMs;

        DevEntry(String id, String name, int rssi, long lastSeenMs) {
            this.id = id;
            this.name = name;
            this.rssi = rssi;
            this.lastSeenMs = lastSeenMs;
        }
    }

    private RockyBleBridge() {}

    private static Context appCtx(Context ctx) {
        if (sAppCtx == null && ctx != null) {
            sAppCtx = ctx.getApplicationContext();
        }
        return sAppCtx;
    }

    private static void setState(String state, String a1, String a2, String a3) {
        sState = state;
        sArg1 = a1 == null ? "" : a1;
        sArg2 = a2 == null ? "" : a2;
        sArg3 = a3 == null ? "" : a3;
        Log.i(TAG, "STATE: " + state + " | " + sArg1 + " | " + sArg2 + " | " + sArg3);
    }

    public static String permissionHint(Context ctx) {
        Context c = appCtx(ctx);
        if (c == null) return "Android context unavailable";
        if (Build.VERSION.SDK_INT >= 31) {
            if (c.checkSelfPermission("android.permission.BLUETOOTH_SCAN") != PackageManager.PERMISSION_GRANTED
                    || c.checkSelfPermission("android.permission.BLUETOOTH_CONNECT") != PackageManager.PERMISSION_GRANTED) {
                return "Grant Nearby devices / Bluetooth permission to discover robots.";
            }
        }
        if (c.checkSelfPermission("android.permission.ACCESS_FINE_LOCATION") != PackageManager.PERMISSION_GRANTED) {
            return "Grant Location permission for BLE & Wi-Fi robot discovery.";
        }
        BluetoothManager bm = (BluetoothManager) c.getSystemService(Context.BLUETOOTH_SERVICE);
        BluetoothAdapter ad = bm != null ? bm.getAdapter() : null;
        if (ad == null || !ad.isEnabled()) {
            return "Turn on Bluetooth to discover nearby Rocky robots.";
        }
        return null;
    }

    public static void startScan(Context ctx) {
        Context c = appCtx(ctx);
        if (c == null) return;
        String hint = permissionHint(c);
        if (hint != null) {
            Log.w(TAG, "startScan blocked: " + hint);
            return;
        }
        MAIN.post(() -> {
            stopScanInternal();
            BluetoothManager bm = (BluetoothManager) c.getSystemService(Context.BLUETOOTH_SERVICE);
            BluetoothAdapter ad = bm != null ? bm.getAdapter() : null;
            if (ad == null || !ad.isEnabled()) return;
            sScanner = ad.getBluetoothLeScanner();
            if (sScanner == null) return;

            ScanSettings settings = new ScanSettings.Builder()
                    .setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY)
                    .build();
            ScanFilter uuidFilter = new ScanFilter.Builder()
                    .setServiceUuid(new ParcelUuid(SERVICE_UUID))
                    .build();
            try {
                // Pass the 128-bit provisioning service UUID filter so Android 12-16
                // allows scanning even when system Location toggle is off.
                sScanner.startScan(Collections.singletonList(uuidFilter), settings, SCAN_CB);
                sScanning = true;
                if ("idle".equals(sState) || "failed".equals(sState)) {
                    setState("scanning", "", "", "");
                }
                sScanStopRunnable = RockyBleBridge::stopScanInternal;
                MAIN.postDelayed(sScanStopRunnable, SCAN_TIMEOUT_MS);
                Log.i(TAG, "BLE scan started (" + uuidFilter.getServiceUuid() + " / ROCKY-*)");
            } catch (Exception e) {
                Log.e(TAG, "startScan failed", e);
                sScanning = false;
            }
        });
    }

    public static void stopScan(Context ctx) {
        appCtx(ctx);
        MAIN.post(RockyBleBridge::stopScanInternal);
    }

    private static void stopScanInternal() {
        if (sScanStopRunnable != null) {
            MAIN.removeCallbacks(sScanStopRunnable);
            sScanStopRunnable = null;
        }
        if (sScanning && sScanner != null) {
            try {
                sScanner.stopScan(SCAN_CB);
            } catch (Exception e) {
                Log.w(TAG, "stopScan error: " + e.getMessage());
            }
        }
        sScanning = false;
        if ("scanning".equals(sState)) {
            setState("idle", "", "", "");
        }
    }

    private static final ScanCallback SCAN_CB = new ScanCallback() {
        @Override
        public void onScanResult(int callbackType, ScanResult result) {
            if (result == null || result.getDevice() == null) return;
            String name = result.getDevice().getName();
            if (name == null && result.getScanRecord() != null) {
                name = result.getScanRecord().getDeviceName();
            }
            boolean hasService = false;
            if (result.getScanRecord() != null && result.getScanRecord().getServiceUuids() != null) {
                for (ParcelUuid pu : result.getScanRecord().getServiceUuids()) {
                    if (SERVICE_UUID.equals(pu.getUuid())) {
                        hasService = true;
                        break;
                    }
                }
            }
            if (!hasService && (name == null || !name.toUpperCase().startsWith("ROCKY-"))) {
                return;
            }
            String id = result.getDevice().getAddress();
            String dispName = (name != null && !name.isEmpty()) ? name : id;
            long now = System.currentTimeMillis();
            DevEntry prev = DEVICES.get(id);
            if (prev == null) {
                Log.i(TAG, "DISCOVERED: name=" + dispName + " id=" + id + " rssi=" + result.getRssi());
            }
            DEVICES.put(id, new DevEntry(id, dispName, result.getRssi(), now));
        }

        @Override
        public void onScanFailed(int errorCode) {
            Log.e(TAG, "BLE scan failed: code=" + errorCode);
            sScanning = false;
        }
    };

    public static void requestPair(Context ctx, String deviceId, int hintMode, String staSsid, String staPass) {
        Context c = appCtx(ctx);
        if (c == null || deviceId == null || deviceId.isEmpty()) return;
        MAIN.post(() -> {
            stopScanInternal();
            closeGattInternal();
            releaseNetworkInternal(c);

            sHintMode = hintMode;
            sStaSsid = staSsid == null ? "" : staSsid;
            sStaPass = staPass == null ? "" : staPass;
            sTriedSta = false;
            sSentWifiCmd = false;

            DevEntry entry = DEVICES.get(deviceId);
            sTargetName = entry != null ? entry.name : deviceId;
            setState("ble", sTargetName, "", "");

            BluetoothManager bm = (BluetoothManager) c.getSystemService(Context.BLUETOOTH_SERVICE);
            BluetoothAdapter ad = bm != null ? bm.getAdapter() : null;
            if (ad == null || !ad.isEnabled()) {
                setState("failed", "Bluetooth is disabled", "Turn on Bluetooth and retry.", "");
                return;
            }
            try {
                BluetoothDevice dev = ad.getRemoteDevice(deviceId);
                Log.i(TAG, "Connecting GATT to " + sTargetName + " (" + deviceId + ")");
                sGatt = dev.connectGatt(c, false, GATT_CB, BluetoothDevice.TRANSPORT_LE);
            } catch (Exception e) {
                Log.e(TAG, "connectGatt failed", e);
                setState("failed", e.getMessage(), "Check robot power and proximity.", "");
            }
        });
    }

    public static void cancelPair(Context ctx) {
        Context c = appCtx(ctx);
        MAIN.post(() -> {
            if (sStaTimeoutRunnable != null) {
                MAIN.removeCallbacks(sStaTimeoutRunnable);
                sStaTimeoutRunnable = null;
            }
            closeGattInternal();
            if (c != null) releaseNetworkInternal(c);
            setState("idle", "", "", "");
        });
    }

    public static void releaseNetwork(Context ctx) {
        Context c = appCtx(ctx);
        MAIN.post(() -> {
            if (c != null) releaseNetworkInternal(c);
        });
    }

    private static void closeGattInternal() {
        if (sGatt != null) {
            try {
                sGatt.close();
            } catch (Exception ignored) {}
            sGatt = null;
        }
        sStatusChar = null;
        sCmdChar = null;
    }

    private static void releaseNetworkInternal(Context c) {
        ConnectivityManager cm = (ConnectivityManager) c.getSystemService(Context.CONNECTIVITY_SERVICE);
        if (cm != null) {
            try {
                cm.bindProcessToNetwork(null);
            } catch (Exception ignored) {}
            if (sNetCb != null) {
                try {
                    cm.unregisterNetworkCallback(sNetCb);
                } catch (Exception ignored) {}
                sNetCb = null;
            }
        }
    }

    private static final BluetoothGattCallback GATT_CB = new BluetoothGattCallback() {
        @Override
        public void onConnectionStateChange(BluetoothGatt gatt, int status, int newState) {
            Log.i(TAG, "GATT_STATE: status=" + status + " newState=" + newState);
            if (status == BluetoothGatt.GATT_SUCCESS && newState == BluetoothProfile.STATE_CONNECTED) {
                // Mandatory: request MTU 247 BEFORE discoverServices so >20B writes succeed.
                boolean ok = gatt.requestMtu(247);
                Log.i(TAG, "requestMtu(247) queued=" + ok);
                if (!ok) {
                    gatt.discoverServices();
                }
            } else if (newState == BluetoothProfile.STATE_DISCONNECTED) {
                if (!"ready".equals(sState) && !"hotspot".equals(sState) && !"idle".equals(sState)) {
                    setState("failed", "BLE disconnected (status=" + status + ")", "Retry pairing near robot.", "");
                }
                closeGattInternal();
            }
        }

        @Override
        public void onMtuChanged(BluetoothGatt gatt, int mtu, int status) {
            Log.i(TAG, "MTU_CHANGED: mtu=" + mtu + " status=" + status);
            gatt.discoverServices();
        }

        @Override
        public void onServicesDiscovered(BluetoothGatt gatt, int status) {
            Log.i(TAG, "SERVICES: status=" + status);
            if (status != BluetoothGatt.GATT_SUCCESS) {
                setState("failed", "GATT service discovery failed (" + status + ")", "Retry pairing.", "");
                return;
            }
            BluetoothGattService svc = gatt.getService(SERVICE_UUID);
            if (svc == null) {
                setState("failed", "RockyProvService not found", "Check robot firmware.", "");
                return;
            }
            sStatusChar = svc.getCharacteristic(STATUS_UUID);
            sCmdChar = svc.getCharacteristic(CMD_UUID);
            if (sStatusChar == null || sCmdChar == null) {
                setState("failed", "Provisioning characteristics missing", "Check robot firmware.", "");
                return;
            }
            gatt.setCharacteristicNotification(sStatusChar, true);
            BluetoothGattDescriptor cccd = sStatusChar.getDescriptor(CCCD_UUID);
            if (cccd != null) {
                if (Build.VERSION.SDK_INT >= 33) {
                    gatt.writeDescriptor(cccd, BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE);
                } else {
                    cccd.setValue(BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE);
                    gatt.writeDescriptor(cccd);
                }
            } else {
                sendInitialWifiCommand(gatt);
            }
        }

        @Override
        public void onDescriptorWrite(BluetoothGatt gatt, BluetoothGattDescriptor desc, int status) {
            Log.i(TAG, "CCCD_WRITE: status=" + status);
            if (!sSentWifiCmd) {
                sendInitialWifiCommand(gatt);
            }
        }

        @Override
        public void onCharacteristicWrite(BluetoothGatt gatt, BluetoothGattCharacteristic ch, int status) {
            Log.i(TAG, "CMD_WRITE: status=" + status);
            if (status != BluetoothGatt.GATT_SUCCESS) {
                setState("failed", "BLE command write failed (" + status + ")", "Retry pairing.", "");
                return;
            }
            // Also read status 900ms later in case robot was already in the target
            // AP/STA state and therefore emits no delta STATUS_NOTIFY.
            MAIN.postDelayed(() -> {
                if ("wifi".equals(sState) && sGatt != null && sStatusChar != null) {
                    sGatt.readCharacteristic(sStatusChar);
                }
            }, 900L);
        }

        @Override
        public void onCharacteristicRead(BluetoothGatt gatt, BluetoothGattCharacteristic ch, byte[] value, int status) {
            if (status == BluetoothGatt.GATT_SUCCESS) {
                handleStatusBytes(value);
            }
        }

        @Override
        public void onCharacteristicRead(BluetoothGatt gatt, BluetoothGattCharacteristic ch, int status) {
            if (status == BluetoothGatt.GATT_SUCCESS) {
                handleStatusBytes(ch.getValue());
            }
        }

        @Override
        public void onCharacteristicChanged(BluetoothGatt gatt, BluetoothGattCharacteristic ch, byte[] value) {
            handleStatusBytes(value);
        }

        @Override
        public void onCharacteristicChanged(BluetoothGatt gatt, BluetoothGattCharacteristic ch) {
            handleStatusBytes(ch.getValue());
        }
    };

    private static final String WIFI_PREFS = "rocky_wifi_prefs";

    private static String currentConnectedSsid() {
        Context c = sAppCtx;
        if (c == null) return "";
        try {
            WifiManager wm = (WifiManager) c.getSystemService(Context.WIFI_SERVICE);
            if (wm == null) return "";
            WifiInfo info = wm.getConnectionInfo();
            if (info == null) return "";
            String raw = info.getSSID();
            if (raw == null || raw.isEmpty()) return "";
            if (raw.startsWith("\"") && raw.endsWith("\"") && raw.length() >= 2) {
                raw = raw.substring(1, raw.length() - 1);
            }
            if ("<unknown ssid>".equalsIgnoreCase(raw)) return "";
            return raw;
        } catch (Throwable t) {
            Log.w(TAG, "currentConnectedSsid failed: " + t.getMessage());
            return "";
        }
    }

    private static String loadSavedStaPass(String ssid) {
        Context c = sAppCtx;
        if (c == null || ssid == null || ssid.isEmpty()) return "";
        SharedPreferences prefs = c.getSharedPreferences(WIFI_PREFS, Context.MODE_PRIVATE);
        return prefs.getString("pass:" + ssid, "");
    }

    private static void saveStaPass(String ssid, String pass) {
        Context c = sAppCtx;
        if (c == null || ssid == null || ssid.isEmpty() || pass == null || pass.isEmpty()) return;
        SharedPreferences prefs = c.getSharedPreferences(WIFI_PREFS, Context.MODE_PRIVATE);
        prefs.edit().putString("pass:" + ssid, pass).apply();
    }

    private static void sendInitialWifiCommand(BluetoothGatt gatt) {
        sSentWifiCmd = true;
        // Auto-detect connected Wi-Fi SSID when not explicitly supplied.
        if (sHintMode != 1 && sStaSsid.isEmpty()) {
            sStaSsid = currentConnectedSsid();
        }
        // Load saved password for this SSID, or persist newly entered password.
        if (sHintMode != 1 && !sStaSsid.isEmpty()) {
            if (sStaPass.isEmpty()) {
                sStaPass = loadSavedStaPass(sStaSsid);
            } else {
                saveStaPass(sStaSsid, sStaPass);
            }
        }
        boolean wantSta = (sHintMode == 2 || (sHintMode == 0 && !sStaSsid.isEmpty() && !sStaPass.isEmpty()));
        if (wantSta && !sStaSsid.isEmpty()) {
            sTriedSta = true;
            setState("wifi", sTargetName, "STA", "");
            writeConnectSta(gatt, sStaSsid, sStaPass);
            sStaTimeoutRunnable = () -> {
                if ("wifi".equals(sState) && sGatt != null) {
                    Log.w(TAG, "STA timeout — falling back to AP hotspot");
                    writeStartAp(sGatt);
                }
            };
            MAIN.postDelayed(sStaTimeoutRunnable, STA_TIMEOUT_MS);
        } else {
            setState("wifi", sTargetName, "AP", "");
            writeStartAp(gatt);
        }
    }

    private static void writeStartAp(BluetoothGatt gatt) {
        byte[] ssid = DEFAULT_AP_SSID.getBytes(StandardCharsets.UTF_8);
        byte[] pass = DEFAULT_AP_PASS.getBytes(StandardCharsets.UTF_8);
        byte[] cmd = new byte[4 + ssid.length + pass.length];
        cmd[0] = 0x02; // ProvCommand::StartAp
        cmd[1] = (byte) DEFAULT_AP_CHANNEL;
        cmd[2] = (byte) ssid.length;
        cmd[3] = (byte) pass.length;
        System.arraycopy(ssid, 0, cmd, 4, ssid.length);
        System.arraycopy(pass, 0, cmd, 4 + ssid.length, pass.length);
        Log.i(TAG, "SEND_START_AP: ssid=" + DEFAULT_AP_SSID + " ch=" + DEFAULT_AP_CHANNEL);
        writeCmd(gatt, cmd);
    }

    private static void writeConnectSta(BluetoothGatt gatt, String ssidStr, String passStr) {
        byte[] ssid = ssidStr.getBytes(StandardCharsets.UTF_8);
        byte[] pass = passStr.getBytes(StandardCharsets.UTF_8);
        byte[] cmd = new byte[3 + ssid.length + pass.length];
        cmd[0] = 0x03; // ProvCommand::ConnectSta
        cmd[1] = (byte) ssid.length;
        cmd[2] = (byte) pass.length;
        System.arraycopy(ssid, 0, cmd, 3, ssid.length);
        System.arraycopy(pass, 0, cmd, 3 + ssid.length, pass.length);
        Log.i(TAG, "SEND_CONNECT_STA: ssid=" + ssidStr);
        writeCmd(gatt, cmd);
    }

    private static void writeCmd(BluetoothGatt gatt, byte[] cmd) {
        if (sCmdChar == null) return;
        if (Build.VERSION.SDK_INT >= 33) {
            gatt.writeCharacteristic(sCmdChar, cmd, BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT);
        } else {
            sCmdChar.setValue(cmd);
            gatt.writeCharacteristic(sCmdChar);
        }
    }

    private static void handleStatusBytes(byte[] v) {
        if (v == null || v.length < 13) return;
        int mode = v[1] & 0xFF;   // 0=Off, 1=Ap, 2=Sta
        int state = v[2] & 0xFF;  // 0=Idle, 1=Starting, 2=Connecting, 3=Connected, 4=Failed
        String ip = (v[4] & 0xFF) + "." + (v[5] & 0xFF) + "." + (v[6] & 0xFF) + "." + (v[7] & 0xFF);
        int ctrlPort = ((v[8] & 0xFF) | ((v[9] & 0xFF) << 8));
        int ssidLen = v[12] & 0xFF;
        String ssid = (v.length >= 13 + ssidLen)
                ? new String(v, 13, ssidLen, StandardCharsets.UTF_8)
                : "";
        Log.i(TAG, "STATUS_NOTIFY: mode=" + mode + " state=" + state + " ip=" + ip + " ctrl=" + ctrlPort + " ssid=" + ssid);

        if (state == 4 && sTriedSta && sHintMode == 0 && sGatt != null) {
            sTriedSta = false;
            Log.w(TAG, "STA failed in Auto mode — falling back to AP hotspot");
            MAIN.post(() -> writeStartAp(sGatt));
            return;
        }
        if (state == 4) {
            setState("failed", "Wi-Fi connection failed", "Try AP Hotspot mode.", "");
            return;
        }
        if (state == 3 && mode == 2 && !"0.0.0.0".equals(ip)) {
            if (sStaTimeoutRunnable != null) {
                MAIN.removeCallbacks(sStaTimeoutRunnable);
                sStaTimeoutRunnable = null;
            }
            setState("ready", sTargetName, ip + ":" + ctrlPort, "STA");
            return;
        }
        if (state == 3 && mode == 1 && !"0.0.0.0".equals(ip)) {
            if (sStaTimeoutRunnable != null) {
                MAIN.removeCallbacks(sStaTimeoutRunnable);
                sStaTimeoutRunnable = null;
            }
            String targetSsid = ssid.isEmpty() ? DEFAULT_AP_SSID : ssid;
            setState("hotspot", targetSsid, "", "");
            joinApHotspot(targetSsid, DEFAULT_AP_PASS, ip + ":" + ctrlPort);
        }
    }

    private static void joinApHotspot(String ssid, String pass, String endpoint) {
        Context c = sAppCtx;
        if (c == null) {
            setState("ready", sTargetName, endpoint, "AP");
            return;
        }
        ConnectivityManager cm = (ConnectivityManager) c.getSystemService(Context.CONNECTIVITY_SERVICE);
        if (cm == null) {
            setState("ready", sTargetName, endpoint, "AP");
            return;
        }
        MAIN.post(() -> {
            releaseNetworkInternal(c);
            if (Build.VERSION.SDK_INT >= 29) {
                WifiNetworkSpecifier spec = new WifiNetworkSpecifier.Builder()
                        .setSsid(ssid)
                        .setWpa2Passphrase(pass)
                        .build();
                NetworkRequest req = new NetworkRequest.Builder()
                        .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
                        .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
                        .setNetworkSpecifier(spec)
                        .build();
                sNetCb = new ConnectivityManager.NetworkCallback() {
                    @Override
                    public void onAvailable(Network network) {
                        Log.i(TAG, "AP_NETWORK_AVAILABLE: binding process to " + network);
                        cm.bindProcessToNetwork(network);
                        setState("ready", sTargetName, endpoint, "AP");
                    }

                    @Override
                    public void onUnavailable() {
                        Log.w(TAG, "AP_NETWORK_UNAVAILABLE");
                        setState("failed", "Could not join " + ssid, "Approve the Wi-Fi prompt and retry.", "");
                    }
                };
                try {
                    cm.requestNetwork(req, sNetCb, 45000);
                } catch (Exception e) {
                    Log.e(TAG, "requestNetwork failed", e);
                    setState("failed", e.getMessage(), "Retry joining hotspot.", "");
                }
            } else {
                setState("ready", sTargetName, endpoint, "AP");
            }
        });
    }

    public static String pollSnapshot() {
        StringBuilder sb = new StringBuilder(256);
        sb.append("SCAN|").append(sScanning ? '1' : '0').append('\n');
        String perm = sAppCtx != null ? permissionHint(sAppCtx) : null;
        sb.append("PERM|").append(perm == null ? "" : perm.replace('\n', ' ')).append('\n');
        sb.append("STATE|").append(sState)
                .append('|').append(sArg1)
                .append('|').append(sArg2)
                .append('|').append(sArg3)
                .append('\n');
        for (DevEntry d : DEVICES.values()) {
            sb.append("DEV|").append(d.id)
                    .append('|').append(d.name.replace('|', ' '))
                    .append('|').append(d.rssi)
                    .append('|').append(d.lastSeenMs)
                    .append('\n');
        }
        return sb.toString();
    }
}
