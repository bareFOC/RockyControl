package com.rambros3d.rocky;

import android.Manifest;
import android.app.Activity;
import android.content.Context;
import android.content.pm.PackageManager;
import android.graphics.ImageFormat;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.os.Build;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.util.Log;
import android.util.Size;
import android.view.Surface;

import java.lang.ref.WeakReference;
import java.nio.ByteBuffer;
import java.util.Collections;

/**
 * Minimal Camera2 Y-plane (luma) bridge for Rocky Studio Android Auto-Map.
 *
 * Uses only Android built-in Camera2 + ImageReader APIs (zero external deps).
 * Captures YUV_420_888 at the smallest back-camera size >= 320x240, extracts
 * only the Y plane respecting rowStride/pixelStride, and downsamples 2x
 * (~160x120 = 19.2 KB).
 */
public final class RockyCameraBridge {
    private static final String TAG = "RockyCameraBridge";
    private static final int REQ_CAMERA_PERMISSION = 4001;
    private static final int MIN_WIDTH = 320;
    private static final int MIN_HEIGHT = 240;

    private static final Handler MAIN = new Handler(Looper.getMainLooper());
    private static final Object CAM_LOCK = new Object();
    private static final Object FRAME_LOCK = new Object();

    private static WeakReference<Activity> sActivityRef = new WeakReference<>(null);
    private static volatile Context sAppCtx;
    private static volatile boolean sDesiredActive = false;
    private static volatile boolean sOpening = false;
    private static volatile boolean sRequestedOnce = false;
    private static volatile String sLastError = null;

    private static HandlerThread sBgThread;
    private static Handler sBgHandler;
    private static CameraDevice sCameraDevice;
    private static CameraCaptureSession sCaptureSession;
    private static ImageReader sImageReader;

    private static byte[] sFrameBuf = null;
    private static boolean sHasNewFrame = false;

    private RockyCameraBridge() {}

    public static void init(Activity activity) {
        if (activity == null) {
            return;
        }
        sActivityRef = new WeakReference<>(activity);
        sAppCtx = activity.getApplicationContext();
        Log.i(TAG, "Initialized with activity " + activity.getClass().getSimpleName());
    }

    public static boolean hasCameraPermission() {
        Context c = sAppCtx;
        if (c == null) {
            return false;
        }
        if (Build.VERSION.SDK_INT < 23) {
            return true;
        }
        try {
            return c.checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED;
        } catch (Exception e) {
            Log.w(TAG, "checkSelfPermission failed: " + e.getMessage());
            return false;
        }
    }

    public static void requestCameraPermission() {
        if (Build.VERSION.SDK_INT < 23) {
            return;
        }
        MAIN.post(() -> {
            Object obj = sActivityRef.get();
            if (!(obj instanceof Activity)) {
                Log.w(TAG, "requestCameraPermission: no Activity reference");
                return;
            }
            Activity act = (Activity) obj;
            if (hasCameraPermission()) {
                return;
            }
            try {
                act.requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA_PERMISSION);
                Log.i(TAG, "Requested CAMERA permission");
            } catch (Exception e) {
                Log.e(TAG, "requestPermissions failed", e);
                sLastError = "Could not request camera permission.";
            }
        });
    }

    public static String getPermissionHint() {
        if (sAppCtx == null) {
            return "Android context unavailable.";
        }
        if (!hasCameraPermission()) {
            return "Grant Camera permission for Auto-Map live view.";
        }
        String err = sLastError;
        if (err != null && !err.isEmpty()) {
            return err;
        }
        return null;
    }

    public static void setActive(boolean active) {
        sDesiredActive = active;
        if (!active) {
            closeCamera();
            return;
        }
        if (!hasCameraPermission()) {
            Log.w(TAG, "setActive(true) blocked: CAMERA permission not granted");
            if (!sRequestedOnce) {
                sRequestedOnce = true;
                requestCameraPermission();
            }
            return;
        }
        synchronized (CAM_LOCK) {
            if (sCameraDevice != null || sOpening) {
                return;
            }
            sOpening = true;
            startBgThreadLocked();
            Handler handler = sBgHandler;
            if (handler != null) {
                handler.post(RockyCameraBridge::openCameraInternal);
            } else {
                sOpening = false;
            }
        }
    }

    /**
     * Returns packed `[w_lo, w_hi, h_lo, h_hi, y_bytes...]` for the newest
     * frame since the last poll, or `null` if no new frame is available.
     */
    public static byte[] pollLatestFrame() {
        if (sDesiredActive && hasCameraPermission()) {
            boolean needsOpen;
            synchronized (CAM_LOCK) {
                needsOpen = (sCameraDevice == null && !sOpening);
            }
            if (needsOpen) {
                setActive(true);
            }
        }
        synchronized (FRAME_LOCK) {
            if (!sHasNewFrame || sFrameBuf == null) {
                return null;
            }
            sHasNewFrame = false;
            return sFrameBuf.clone();
        }
    }

    private static void startBgThreadLocked() {
        if (sBgThread != null && sBgThread.isAlive()) {
            return;
        }
        sBgThread = new HandlerThread("RockyCamera2");
        sBgThread.start();
        sBgHandler = new Handler(sBgThread.getLooper());
    }

    private static void stopBgThreadLocked() {
        if (sBgThread != null) {
            sBgThread.quitSafely();
            sBgThread = null;
            sBgHandler = null;
        }
    }

    private static void openCameraInternal() {
        Context c = sAppCtx;
        if (c == null || !sDesiredActive || !hasCameraPermission()) {
            sOpening = false;
            return;
        }
        CameraManager mgr = (CameraManager) c.getSystemService(Context.CAMERA_SERVICE);
        if (mgr == null) {
            sOpening = false;
            sLastError = "Camera service unavailable.";
            Log.e(TAG, sLastError);
            return;
        }

        String camId = pickCameraId(mgr);
        if (camId == null) {
            sOpening = false;
            sLastError = "No camera found on this device.";
            Log.e(TAG, sLastError);
            return;
        }

        Size targetSize = pickYuvSize(mgr, camId);
        if (targetSize == null) {
            sOpening = false;
            sLastError = "No YUV_420_888 camera output size available.";
            Log.e(TAG, sLastError);
            return;
        }

        Log.i(TAG, "Opening camera id=" + camId + " size=" + targetSize.getWidth() + "x" + targetSize.getHeight());
        sLastError = null;

        Handler bgHandler;
        synchronized (CAM_LOCK) {
            if (!sDesiredActive) {
                sOpening = false;
                return;
            }
            if (sImageReader != null) {
                try {
                    sImageReader.close();
                } catch (Exception ignored) {}
            }
            sImageReader = ImageReader.newInstance(
                    targetSize.getWidth(),
                    targetSize.getHeight(),
                    ImageFormat.YUV_420_888,
                    2
            );
            bgHandler = sBgHandler;
            sImageReader.setOnImageAvailableListener(IMAGE_LISTENER, bgHandler);
        }

        try {
            mgr.openCamera(camId, CAMERA_STATE_CB, bgHandler);
        } catch (SecurityException e) {
            sLastError = "Camera permission denied.";
            Log.e(TAG, "openCamera SecurityException", e);
            closeCamera();
        } catch (CameraAccessException | IllegalArgumentException e) {
            sLastError = "Failed to open camera: " + e.getMessage();
            Log.e(TAG, "openCamera failed", e);
            closeCamera();
        } catch (Exception e) {
            sLastError = "Unexpected camera error.";
            Log.e(TAG, "openCamera unexpected error", e);
            closeCamera();
        }
    }

    private static String pickCameraId(CameraManager mgr) {
        try {
            String[] ids = mgr.getCameraIdList();
            if (ids == null || ids.length == 0) {
                return null;
            }
            for (String id : ids) {
                CameraCharacteristics cc = mgr.getCameraCharacteristics(id);
                Integer facing = cc.get(CameraCharacteristics.LENS_FACING);
                if (facing != null && facing == CameraCharacteristics.LENS_FACING_BACK) {
                    return id;
                }
            }
            return ids[0];
        } catch (CameraAccessException | IllegalArgumentException e) {
            Log.e(TAG, "pickCameraId failed", e);
            return null;
        }
    }

    private static Size pickYuvSize(CameraManager mgr, String camId) {
        try {
            CameraCharacteristics cc = mgr.getCameraCharacteristics(camId);
            StreamConfigurationMap map = cc.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
            if (map == null) {
                return null;
            }
            Size[] sizes = map.getOutputSizes(ImageFormat.YUV_420_888);
            if (sizes == null || sizes.length == 0) {
                return null;
            }
            Size bestGe = null;
            long bestGeArea = Long.MAX_VALUE;
            Size bestAny = null;
            long bestAnyArea = -1L;
            for (Size s : sizes) {
                int w = s.getWidth();
                int h = s.getHeight();
                long area = (long) w * (long) h;
                if (w >= MIN_WIDTH && h >= MIN_HEIGHT && area < bestGeArea) {
                    bestGe = s;
                    bestGeArea = area;
                }
                if (area > bestAnyArea) {
                    bestAny = s;
                    bestAnyArea = area;
                }
            }
            return bestGe != null ? bestGe : bestAny;
        } catch (CameraAccessException | IllegalArgumentException e) {
            Log.e(TAG, "pickYuvSize failed", e);
            return null;
        }
    }

    @SuppressWarnings("deprecation")
    private static void startPreviewSession(CameraDevice camera) {
        Surface surface;
        Handler bgHandler;
        synchronized (CAM_LOCK) {
            if (!sDesiredActive || sImageReader == null) {
                return;
            }
            surface = sImageReader.getSurface();
            bgHandler = sBgHandler;
        }
        try {
            CaptureRequest.Builder reqBuilder = camera.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
            reqBuilder.addTarget(surface);
            reqBuilder.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
            reqBuilder.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
            final CaptureRequest request = reqBuilder.build();

            camera.createCaptureSession(
                    Collections.singletonList(surface),
                    new CameraCaptureSession.StateCallback() {
                        @Override
                        public void onConfigured(CameraCaptureSession session) {
                            synchronized (CAM_LOCK) {
                                if (!sDesiredActive || sCameraDevice != camera) {
                                    try {
                                        session.close();
                                    } catch (Exception ignored) {}
                                    return;
                                }
                                sCaptureSession = session;
                            }
                            try {
                                session.setRepeatingRequest(request, null, bgHandler);
                                Log.i(TAG, "Camera preview streaming started");
                            } catch (CameraAccessException | IllegalStateException e) {
                                sLastError = "Camera preview failed.";
                                Log.e(TAG, "setRepeatingRequest failed", e);
                                closeCamera();
                            }
                        }

                        @Override
                        public void onConfigureFailed(CameraCaptureSession session) {
                            sLastError = "Camera session configuration failed.";
                            Log.e(TAG, sLastError);
                            closeCamera();
                        }
                    },
                    bgHandler
            );
        } catch (CameraAccessException | IllegalStateException | IllegalArgumentException e) {
            sLastError = "Failed to start camera preview.";
            Log.e(TAG, "startPreviewSession failed", e);
            closeCamera();
        }
    }

    private static void closeCamera() {
        CameraCaptureSession session;
        CameraDevice camera;
        ImageReader reader;
        synchronized (CAM_LOCK) {
            sOpening = false;
            session = sCaptureSession;
            sCaptureSession = null;
            camera = sCameraDevice;
            sCameraDevice = null;
            reader = sImageReader;
            sImageReader = null;
            stopBgThreadLocked();
        }
        if (session != null) {
            try {
                session.stopRepeating();
            } catch (Exception ignored) {}
            try {
                session.close();
            } catch (Exception ignored) {}
        }
        if (camera != null) {
            try {
                camera.close();
            } catch (Exception ignored) {}
        }
        if (reader != null) {
            try {
                reader.close();
            } catch (Exception ignored) {}
        }
        synchronized (FRAME_LOCK) {
            sHasNewFrame = false;
        }
        Log.i(TAG, "Camera closed");
    }

    private static final CameraDevice.StateCallback CAMERA_STATE_CB = new CameraDevice.StateCallback() {
        @Override
        public void onOpened(CameraDevice camera) {
            synchronized (CAM_LOCK) {
                sOpening = false;
                if (!sDesiredActive) {
                    try {
                        camera.close();
                    } catch (Exception ignored) {}
                    return;
                }
                sCameraDevice = camera;
            }
            startPreviewSession(camera);
        }

        @Override
        public void onDisconnected(CameraDevice camera) {
            Log.w(TAG, "Camera disconnected");
            closeCamera();
        }

        @Override
        public void onError(CameraDevice camera, int error) {
            sLastError = "Camera device error (" + error + ").";
            Log.e(TAG, sLastError);
            closeCamera();
        }
    };

    private static final ImageReader.OnImageAvailableListener IMAGE_LISTENER = reader -> {
        Image image = null;
        try {
            image = reader.acquireLatestImage();
            if (image == null || !sDesiredActive) {
                return;
            }
            Image.Plane[] planes = image.getPlanes();
            if (planes == null || planes.length == 0) {
                return;
            }
            Image.Plane yPlane = planes[0];
            ByteBuffer buf = yPlane.getBuffer();
            if (buf == null) {
                return;
            }
            int srcW = image.getWidth();
            int srcH = image.getHeight();
            int rowStride = yPlane.getRowStride();
            int pixelStride = yPlane.getPixelStride();
            int dstW = Math.max(1, srcW / 2);
            int dstH = Math.max(1, srcH / 2);
            int totalLen = 4 + dstW * dstH;
            int limit = buf.limit();

            synchronized (FRAME_LOCK) {
                if (sFrameBuf == null || sFrameBuf.length != totalLen) {
                    sFrameBuf = new byte[totalLen];
                }
                sFrameBuf[0] = (byte) (dstW & 0xFF);
                sFrameBuf[1] = (byte) ((dstW >> 8) & 0xFF);
                sFrameBuf[2] = (byte) (dstH & 0xFF);
                sFrameBuf[3] = (byte) ((dstH >> 8) & 0xFF);

                int outIdx = 4;
                for (int dy = 0; dy < dstH; dy++) {
                    int rowOff = (dy * 2) * rowStride;
                    for (int dx = 0; dx < dstW; dx++) {
                        int srcIdx = rowOff + (dx * 2) * pixelStride;
                        sFrameBuf[outIdx++] = (srcIdx >= 0 && srcIdx < limit) ? buf.get(srcIdx) : 0;
                    }
                }
                sHasNewFrame = true;
            }
        } catch (Exception e) {
            Log.w(TAG, "onImageAvailable error: " + e.getMessage());
        } finally {
            if (image != null) {
                try {
                    image.close();
                } catch (Exception ignored) {}
            }
        }
    };
}
