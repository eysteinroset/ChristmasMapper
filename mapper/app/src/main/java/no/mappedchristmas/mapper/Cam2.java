package no.mappedchristmas.mapper;

import android.content.Context;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.graphics.SurfaceTexture;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CameraMetadata;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.TotalCaptureResult;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.os.Build;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.SystemClock;
import android.util.Log;
import android.util.Range;
import android.view.Surface;

import java.util.Arrays;

/**
 * Plain Camera2 pipeline: one stream to a GL SurfaceTexture (for display) and one
 * YUV ImageReader (for detection), with manual exposure when the device allows it.
 * The calibration waits on the capture results (awaitSettings/awaitFocus/awaitAwb) so that it
 * only measures frames taken with the settings it asked for.
 */
public class Cam2 {
    private static final String TAG = "Cam2";
    public static final int WIDTH = 1920, HEIGHT = 1440;   // 4:3 = wider view in portrait

    public interface Listener {
        /** Called on the camera thread for every new image. The image is closed afterwards. */
        void onImage(Image image);
    }

    private final Context context;
    private final Listener listener;
    private final String cameraId;
    public final int sensorOrientation;
    public final boolean manual;                 // we try manual exposure even if not advertised
    public final boolean manualAdvertised;       // MANUAL_SENSOR capability
    public volatile long actualExposureNs;       // what the camera reports it used
    public volatile int actualIso;
    public final Range<Long> exposureRange;      // ns
    public final Range<Integer> isoRange;
    public final Range<Integer> evRange;
    public final float evStep;
    public final float focalPx;                  // focal length in pixels at WIDTH x HEIGHT (estimate)
    public final int timestampSource;            // 1 = REALTIME: image timestamps share the sensor-event clock
    public final boolean awbLockAvailable;
    private volatile boolean focusLocked;        // true: AF mode AUTO, lens stays where the last sweep left it

    // The newest capture result, for the calibration's waits (guarded by resultLock).
    private final Object resultLock = new Object();
    private long resultCount, resultExposureNs, resultTimestampNs;
    private int resultIso, resultAfState, resultAwbState;
    private long afTriggeredAt = -1;             // resultCount when the AF sweep was triggered

    private HandlerThread thread;
    private Handler handler;
    private CameraDevice device;
    private CameraCaptureSession session;
    private CaptureRequest.Builder request;
    private ImageReader reader;
    private Surface previewSurface;
    private volatile boolean closing;
    private boolean pendingAf;                   // camera thread: trigger AF once the session is ready

    private volatile long exposureNs = 4_000_000;   // 1/250 s
    private volatile int iso = 400;
    private volatile int ev;
    private volatile int awbMode = CameraMetadata.CONTROL_AWB_MODE_AUTO;
    private volatile boolean awbLock;

    public Cam2(Context context, Listener listener) throws CameraAccessException {
        this.context = context;
        this.listener = listener;
        CameraManager cm = (CameraManager) context.getSystemService(Context.CAMERA_SERVICE);
        String chosen = null;
        CameraCharacteristics ch = null;
        for (String id : cm.getCameraIdList()) {
            CameraCharacteristics c = cm.getCameraCharacteristics(id);
            Integer facing = c.get(CameraCharacteristics.LENS_FACING);
            if (facing != null && facing == CameraMetadata.LENS_FACING_BACK) { chosen = id; ch = c; break; }
        }
        if (ch == null) throw new CameraAccessException(CameraAccessException.CAMERA_ERROR, "no back camera");
        cameraId = chosen;
        Integer so = ch.get(CameraCharacteristics.SENSOR_ORIENTATION);
        sensorOrientation = so != null ? so : 90;

        int[] caps = ch.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES);
        boolean m = false;
        if (caps != null)
            for (int c : caps) if (c == CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR) m = true;
        manualAdvertised = m;
        manual = true;  // Samsung often honours AE off + exposure/ISO without advertising it
        Range<Long> er = ch.get(CameraCharacteristics.SENSOR_INFO_EXPOSURE_TIME_RANGE);
        Range<Integer> ir = ch.get(CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE);
        exposureRange = er != null ? er : new Range<>(100_000L, 100_000_000L);
        isoRange = ir != null ? ir : new Range<>(100, 3200);
        Range<Integer> evr = ch.get(CameraCharacteristics.CONTROL_AE_COMPENSATION_RANGE);
        evRange = evr != null ? evr : new Range<>(0, 0);
        android.util.Rational step = ch.get(CameraCharacteristics.CONTROL_AE_COMPENSATION_STEP);
        evStep = step != null ? step.floatValue() : 1f;
        Boolean awbl = ch.get(CameraCharacteristics.CONTROL_AWB_LOCK_AVAILABLE);
        awbLockAvailable = awbl != null && awbl;
        Integer tsSource = ch.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE);
        timestampSource = tsSource != null ? tsSource : -1;
        focalPx = focalEstimate(ch);

        Log.i(TAG, "active array " + ch.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE)
                + " pixel array " + ch.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE)
                + " zoom range " + (Build.VERSION.SDK_INT >= 30 ? ch.get(CameraCharacteristics.CONTROL_ZOOM_RATIO_RANGE) : "?")
                + " focal lengths " + Arrays.toString(ch.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS))
                + " sensor mm " + ch.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)
                + " intrinsics " + Arrays.toString(ch.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)));
        StreamConfigurationMap map = ch.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
        Log.i(TAG, "camera " + cameraId + " orientation " + sensorOrientation + " manual advertised " + manualAdvertised
                + " exposure " + exposureRange + " iso " + isoRange + " ev " + evRange + " step " + evStep
                + " focal " + focalPx + " px, awb lock " + awbLockAvailable + ", timestamps "
                + (timestampSource == CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME ? "REALTIME" : "UNKNOWN")
                + ", yuv sizes " + (map != null ? Arrays.toString(map.getOutputSizes(ImageFormat.YUV_420_888)) : "?"));
    }

    /**
     * Focal length in pixels of the WIDTH x HEIGHT stream, which is the largest centred 4:3 part of
     * the active array, scaled. From the lens calibration if the device has one (and it is
     * plausible), else from the focal length in mm and the sensor size.
     */
    private static float focalEstimate(CameraCharacteristics ch) {
        Rect active = ch.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE);
        android.util.Size pixels = ch.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE);
        float[] fl = ch.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
        android.util.SizeF sensor = ch.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
        float[] intr = ch.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION);
        if (active == null || active.width() <= 0) return 0;
        float regionW = Math.min(active.width(), active.height() * (float) WIDTH / HEIGHT);
        float scale = WIDTH / regionW;
        float physical = 0;
        if (fl != null && fl.length > 0 && sensor != null && sensor.getWidth() > 0) {
            float pxPerMm = (pixels != null ? pixels.getWidth() : active.width()) / sensor.getWidth();
            physical = fl[0] * pxPerMm * scale;
        }
        if (intr != null && intr.length >= 2 && intr[0] > 0) {
            float calibrated = intr[0] * scale;
            if (physical == 0 || (calibrated > 0.7f * physical && calibrated < 1.4f * physical)) return calibrated;
        }
        return physical;
    }

    public void open(SurfaceTexture texture) {
        closing = false;
        thread = new HandlerThread("camera");
        thread.start();
        handler = new Handler(thread.getLooper());
        texture.setDefaultBufferSize(WIDTH, HEIGHT);
        previewSurface = new Surface(texture);
        reader = ImageReader.newInstance(WIDTH, HEIGHT, ImageFormat.YUV_420_888, 3);
        reader.setOnImageAvailableListener(r -> {
            Image img = r.acquireLatestImage();
            if (img == null) return;
            try {
                if (!closing) listener.onImage(img);
            } finally {
                img.close();
            }
        }, handler);
        CameraManager cm = (CameraManager) context.getSystemService(Context.CAMERA_SERVICE);
        try {
            cm.openCamera(cameraId, deviceCallback, handler);
        } catch (CameraAccessException | SecurityException e) {
            Log.e(TAG, "openCamera", e);
        }
    }

    /**
     * Closes on the camera thread, after the image being processed (if any) is done with, and
     * waits briefly for it so the camera is free when this returns.
     */
    public void close() {
        Handler h = handler;
        HandlerThread t = thread;
        if (h == null || t == null) return;
        closing = true;
        h.post(() -> {
            if (session != null) { session.close(); session = null; }
            if (device != null) { device.close(); device = null; }
            if (reader != null) { reader.close(); reader = null; }
            if (previewSurface != null) { previewSurface.release(); previewSurface = null; }
            request = null;
        });
        t.quitSafely();
        try {
            t.join(1500);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        handler = null;
        thread = null;
    }

    /** Manual exposure (ns, ISO). Ignored if the camera has no manual sensor control. */
    public void setExposure(long ns, int isoValue) {
        exposureNs = ns;
        iso = isoValue;
        Handler h = handler;
        if (h != null) h.post(this::applyRequest);
    }

    public long requestedExposureNs() {
        return exposureRange.clamp(exposureNs);
    }

    public int requestedIso() {
        return isoRange.clamp(iso);
    }

    /** White balance: a CONTROL_AWB_MODE_* and whether the auto white balance is frozen where it is. */
    public void setAwb(int mode, boolean lock) {
        awbMode = mode;
        awbLock = lock && awbLockAvailable;
        Handler h = handler;
        if (h != null) h.post(this::applyRequest);
    }

    public void setAwbLock(boolean lock) {
        setAwb(awbMode, lock);
    }

    public int awbMode() {
        return awbMode;
    }

    public boolean awbLocked() {
        return awbLock;
    }

    /** Runs one autofocus sweep; the lens then stays where it lands. */
    public void focusOnce() {
        Handler h = handler;
        if (h == null) return;
        synchronized (resultLock) {
            afTriggeredAt = -1;   // awaitFocus() waits for this new sweep
        }
        h.post(() -> {
            focusLocked = true;
            if (session == null || request == null) {
                pendingAf = true;     // sent when the session is configured
                return;
            }
            triggerAf();
        });
    }

    private void triggerAf() {
        pendingAf = false;
        applyRequest();
        try {
            request.set(CaptureRequest.CONTROL_AF_TRIGGER, CameraMetadata.CONTROL_AF_TRIGGER_START);
            session.capture(request.build(), captureCallback, handler);
            request.set(CaptureRequest.CONTROL_AF_TRIGGER, CameraMetadata.CONTROL_AF_TRIGGER_IDLE);
            synchronized (resultLock) {
                afTriggeredAt = resultCount;
            }
            Log.i(TAG, "AF triggered");
        } catch (CameraAccessException | IllegalStateException e) {
            Log.w(TAG, "focus", e);
        }
    }

    public void setEv(int value) {
        ev = value;
        Handler h = handler;
        if (h != null) h.post(this::applyRequest);
    }

    private void applyRequest() {
        if (session == null || request == null) return;
        request.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, new Range<>(30, 30));
        request.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
        request.set(CaptureRequest.NOISE_REDUCTION_MODE, CameraMetadata.NOISE_REDUCTION_MODE_FAST);
        // Focus once (on open / on tap) and then hold still: continuous AF hunts in the dark
        // and every hunt drops all the tracks at once.
        request.set(CaptureRequest.CONTROL_AF_MODE, focusLocked
                ? CameraMetadata.CONTROL_AF_MODE_AUTO : CameraMetadata.CONTROL_AF_MODE_CONTINUOUS_VIDEO);
        request.set(CaptureRequest.EDGE_MODE, CameraMetadata.EDGE_MODE_FAST);
        // Auto white balance by default (a fixed daylight WB merged red and yellow completely,
        // 2026-10-19); the calibration locks it once it has settled on the lit tree, so the colours
        // stay put while the lit set changes during mapping.
        request.set(CaptureRequest.CONTROL_AWB_MODE, awbMode);
        if (awbLockAvailable) request.set(CaptureRequest.CONTROL_AWB_LOCK, awbLock);
        if (manual) {
            request.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_OFF);
            request.set(CaptureRequest.SENSOR_EXPOSURE_TIME, exposureRange.clamp(exposureNs));
            request.set(CaptureRequest.SENSOR_SENSITIVITY, isoRange.clamp(iso));
            request.set(CaptureRequest.SENSOR_FRAME_DURATION, 33_333_333L);
        } else {
            request.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_ON);
            request.set(CaptureRequest.CONTROL_AE_EXPOSURE_COMPENSATION, evRange.clamp(ev));
        }
        try {
            session.setRepeatingRequest(request.build(), captureCallback, handler);
        } catch (CameraAccessException | IllegalStateException e) {
            Log.w(TAG, "setRepeatingRequest", e);
        }
    }

    // ---- waits for the calibration (call off the camera thread)

    /**
     * Waits until a capture result reports this exposure and ISO (as clamped when requested).
     * Returns that frame's sensor timestamp (images at or after it use the settings), or 0 on timeout.
     */
    public long awaitSettings(long ns, int isoValue, long timeoutMs) throws InterruptedException {
        long wantNs = exposureRange.clamp(ns);
        int wantIso = isoRange.clamp(isoValue);
        long deadline = SystemClock.uptimeMillis() + timeoutMs;
        long seen;
        synchronized (resultLock) {
            seen = resultCount;
        }
        while (SystemClock.uptimeMillis() < deadline) {
            synchronized (resultLock) {
                if (resultCount > seen
                        && Math.abs(resultExposureNs - wantNs) <= Math.max(wantNs / 20, 20_000)
                        && Math.abs(resultIso - wantIso) <= Math.max(wantIso / 20, 2))
                    return resultTimestampNs;
            }
            Thread.sleep(8);
        }
        Log.w(TAG, "camera did not reach " + wantNs / 1000 + " us / ISO " + wantIso);
        return 0;
    }

    /** Waits for the AF sweep started by focusOnce() to finish. True if it locked (focused or not). */
    public boolean awaitFocus(long timeoutMs) throws InterruptedException {
        long deadline = SystemClock.uptimeMillis() + timeoutMs;
        while (SystemClock.uptimeMillis() < deadline) {
            synchronized (resultLock) {
                // a couple of results after the trigger, so the state is the sweep's and not the old one
                if (afTriggeredAt >= 0 && resultCount > afTriggeredAt + 2
                        && (resultAfState == CaptureResult.CONTROL_AF_STATE_FOCUSED_LOCKED
                        || resultAfState == CaptureResult.CONTROL_AF_STATE_NOT_FOCUSED_LOCKED)) {
                    Log.i(TAG, "AF " + (resultAfState == CaptureResult.CONTROL_AF_STATE_FOCUSED_LOCKED
                            ? "focused" : "not focused"));
                    return true;
                }
            }
            Thread.sleep(15);
        }
        Log.w(TAG, "AF did not lock in " + timeoutMs + " ms");
        return false;
    }

    /** Waits until the auto white balance has converged (or is locked). */
    public boolean awaitAwb(long timeoutMs) throws InterruptedException {
        long deadline = SystemClock.uptimeMillis() + timeoutMs;
        while (SystemClock.uptimeMillis() < deadline) {
            synchronized (resultLock) {
                if (resultAwbState == CaptureResult.CONTROL_AWB_STATE_CONVERGED
                        || resultAwbState == CaptureResult.CONTROL_AWB_STATE_LOCKED) return true;
            }
            Thread.sleep(15);
        }
        return false;
    }

    /** Capture results seen since open (0 = no frame yet). */
    public long resultCount() {
        synchronized (resultLock) {
            return resultCount;
        }
    }

    private int results;
    private final CameraCaptureSession.CaptureCallback captureCallback = new CameraCaptureSession.CaptureCallback() {
        @Override
        public void onCaptureCompleted(CameraCaptureSession s, CaptureRequest req, TotalCaptureResult result) {
            Long exp = result.get(CaptureResult.SENSOR_EXPOSURE_TIME);
            Integer sens = result.get(CaptureResult.SENSOR_SENSITIVITY);
            Long ts = result.get(CaptureResult.SENSOR_TIMESTAMP);
            Integer af = result.get(CaptureResult.CONTROL_AF_STATE);
            Integer awb = result.get(CaptureResult.CONTROL_AWB_STATE);
            if (exp != null) actualExposureNs = exp;
            if (sens != null) actualIso = sens;
            synchronized (resultLock) {
                resultCount++;
                if (exp != null) resultExposureNs = exp;
                if (sens != null) resultIso = sens;
                if (ts != null) resultTimestampNs = ts;
                if (af != null) resultAfState = af;
                if (awb != null) resultAwbState = awb;
            }
            if (++results % 150 == 0)
                Log.i(TAG, "result: exposure " + (exp == null ? "?" : exp / 1000 + " us") + " iso " + sens
                        + " (requested " + exposureNs / 1000 + " us, iso " + iso + ") af state " + af
                        + " awb state " + awb + " lens " + result.get(CaptureResult.LENS_FOCUS_DISTANCE));
        }
    };

    private final CameraDevice.StateCallback deviceCallback = new CameraDevice.StateCallback() {
        @Override
        public void onOpened(CameraDevice d) {
            if (closing) {   // closed while opening
                d.close();
                return;
            }
            device = d;
            try {
                request = device.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                request.addTarget(previewSurface);
                request.addTarget(reader.getSurface());
                device.createCaptureSession(Arrays.asList(previewSurface, reader.getSurface()),
                        sessionCallback, handler);
            } catch (CameraAccessException | IllegalStateException e) {
                Log.e(TAG, "createCaptureSession", e);
            }
        }

        @Override public void onDisconnected(CameraDevice d) {
            d.close();
            if (device == d) device = null;
        }

        @Override public void onError(CameraDevice d, int error) {
            Log.e(TAG, "camera error " + error);
            d.close();
            if (device == d) device = null;
        }
    };

    private final CameraCaptureSession.StateCallback sessionCallback = new CameraCaptureSession.StateCallback() {
        @Override public void onConfigured(CameraCaptureSession s) {
            if (closing || device == null) {
                s.close();
                return;
            }
            session = s;
            applyRequest();
            if (pendingAf) triggerAf();
        }

        @Override public void onConfigureFailed(CameraCaptureSession s) {
            Log.e(TAG, "configure failed");
        }
    };
}
