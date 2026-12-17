package no.mappedchristmas.mapper;

import android.hardware.camera2.CameraMetadata;
import android.media.Image;
import android.os.SystemClock;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;

import no.mappedchristmas.mapper.BrightnessSearch.Meas;
import no.mappedchristmas.mapper.BrightnessSearch.Setting;

/**
 * Finds the camera and LED settings for mapping in under ~10 s, on its own thread:
 * <ol>
 * <li>All LEDs dim white: autofocus once on the lit tree and let the auto white balance settle
 *     on a neutral scene, then lock both (the colours must not drift while the lit set changes).</li>
 * <li>LEDs off: the background's brightest spots set the detection threshold.</li>
 * <li>All LEDs steady red: 3–4 steps along one brightness axis, gain = LED level × ISO × exposure,
 *     towards a median spot peak of ~150 with under 10 % clipped. A low LED level is preferred
 *     (less glow in the branches) as long as the camera stays within ISO 3200 and 2 ms; in a bright
 *     room the background caps the camera gain, so the exposure goes down and the LEDs up.</li>
 * <li>One frame each in red, green and blue at the chosen setting: Gaussians in (cr, cb) for the
 *     three colours plus a grey class from the dim spots; if fewer than 90 % of the spots are
 *     nearest to their own colour, once more with a fixed (daylight) white balance.</li>
 * </ol>
 * The camera thread hands over detected frames (onImage). Every measurement waits until the
 * camera reports the requested exposure and the LEDs have had 250 ms to change.
 */
final class AutoCalibrator implements Runnable {
    private static final String TAG = "AutoCal";

    static final int FAIL_NO_CONTACT = 1, FAIL_NO_LIGHTS = 2, FAIL_CAMERA = 3, FAIL_CANCELLED = 4;

    interface Host {
        /** Blocking, with retries; null if the ESP32 did not answer. */
        String send(String cmd);

        /** A step for the status line (string resource). */
        void progress(int textRes);

        void say(int phrase);

        void calibrated(AutoCalibrator cal, Result r);

        void failed(AutoCalibrator cal, int reason);
    }

    static final class Result {
        long exposureNs;
        int iso, level, threshold;
        double[] model = new double[LiveNative.COLOUR_MODEL_LEN];   // {mx, my, cxx, cxy, cyy} R, G, B, grey
        int accuracy;            // % of the colour spots nearest to their own colour
        String awb;              // "auto-locked", "auto", "daylight"
        int backgroundPeak, spots;
        double medianPeak, saturated;
        int[] colourSpots = new int[4];   // R, G, B, grey samples
        long millis;

        JSONObject toJson() throws JSONException {
            JSONObject o = new JSONObject();
            o.put("exposure_ns", exposureNs);
            o.put("iso", iso);
            o.put("level", level);
            o.put("threshold", threshold);
            o.put("accuracy", accuracy);
            o.put("awb", awb);
            o.put("background_peak", backgroundPeak);
            o.put("median_peak", Math.round(medianPeak * 10) / 10.0);
            o.put("saturated", Math.round(saturated * 1000) / 1000.0);
            o.put("spots", spots);
            o.put("ms", millis);
            String[] names = {"r", "g", "b", "grey"};
            JSONObject colour = new JSONObject(), samples = new JSONObject();
            for (int k = 0; k < 4; k++) {
                JSONArray g = new JSONArray();
                for (int i = 0; i < 5; i++) g.put(Math.round(model[5 * k + i] * 100) / 100.0);
                colour.put(names[k], g);
                samples.put(names[k], colourSpots[k]);
            }
            o.put("colour", colour);
            o.put("colour_samples", samples);
            return o;
        }
    }

    private static final int BG_DETECT = 16;                  // detector threshold for the background frame
    private static final int BG_MIN_SPOTS = 20;               // fewer background spots than this = a dark scene
    private static final int MIN_THRESHOLD = 24, MAX_THRESHOLD = 96;
    private static final int BRIGHT_MARGIN = 10;              // colour samples: peak >= threshold + 10
    private static final int ACCURACY_OK = 90;
    private static final long LED_SETTLE_NS = 250_000_000L;
    private static final long AIM_MS = 1800;                  // after "Point the camera at the tree"
    private static final long BUDGET_MS = 8500;               // skip the slow colour retry after this
    // Real-data cluster centres (2026-10-19), used when a colour gets too few samples.
    private static final double[][] DEFAULT_MODEL = {
            {156, 118, 25, 0, 25}, {114, 117, 25, 0, 25}, {128, 150, 25, 0, 25}, {128, 128, 36, 0, 36}};

    private static final class Failure extends Exception {
        final int reason;

        Failure(int reason, String why) {
            super(why);
            this.reason = reason;
        }
    }

    private static final class Request {
        final int threshold;
        final long minTs;
        int skip;

        Request(int threshold, long minTs, int skip) {
            this.threshold = threshold;
            this.minTs = minTs;
            this.skip = skip;
        }
    }

    private static final class Frame {
        final float[] spots;
        final long exposureNs;
        final int iso;

        Frame(float[] spots, long exposureNs, int iso) {
            this.spots = spots;
            this.exposureNs = exposureNs;
            this.iso = iso;
        }

        int n() {
            return spots.length / Detector.STRIDE;
        }
    }

    private final Host host;
    private final Cam2 cam;
    private final int nLeds;
    private final long aimUntilMs;           // uptimeMillis: AF not before this
    private final boolean realtime;          // image timestamps on the elapsedRealtime clock
    private final ArrayBlockingQueue<Frame> frames = new ArrayBlockingQueue<>(1);
    private volatile Request pending;
    private volatile boolean cancelled;
    private volatile Thread worker;
    private int level = -1;                  // LED level last sent
    private long ledReadyNs;                 // elapsedRealtime when the LEDs show the last command
    private long t0;

    AutoCalibrator(Host host, Cam2 cam, int nLeds, long enteredAtMs) {
        this.host = host;
        this.cam = cam;
        this.nLeds = nLeds;
        aimUntilMs = enteredAtMs + AIM_MS;
        realtime = cam.timestampSource == CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME;
    }

    void cancel() {
        cancelled = true;
        Thread w = worker;
        if (w != null) w.interrupt();
    }

    /** Camera thread: detect on the frame a measurement is waiting for. */
    void onImage(Image img) {
        Request r = pending;
        if (r == null || cancelled) return;
        if (img.getTimestamp() < r.minTs) return;
        if (r.skip > 0) {
            r.skip--;
            return;
        }
        pending = null;
        Image.Plane[] p = img.getPlanes();
        float[] spots = Detector.detect(p[0].getBuffer(), img.getWidth(), img.getHeight(), p[0].getRowStride(),
                p[1].getBuffer(), p[2].getBuffer(), p[2].getRowStride(), p[2].getPixelStride(), r.threshold);
        frames.offer(new Frame(spots, cam.actualExposureNs, cam.actualIso));
    }

    @Override
    public void run() {
        worker = Thread.currentThread();
        t0 = SystemClock.uptimeMillis();
        try {
            Result r = calibrate();
            if (cancelled) throw new Failure(FAIL_CANCELLED, "cancelled");
            host.calibrated(this, r);
        } catch (Failure f) {
            Log.w(TAG, "failed: " + f.getMessage());
            if (f.reason != FAIL_NO_CONTACT) host.send("Y0");   // don't leave the tree glowing red
            host.failed(this, f.reason);
        } catch (InterruptedException e) {
            host.send("Y0");
            host.failed(this, FAIL_CANCELLED);
        } finally {
            pending = null;
            worker = null;
        }
    }

    private Result calibrate() throws Failure, InterruptedException {
        BrightnessSearch search = new BrightnessSearch(cam.exposureRange.getLower() / 1e6, cam.isoRange.getLower());
        host.say(Voice.CALIBRATING);

        // 1. Dim white for focus and white balance; wait for the camera's first frames and the user to aim.
        host.progress(R.string.cal_connect);
        send("#020202");
        cam.setAwb(CameraMetadata.CONTROL_AWB_MODE_AUTO, false);
        cam.setExposure(4_000_000, 1600);
        long waitCamera = SystemClock.uptimeMillis() + 5000;
        while (cam.resultCount() == 0) {
            if (SystemClock.uptimeMillis() > waitCamera) throw new Failure(FAIL_CAMERA, "no camera frames");
            Thread.sleep(20);
        }
        long aim = aimUntilMs - SystemClock.uptimeMillis();
        if (aim > 0) Thread.sleep(aim);
        checkCancelled();
        host.progress(R.string.cal_focus);
        cam.focusOnce();
        cam.awaitFocus(2500);
        cam.awaitAwb(800);
        String awb = "auto";
        if (cam.awbLockAvailable) {
            cam.setAwb(CameraMetadata.CONTROL_AWB_MODE_AUTO, true);
            awb = "auto-locked";
        }
        checkCancelled();

        // 2. All LEDs in the lit set, level 2, off: the background.
        host.progress(R.string.cal_background);
        send(CodePlan.litAll(nLeds));
        setLevel(2);
        send("Y0");
        ledsChanged();
        Setting start = new Setting(2, 1_000_000, 1600);
        Frame off = grab(BG_DETECT, applyCamera(start));
        int bg0 = backgroundPeak(off.spots);
        int threshold = thresholdFor(bg0);
        double c0 = Math.max(1, off.exposureNs / 1e6 * off.iso);
        search.capForBackground(bg0, c0);   // bright room: keep the background dark, the LEDs do the work
        Log.i(TAG, String.format(Locale.US, "background peak %d at %.0f -> threshold %d, camera gain cap %.0f",
                bg0, c0, threshold, search.camMax));

        // 3. Brightness search on steady red.
        host.progress(R.string.cal_brightness);
        send("Yr");
        ledsChanged();
        List<Meas> pts = new ArrayList<>();
        Setting s = search.start();
        for (int step = 0; step < 4; step++) {
            Meas m = measure(s, threshold);
            pts.add(m);
            Log.i(TAG, String.format(Locale.US, "step %d: %s -> %d spots, median peak %.0f, %.0f %% clipped",
                    step, s, m.n, m.median, 100 * m.sat));
            if (m.good()) break;
            Setting next = search.split(search.next(pts));
            if (next.same(s)) break;
            s = next;
        }
        Meas best = BrightnessSearch.best(pts);
        if (best == null) throw new Failure(FAIL_NO_LIGHTS, "no LEDs seen");

        // Threshold again at the chosen setting (the background scales with the camera gain).
        long camTs = applyCamera(best.s);
        setLevel(best.s.level);
        send("Y0");
        ledsChanged();
        off = grab(BG_DETECT, camTs);
        int bg = backgroundPeak(off.spots);
        threshold = thresholdFor(bg);

        // 4. Colours.
        host.progress(R.string.cal_colours);
        Colours col = colours(threshold, off.spots);
        if (col.accuracy < ACCURACY_OK) {
            host.progress(R.string.cal_colours_retry);
            Log.i(TAG, "colour accuracy " + col.accuracy + " %: trying daylight white balance");
            cam.setAwb(CameraMetadata.CONTROL_AWB_MODE_DAYLIGHT, false);
            Thread.sleep(400);
            Colours day = colours(threshold, off.spots);
            if (day.accuracy > col.accuracy || SystemClock.uptimeMillis() - t0 > BUDGET_MS) {
                col = day;
                awb = "daylight";
            } else {   // back to the auto white balance, settled and locked on white again
                send("#020202");
                cam.setAwb(CameraMetadata.CONTROL_AWB_MODE_AUTO, false);
                Thread.sleep(300);
                cam.awaitAwb(800);
                if (cam.awbLockAvailable) cam.setAwb(CameraMetadata.CONTROL_AWB_MODE_AUTO, true);
                send(CodePlan.litAll(nLeds));
                col = colours(threshold, off.spots);
            }
        }
        send("Y0");

        Result r = new Result();
        r.exposureNs = best.s.exposureNs;
        r.iso = best.s.iso;
        r.level = best.s.level;
        r.threshold = threshold;
        r.model = col.model;
        r.accuracy = col.accuracy;
        r.colourSpots = col.samples;
        r.awb = awb;
        r.backgroundPeak = bg;
        r.medianPeak = best.median;
        r.saturated = best.sat;
        r.spots = best.n;
        r.millis = SystemClock.uptimeMillis() - t0;
        Log.i(TAG, String.format(Locale.US, "done in %d ms: %s, threshold %d, colours %d %% (%s), model %s",
                r.millis, best.s, threshold, r.accuracy, awb, Arrays.toString(r.model)));
        return r;
    }

    // ---- LEDs and camera

    private String send(String cmd) throws Failure {
        checkCancelled();
        String reply = host.send(cmd);
        if (reply == null) throw new Failure(FAIL_NO_CONTACT, "no reply to " + Udp.shorten(cmd));
        return reply;
    }

    private void setLevel(int l) throws Failure {
        if (l == level) return;
        send("V" + l);
        level = l;
        ledsChanged();
    }

    private void ledsChanged() {
        ledReadyNs = SystemClock.elapsedRealtimeNanos() + LED_SETTLE_NS;
    }

    /** Sets the exposure and waits for it; returns the first frame timestamp that has it (0 = unknown). */
    private long applyCamera(Setting s) throws InterruptedException {
        cam.setExposure(s.exposureNs, s.iso);
        return cam.awaitSettings(s.exposureNs, s.iso, 1200);
    }

    /** The next frame taken with the camera settled (camTs) and the LEDs settled (ledReadyNs). */
    private Frame grab(int threshold, long camTs) throws Failure, InterruptedException {
        frames.clear();
        Request r;
        if (realtime) {
            r = new Request(threshold, Math.max(camTs, ledReadyNs), 0);
        } else {   // image timestamps on another clock: wait out the LEDs here, skip a frame to be safe
            long waitMs = (ledReadyNs - SystemClock.elapsedRealtimeNanos()) / 1_000_000;
            if (waitMs > 0) Thread.sleep(waitMs);
            r = new Request(threshold, camTs, 1);
        }
        pending = r;
        Frame f = frames.poll(3, TimeUnit.SECONDS);
        pending = null;
        checkCancelled();
        if (f == null) throw new Failure(FAIL_CAMERA, "no frame");
        return f;
    }

    private Meas measure(Setting s, int threshold) throws Failure, InterruptedException {
        setLevel(s.level);
        long camTs = applyCamera(s);
        Frame f = grab(threshold, camTs);
        int n = f.n();
        float[] peaks = new float[n];
        int clipped = 0;
        for (int i = 0; i < n; i++) {
            peaks[i] = f.spots[i * Detector.STRIDE + 5];
            if (peaks[i] >= BrightnessSearch.SATURATED) clipped++;
        }
        Arrays.sort(peaks);
        double median = n == 0 ? 0 : (n % 2 == 1 ? peaks[n / 2] : 0.5 * (peaks[n / 2 - 1] + peaks[n / 2]));
        double expMs = f.exposureNs > 0 ? f.exposureNs / 1e6 : s.exposureNs / 1e6;
        int iso = f.iso > 0 ? f.iso : s.iso;
        return new Meas(s, s.level * expMs * iso, n, median, n == 0 ? 0 : (double) clipped / n);
    }

    // ---- threshold

    /**
     * The background's brightest spots, ignoring the top few (a lamp or a reflection is static
     * and the engine treats it as grey noise anyway); 0 if there are none.
     */
    /**
     * How bright the background is with the LEDs off: the 75th percentile of its spots' peaks, and
     * only when there are enough of them to be a lit scene (walls, sky). A lamp or a window in an
     * otherwise dark garden is a handful of bright spots: the tracker ignores those as static, and
     * they must not cap the camera gain (that cost the dim, deep LEDs on 2026-10-20: 151 spots
     * instead of 484).
     */
    private static int backgroundPeak(float[] spots) {
        int n = spots.length / Detector.STRIDE;
        if (n < BG_MIN_SPOTS) return 0;
        float[] peaks = new float[n];
        for (int i = 0; i < n; i++) peaks[i] = spots[i * Detector.STRIDE + 5];
        Arrays.sort(peaks);
        return Math.round(peaks[Math.min(n - 1, (3 * n) / 4)]);
    }

    private static int thresholdFor(int backgroundPeak) {
        return (int) clamp(Math.max(MIN_THRESHOLD, Math.round(1.5 * backgroundPeak)), MIN_THRESHOLD, MAX_THRESHOLD);
    }

    // ---- colours

    static final class Colours {
        double[] model;
        int accuracy;
        int[] samples;
    }

    private Colours colours(int threshold, float[] offSpots) throws Failure, InterruptedException {
        String[] cmds = {"Yr", "Yg", "Yb"};
        float[][] by = new float[3][];
        for (int c = 0; c < 3; c++) {
            send(cmds[c]);
            ledsChanged();
            by[c] = grab(threshold, 0).spots;
        }
        Colours col = fitColours(by, offSpots, threshold);
        Log.i(TAG, "colour accuracy " + col.accuracy + " % from " + Arrays.toString(col.samples));
        return col;
    }

    /**
     * Gaussians per colour from the bright spots of its frame, a grey class from the dim spots
     * (and the background frame), and the share of bright spots nearest to their own colour.
     */
    static Colours fitColours(float[][] byColour, float[] offSpots, int threshold) {
        Colours out = new Colours();
        out.model = new double[LiveNative.COLOUR_MODEL_LEN];
        out.samples = new int[4];
        int maxN = offSpots.length / Detector.STRIDE;
        for (float[] f : byColour) maxN += f.length / Detector.STRIDE;
        float[] gx = new float[maxN], gy = new float[maxN];
        int ng = 0;
        for (int c = 0; c < 3; c++) {
            float[] f = byColour[c];
            int n = f.length / Detector.STRIDE;
            float[] x = new float[n], y = new float[n];
            int k = 0;
            for (int i = 0; i < n; i++) {
                int o = i * Detector.STRIDE;
                if (f[o + 5] >= threshold + BRIGHT_MARGIN) {
                    x[k] = f[o + 3];
                    y[k] = f[o + 4];
                    k++;
                } else {
                    gx[ng] = f[o + 3];
                    gy[ng] = f[o + 4];
                    ng++;
                }
            }
            double[] g = k >= 5 ? gaussian(x, y, k, 4) : DEFAULT_MODEL[c].clone();
            System.arraycopy(g, 0, out.model, 5 * c, 5);
            out.samples[c] = k;
        }
        for (int i = 0; i < offSpots.length / Detector.STRIDE; i++) {
            gx[ng] = offSpots[i * Detector.STRIDE + 3];
            gy[ng] = offSpots[i * Detector.STRIDE + 4];
            ng++;
        }
        double[] grey = ng >= 10 ? gaussian(gx, gy, ng, 9) : DEFAULT_MODEL[3].clone();
        System.arraycopy(grey, 0, out.model, 15, 5);
        out.samples[3] = ng;

        int ok = 0, all = 0;
        for (int c = 0; c < 3; c++) {
            float[] f = byColour[c];
            for (int i = 0; i < f.length / Detector.STRIDE; i++) {
                int o = i * Detector.STRIDE;
                if (f[o + 5] < threshold + BRIGHT_MARGIN) continue;
                int bestC = 0;
                double bestD = Double.MAX_VALUE;
                for (int k = 0; k < 3; k++) {
                    double dx = f[o + 3] - out.model[5 * k], dy = f[o + 4] - out.model[5 * k + 1];
                    double d = dx * dx + dy * dy;
                    if (d < bestD) {
                        bestD = d;
                        bestC = k;
                    }
                }
                if (bestC == c) ok++;
                all++;
            }
        }
        out.accuracy = all > 0 ? Math.round(100f * ok / all) : 0;
        return out;
    }

    /**
     * {mx, my, cxx, cxy, cyy} of the points within 3.5 robust sigmas of the median (so glow and
     * stray spots do not widen the class), variances at least floorVar.
     */
    static double[] gaussian(float[] x, float[] y, int n, double floorVar) {
        double mx = median(x, n), my = median(y, n);
        double sx = Math.max(2, 1.4826 * mad(x, n, mx)), sy = Math.max(2, 1.4826 * mad(y, n, my));
        double ax = 0, ay = 0;
        int k = 0;
        for (int i = 0; i < n; i++) {
            if (Math.abs(x[i] - mx) > 3.5 * sx || Math.abs(y[i] - my) > 3.5 * sy) continue;
            ax += x[i];
            ay += y[i];
            k++;
        }
        boolean all = k < 3;
        if (all) {
            ax = ay = 0;
            for (int i = 0; i < n; i++) {
                ax += x[i];
                ay += y[i];
            }
            k = n;
        }
        ax /= k;
        ay /= k;
        double cxx = 0, cxy = 0, cyy = 0;
        for (int i = 0; i < n; i++) {
            if (!all && (Math.abs(x[i] - mx) > 3.5 * sx || Math.abs(y[i] - my) > 3.5 * sy)) continue;
            double dx = x[i] - ax, dy = y[i] - ay;
            cxx += dx * dx;
            cxy += dx * dy;
            cyy += dy * dy;
        }
        cxx = Math.max(floorVar, cxx / Math.max(1, k - 1));
        cyy = Math.max(floorVar, cyy / Math.max(1, k - 1));
        cxy /= Math.max(1, k - 1);
        double lim = 0.95 * Math.sqrt(cxx * cyy);
        cxy = clamp(cxy, -lim, lim);
        return new double[]{ax, ay, cxx, cxy, cyy};
    }

    private static double median(float[] v, int n) {
        float[] c = Arrays.copyOf(v, n);
        Arrays.sort(c);
        return n % 2 == 1 ? c[n / 2] : 0.5 * (c[n / 2 - 1] + c[n / 2]);
    }

    private static double mad(float[] v, int n, double m) {
        float[] d = new float[n];
        for (int i = 0; i < n; i++) d[i] = (float) Math.abs(v[i] - m);
        return median(d, n);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private void checkCancelled() throws Failure {
        if (cancelled) throw new Failure(FAIL_CANCELLED, "cancelled");
    }
}
