package no.mappedchristmas.mapper;

/**
 * JNI bridge to the live mapper engine (cpp/live/live.hpp through cpp/live/jni_live.cpp).
 * Static natives over a handle from create(). Times are nanoseconds on the elapsedRealtime clock
 * (camera Image.getTimestamp(), SensorEvent.timestamp, SystemClock.elapsedRealtimeNanos());
 * the JNI layer converts them to seconds. Thread rules as in live.hpp: frame() on the camera
 * thread, gyro()/rotation() on the sensor thread, the rest from one other thread at a time.
 * Use {@link LiveEngine}, which makes calls after destroy() harmless.
 */
public final class LiveNative {
    static {
        System.loadLibrary("live");
    }

    private LiveNative() {}

    // snapshot(): ints[]
    public static final int I_PHASE = 0, I_TOTAL = 1, I_MAPPED = 2, I_APPROX = 3, I_INTERP = 4, I_SEEN = 5,
            I_MERGED = 6, I_LIT = 7, I_TRACKS = 8, I_POSE_VALID = 9, I_SCALE_KNOWN = 10, I_N_TRAIL = 11,
            I_N_EXPECTED = 12, I_N_TRACKS2D = 13, I_N_REGIONS = 14, I_GLIMPSE = 15, I_HUNT_LIT = 16, I_CLOSE = 17,
            I_DEAD_RECKONED = 18, N_INTS = 19;
    // snapshot(): doubles[] (R row-major, x_cam = R * X_tree + t)
    public static final int D_R = 0, D_T = 9, D_FOCAL = 12, D_K1 = 13, D_TREE_HEIGHT = 14, D_TREE_RADIUS = 15,
            D_AZ_COVERED = 16, D_AZ_NOW = 17, D_FPS = 18, D_MS = 19, D_CAM_DISTANCE = 20, D_CAM_AXIS = 21,
            D_CAM_PITCH = 22, D_HUNT = 23, N_DOUBLES = 35;
    /** D_HUNT + …: active (0/1), x, y, z, radius, n_leds, suggested camera position xyz, viewing direction xyz. */
    public static final int H_ACTIVE = 0, H_X = 1, H_RADIUS = 4, H_N = 5, H_VIEW = 6, H_LOOK = 9;
    // snapshot(): per-item strides of the float arrays
    public static final int LED_STRIDE = 7;     // status, x, y, z, sigma, lit (0/1), hunt (0/1)
    public static final int TRACK_STRIDE = 6;   // x, y, r (image px), status, led (0 = unknown), ours (0/1: ring it)
    /** Where unmapped LEDs must be: x, y, z, radius (tree frame), count, state (0 never seen, 1 glimpsed, 2 hunted now). */
    public static final int REGION_STRIDE = 6, MAX_REGIONS = 400;
    /** Expected positions of missing LEDs: x, y, z (tree frame), state (0 never decoded, 1 seen, 2 blob), led id (0 = blob). */
    public static final int EXPECTED_STRIDE = 5;
    public static final int MAX_TRACKS = 4000, MAX_TRAIL = 600;
    // live::Phase, live::LedStatus, live::TrackStatus
    public static final int PHASE_IDLE = 0, PHASE_BOOTSTRAP = 1, PHASE_MAPPING = 2, PHASE_STUBBORN = 3,
            PHASE_FINISHED = 4;
    public static final int LED_UNKNOWN = 0, LED_SEEN = 1, LED_MAPPED = 2, LED_APPROX = 3, LED_INTERP = 4, LED_GLIMPSE = 5;
    public static final int TRACK_NEW = 0, TRACK_DECODING = 1, TRACK_IDENTIFIED = 2, TRACK_MAPPED = 3,
            TRACK_MERGED = 4, TRACK_NOISE = 5, TRACK_STATIC = 6;
    /** setColourModel(): {mx, my, cxx, cxy, cyy} in (cr, cb) for R, G, B, grey. */
    public static final int COLOUR_MODEL_LEN = 20;

    /**
     * configJson: n_leds, chains [..], column_len, led_spacing_m, codes ["RGB…" × n_leds],
     * code_index [..], code_hz, max_lit, width, height, focal_px, walk_mode.
     * Throws IllegalArgumentException if it cannot be read.
     */
    public static native long create(String configJson);

    public static native void destroy(long handle);

    public static native void setColourModel(long handle, double[] model);

    /** spots = the detector's [x, y, r, cr, cb, peak] × n, passed as is. */
    public static native void frame(long handle, long tNs, long exposureNs, float[] spots, int n);

    /** rad/s, device axes. */
    public static native void gyro(long handle, long tNs, float wx, float wy, float wz);

    /** Game rotation vector as a quaternion, device -> world. */
    public static native void rotation(long handle, long tNs, float qw, float qx, float qy, float qz);

    /** A command sent to the ESP32 and its reply; tNs = when the reply arrived. */
    public static native void commandDone(long handle, long tNs, String cmd, String reply);

    /** No reply after all tries. */
    public static native void commandFailed(long handle, String cmd);

    public static native void start(long handle);

    /** Global BA + interpolation; blocks for a few seconds. */
    public static native void finish(long handle);

    public static native String[] takeCommands(long handle);

    public static native int[] takePhrases(long handle);

    public static native String exportJson(long handle);

    /**
     * Copies the engine state into preallocated arrays (layouts above; any array may be null)
     * and returns the status line. Counts are capped to the array sizes.
     */
    public static native String snapshot(long handle, int[] ints, double[] doubles, float[] leds, float[] tracks,
                                         float[] trail, float[] expected, float[] regions);
}
