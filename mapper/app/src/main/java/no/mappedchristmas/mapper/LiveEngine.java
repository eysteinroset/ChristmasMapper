package no.mappedchristmas.mapper;

import android.os.SystemClock;
import android.util.Log;

import java.util.concurrent.atomic.AtomicInteger;

/**
 * Owns one native engine. Every call is ignored once destroy() has started, and destroy() waits
 * for calls that are still running (the camera, sensor, UDP and UI threads all call in), so no
 * thread can touch a freed engine. An engine error (a C++ exception, rethrown by the JNI layer)
 * is logged instead of taking down whichever thread made the call. No locks or allocations on
 * the hot paths.
 */
final class LiveEngine {
    private static final String TAG = "LiveEngine";

    private final long handle;
    private final AtomicInteger users = new AtomicInteger();
    private volatile boolean closed;
    private volatile long lastErrorLogMs;

    /** Throws IllegalArgumentException if the engine does not accept the configuration. */
    LiveEngine(String configJson) {
        handle = LiveNative.create(configJson);
        if (handle == 0) throw new IllegalArgumentException("engine not created");
    }

    private boolean enter() {
        users.incrementAndGet();
        if (closed) {
            users.decrementAndGet();
            return false;
        }
        return true;
    }

    private void exit() {
        users.decrementAndGet();
    }

    private void error(String where, RuntimeException e) {
        long now = SystemClock.uptimeMillis();
        if (now - lastErrorLogMs < 5000) return;   // a broken frame() would otherwise log 30×/s
        lastErrorLogMs = now;
        Log.e(TAG, where, e);
    }

    void setColourModel(double[] model) {
        if (!enter()) return;
        try {
            LiveNative.setColourModel(handle, model);
        } catch (RuntimeException e) {
            error("setColourModel", e);
        } finally {
            exit();
        }
    }

    void frame(long tNs, long exposureNs, float[] spots, int n) {
        if (!enter()) return;
        try {
            LiveNative.frame(handle, tNs, exposureNs, spots, n);
        } catch (RuntimeException e) {
            error("frame", e);
        } finally {
            exit();
        }
    }

    void gyro(long tNs, float x, float y, float z) {
        if (!enter()) return;
        try {
            LiveNative.gyro(handle, tNs, x, y, z);
        } catch (RuntimeException e) {
            error("gyro", e);
        } finally {
            exit();
        }
    }

    void rotation(long tNs, float w, float x, float y, float z) {
        if (!enter()) return;
        try {
            LiveNative.rotation(handle, tNs, w, x, y, z);
        } catch (RuntimeException e) {
            error("rotation", e);
        } finally {
            exit();
        }
    }

    void commandDone(long tNs, String cmd, String reply) {
        if (!enter()) return;
        try {
            LiveNative.commandDone(handle, tNs, cmd, reply);
        } catch (RuntimeException e) {
            error("commandDone", e);
        } finally {
            exit();
        }
    }

    void commandFailed(String cmd) {
        if (!enter()) return;
        try {
            LiveNative.commandFailed(handle, cmd);
        } catch (RuntimeException e) {
            error("commandFailed", e);
        } finally {
            exit();
        }
    }

    void start() {
        if (!enter()) return;
        try {
            LiveNative.start(handle);
        } catch (RuntimeException e) {
            error("start", e);
        } finally {
            exit();
        }
    }

    /** Blocking (global BA); call off the UI thread. */
    void finish() {
        if (!enter()) return;
        try {
            LiveNative.finish(handle);
        } catch (RuntimeException e) {
            error("finish", e);
        } finally {
            exit();
        }
    }

    /** Never null. */
    String[] takeCommands() {
        if (!enter()) return new String[0];
        try {
            String[] c = LiveNative.takeCommands(handle);
            return c != null ? c : new String[0];
        } catch (RuntimeException e) {
            error("takeCommands", e);
            return new String[0];
        } finally {
            exit();
        }
    }

    /** Never null. */
    int[] takePhrases() {
        if (!enter()) return new int[0];
        try {
            int[] p = LiveNative.takePhrases(handle);
            return p != null ? p : new int[0];
        } catch (RuntimeException e) {
            error("takePhrases", e);
            return new int[0];
        } finally {
            exit();
        }
    }

    /** Null if the engine is gone or failed. */
    String exportJson() {
        if (!enter()) return null;
        try {
            return LiveNative.exportJson(handle);
        } catch (RuntimeException e) {
            error("exportJson", e);
            return null;
        } finally {
            exit();
        }
    }

    /** Fills s; false if the engine is gone (or the snapshot failed). */
    boolean snapshot(LiveSnapshot s) {
        if (!enter()) return false;
        try {
            String st = LiveNative.snapshot(handle, s.ints, s.d, s.leds, s.tracks, s.trail, s.expected, s.regions);
            s.status = st != null ? st : "";
            return true;
        } catch (RuntimeException e) {
            error("snapshot", e);
            return false;
        } finally {
            exit();
        }
    }

    /** Frees the engine once running calls have returned (may wait for finish(): call off the UI thread). */
    void destroy() {
        synchronized (this) {
            if (closed) return;
            closed = true;
        }
        while (users.get() > 0) {
            try {
                Thread.sleep(2);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
        if (users.get() == 0) LiveNative.destroy(handle);
    }
}
