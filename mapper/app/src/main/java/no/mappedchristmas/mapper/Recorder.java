package no.mappedchristmas.mapper;

import android.util.Log;

import java.io.BufferedOutputStream;
import java.io.DataOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.FloatBuffer;
import java.nio.charset.StandardCharsets;

/**
 * Records a whole mapping session so the PC can replay it through the same engine (live_replay):
 * every spot of every frame, the gyro and the phone's orientation, and every command with its reply.
 * Format: see mapping/rec.py (JSON header line, then big-endian tagged records). Thread-safe: the
 * camera, sensor and UDP threads all write. No allocations per frame once the spot buffer has grown.
 */
public class Recorder {
    private static final String TAG = "Recorder";

    private DataOutputStream out;
    private File file;
    private int frames;
    private ByteBuffer spotBytes = ByteBuffer.allocate(0);   // big-endian, like DataOutputStream
    private FloatBuffer spotFloats = spotBytes.asFloatBuffer();

    public synchronized boolean isRecording() {
        return out != null;
    }

    public synchronized File file() {
        return file;
    }

    public synchronized int frames() {
        return frames;
    }

    /** Starts a new file; headerJson is one JSON object (no newline). */
    public synchronized void start(File f, String headerJson) throws IOException {
        stop();
        out = new DataOutputStream(new BufferedOutputStream(new FileOutputStream(f), 1 << 16));
        out.write((headerJson + "\n").getBytes(StandardCharsets.UTF_8));
        file = f;
        frames = 0;
        Log.i(TAG, "recording to " + f);
    }

    public synchronized void stop() {
        if (out == null) return;
        try {
            out.close();
        } catch (IOException e) {
            Log.w(TAG, "close", e);
        }
        out = null;
        Log.i(TAG, "stopped: " + frames + " frames in " + file);
    }

    /** One camera frame: all spots as [x, y, r, cr, cb, peak, ...]. */
    public synchronized void frame(long timestampNs, long exposureNs, int iso, float[] s, int n) {
        if (out == null) return;
        int floats = n * Detector.STRIDE;
        if (spotBytes.capacity() < floats * 4) {
            spotBytes = ByteBuffer.allocate(Math.max(floats * 4, 64 * 1024));
            spotFloats = spotBytes.asFloatBuffer();
        }
        try {
            out.writeByte('F');
            out.writeLong(timestampNs);
            out.writeInt((int) exposureNs);
            out.writeInt(iso);
            out.writeInt(n);
            spotFloats.clear();
            spotFloats.put(s, 0, floats);
            out.write(spotBytes.array(), 0, floats * 4);
            frames++;
        } catch (IOException e) {
            fail(e);
        }
    }

    /** Gyroscope, rad/s in device axes. */
    public synchronized void gyro(long tNs, float x, float y, float z) {
        if (out == null) return;
        try {
            out.writeByte('G');
            out.writeLong(tNs);
            out.writeFloat(x);
            out.writeFloat(y);
            out.writeFloat(z);
        } catch (IOException e) {
            fail(e);
        }
    }

    /** Game rotation vector as a quaternion w x y z (device -> world). */
    public synchronized void rotation(long tNs, float w, float x, float y, float z) {
        if (out == null) return;
        try {
            out.writeByte('Q');
            out.writeLong(tNs);
            out.writeFloat(w);
            out.writeFloat(x);
            out.writeFloat(y);
            out.writeFloat(z);
        } catch (IOException e) {
            fail(e);
        }
    }

    /** A command and its reply ("M… -> reply", "K10 -> null" when it got none), at time tNs. */
    public synchronized void text(long tNs, String s) {
        if (out == null) return;
        try {
            byte[] b = s.getBytes(StandardCharsets.UTF_8);
            int len = Math.min(b.length, 30000);
            out.writeByte('C');
            out.writeLong(tNs);
            out.writeShort(len);
            out.write(b, 0, len);
        } catch (IOException e) {
            fail(e);
        }
    }

    /** A full disk must not take the mapping down: stop recording and carry on. */
    private void fail(IOException e) {
        Log.e(TAG, "write failed, recording stopped", e);
        try {
            out.close();
        } catch (IOException ignored) {
        }
        out = null;
    }
}
