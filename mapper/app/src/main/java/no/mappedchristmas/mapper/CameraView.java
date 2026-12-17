package no.mappedchristmas.mapper;

import android.content.Context;
import android.graphics.SurfaceTexture;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.os.SystemClock;
import android.util.AttributeSet;

import java.util.HashMap;
import java.util.Iterator;
import java.util.Map;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * The camera preview (rotated to portrait, whole image letterboxed, see {@link ImageToScreen})
 * with a ring on every tracked spot, coloured by what the engine knows about it: white = new or
 * decoding, yellow = identified, green = a mapped LED, orange = two LEDs in one blob.
 * Redraws when the camera delivers a frame.
 */
public class CameraView extends GLSurfaceView implements GLSurfaceView.Renderer {
    public interface Listener {
        /** GL thread: the preview texture exists (again); open the camera on it. */
        void onTextureReady(SurfaceTexture texture);
    }

    private static final float[] BG = {0x05 / 255f, 0x08 / 255f, 0x0F / 255f};

    private final BackgroundRenderer background = new BackgroundRenderer();
    private final ImageToScreen map = new ImageToScreen(Cam2.WIDTH, Cam2.HEIGHT);
    private final Draw2D draw = new Draw2D();
    private final float density;
    private volatile Listener listener;

    private final Object lock = new Object();
    private final float[] tracks = new float[LiveNative.MAX_TRACKS * LiveNative.TRACK_STRIDE];
    private int nTracks;
    private final float[] local = new float[tracks.length];   // GL thread copy
    private int vw = 1, vh = 1;

    // Where the missing LEDs must be (stubborn phase): projected with the engine's pose and drawn as
    // big rings that shrink when the LED is seen and fade out once it is placed.
    private float[] expected = new float[0], localExp = new float[0];
    private int nExpected;
    private final double[] pose = new double[LiveNative.N_DOUBLES];
    private boolean poseValid, scaleKnown;
    private static final class Ring {
        float x, y, r;
        long lastMs;
    }
    private final Map<Integer, Ring> rings = new HashMap<>();   // GL thread only
    private static final long FADE_MS = 700;

    public CameraView(Context c) {
        this(c, null);
    }

    public CameraView(Context c, AttributeSet a) {
        super(c, a);
        density = c.getResources().getDisplayMetrics().density;
        setEGLContextClientVersion(2);
        setEGLConfigChooser(8, 8, 8, 8, 0, 0);
        setPreserveEGLContextOnPause(true);
        setRenderer(this);
        setRenderMode(RENDERMODE_WHEN_DIRTY);
    }

    public void setListener(Listener l) {
        listener = l;
    }

    /** The preview texture, or null before the GL surface exists. */
    public SurfaceTexture texture() {
        return background.getSurfaceTexture();
    }

    /** Tracks, expected positions and pose of the latest snapshot (any thread). */
    public void setSnapshot(LiveSnapshot s) {
        synchronized (lock) {
            int n = s.nTracks();
            System.arraycopy(s.tracks, 0, tracks, 0, n * LiveNative.TRACK_STRIDE);
            nTracks = n;
            int ne = s.nExpected(), st = LiveNative.EXPECTED_STRIDE;
            if (expected.length < ne * st) expected = new float[s.expected.length];
            System.arraycopy(s.expected, 0, expected, 0, ne * st);
            nExpected = ne;
            System.arraycopy(s.d, 0, pose, 0, pose.length);
            poseValid = s.poseValid();
            scaleKnown = s.ints[LiveNative.I_SCALE_KNOWN] != 0;
        }
    }

    public void clearTracks() {
        synchronized (lock) {
            nTracks = 0;
            nExpected = 0;
            poseValid = false;
        }
    }

    /** Draws the expected positions (GL thread, inside draw.begin/flush). */
    private void drawExpected(long nowMs) {
        int ne;
        boolean valid, metric;
        synchronized (lock) {
            ne = nExpected;
            if (localExp.length < ne * LiveNative.EXPECTED_STRIDE) localExp = new float[expected.length];
            System.arraycopy(expected, 0, localExp, 0, ne * LiveNative.EXPECTED_STRIDE);
            valid = poseValid;
            metric = scaleKnown;
        }
        final double f = pose[LiveNative.D_FOCAL], k1 = pose[LiveNative.D_K1];
        final double treeH = pose[LiveNative.D_TREE_HEIGHT];
        final float scale = map.scale();
        if (valid) {
            for (int i = 0; i < ne; i++) {
                int o = i * LiveNative.EXPECTED_STRIDE;
                double X = localExp[o], Y = localExp[o + 1], Z = localExp[o + 2];
                int state = (int) localExp[o + 3], led = (int) localExp[o + 4];
                // Tree frame -> camera: x_cam = R * X + t (row-major R).
                double xc = pose[0] * X + pose[1] * Y + pose[2] * Z + pose[9];
                double yc = pose[3] * X + pose[4] * Y + pose[5] * Z + pose[10];
                double zc = pose[6] * X + pose[7] * Y + pose[8] * Z + pose[11];
                if (zc <= 0.05) continue;
                double u = xc / zc, v = yc / zc, d = 1 + k1 * (u * u + v * v);
                float px = (float) (f * u * d + Cam2.WIDTH / 2.0), py = (float) (f * v * d + Cam2.HEIGHT / 2.0);
                if (px < -200 || py < -200 || px > Cam2.WIDTH + 200 || py > Cam2.HEIGHT + 200) continue;
                // The search radius around the expected spot: 15 cm for a never-seen LED, 7 cm once
                // it has been decoded, 10 cm for an anonymous blob. Without a metric scale, a share
                // of the tree height stands in.
                double radM = state == 1 ? 0.07 : state == 2 ? 0.10 : 0.15;
                double rad = metric ? radM : (treeH > 0 ? treeH * radM / 2.2 : 0.1);
                float rPx = (float) (f * rad / zc) * scale;
                rPx = Math.max(14 * density, Math.min(180 * density, rPx));
                int key = led > 0 ? led : -(i + 1);
                Ring ring = rings.get(key);
                if (ring == null) {
                    ring = new Ring();
                    rings.put(key, ring);
                }
                ring.x = map.sx(px, py);
                ring.y = map.sy(px, py);
                ring.r = rPx;
                ring.lastMs = nowMs;
            }
        }
        // Draw, with the ones that just disappeared (placed!) shrinking away.
        for (Iterator<Map.Entry<Integer, Ring>> it = rings.entrySet().iterator(); it.hasNext(); ) {
            Map.Entry<Integer, Ring> e = it.next();
            Ring ring = e.getValue();
            long age = nowMs - ring.lastMs;
            if (age > FADE_MS || (!valid && age > 0)) {
                it.remove();
                continue;
            }
            float k = 1f - age / (float) FADE_MS;        // 1 = current, 0 = gone
            boolean seen = e.getKey() > 0 && k < 1f;      // fading = it was found
            float r = ring.r * (0.25f + 0.75f * k);
            draw.ring(ring.x, ring.y, r, 2.4f * density, seen ? 0.40f : 0.95f, seen ? 0.86f : 0.30f, seen ? 0.48f : 0.25f, 0.9f * k);
            draw.ring(ring.x, ring.y, r + 5 * density, 1.2f * density, 0.95f, 0.30f, 0.25f, 0.35f * k);
        }
    }

    @Override
    public void onSurfaceCreated(GL10 gl, EGLConfig config) {
        GLES20.glClearColor(BG[0], BG[1], BG[2], 1f);
        background.createOnGlThread();
        draw.create();
        SurfaceTexture st = background.getSurfaceTexture();
        st.setOnFrameAvailableListener(t -> requestRender());
        Listener l = listener;
        if (l != null) l.onTextureReady(st);
    }

    @Override
    public void onSurfaceChanged(GL10 gl, int w, int h) {
        GLES20.glViewport(0, 0, w, h);
        vw = w;
        vh = h;
        map.setViewport(w, h);
    }

    @Override
    public void onDrawFrame(GL10 gl) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT);
        GLES20.glDisable(GLES20.GL_BLEND);
        background.draw(map, vw, vh);
        int n;
        synchronized (lock) {
            n = nTracks;
            System.arraycopy(tracks, 0, local, 0, n * LiveNative.TRACK_STRIDE);
        }
        draw.begin(vw, vh);
        drawExpected(SystemClock.uptimeMillis());
        float minR = 5 * density, pad = 2.5f * density, scale = map.scale();
        for (int i = 0; i < n; i++) {
            int o = i * LiveNative.TRACK_STRIDE;
            int status = (int) local[o + 3];
            // a ring means "this is one of our LEDs": lamps, windows and reflections get none
            if (status == LiveNative.TRACK_NOISE || status == LiveNative.TRACK_STATIC || local[o + 5] == 0) continue;
            float x = map.sx(local[o], local[o + 1]), y = map.sy(local[o], local[o + 1]);
            float r = Math.max(local[o + 2] * scale * 1.6f, minR) + pad;
            switch (status) {
                case LiveNative.TRACK_IDENTIFIED:
                    draw.ring(x, y, r, 2.2f * density, 1f, 0.84f, 0.31f, 1f);
                    break;
                case LiveNative.TRACK_MAPPED:
                    draw.ring(x, y, r, 2.2f * density, 0.40f, 0.86f, 0.48f, 1f);
                    break;
                case LiveNative.TRACK_MERGED:
                    draw.ring(x, y, r, 2.2f * density, 0.98f, 0.55f, 0f, 1f);
                    break;
                default:   // new / decoding
                    draw.ring(x, y, r, 1.3f * density, 1f, 1f, 1f, 0.5f);
                    break;
            }
        }
        draw.flush();
    }
}
