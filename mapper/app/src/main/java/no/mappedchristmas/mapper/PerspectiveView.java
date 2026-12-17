package no.mappedchristmas.mapper;

import android.content.Context;
import android.util.AttributeSet;

import javax.microedition.khronos.opengles.GL10;

/**
 * The 3D map as the phone's camera sees it right now: every placed LED projected with the
 * engine's pose (R, t, focal length, k1) and shown rotated to portrait exactly like the camera
 * image above, so when tracking is right the two pictures match. Green = mapped, amber =
 * approximate, dim = seen/interpolated, hollow red = where a missing LED is expected.
 * Lit LEDs (the ones the camera can see now) are brighter. When the pose is lost the last one
 * is kept, dimmed.
 */
public class PerspectiveView extends PanelView {
    private static final float TAU = 0.05f;          // pose smoothing time constant, s
    private static final double JUMP_COS = Math.cos(Math.toRadians(20));

    private final ImageToScreen map = new ImageToScreen(Cam2.WIDTH, Cam2.HEIGHT);

    // Latest snapshot (guarded by lock).
    private final Object lock = new Object();
    private float[] leds = new float[0];
    private static final int E = LiveNative.EXPECTED_STRIDE;
    private float[] expected = new float[0];
    private int nLeds, nExpected, nRegions;
    private final float[] regions = new float[LiveNative.MAX_REGIONS * LiveNative.REGION_STRIDE];
    private final float[] hunt = new float[5];       // active, x, y, z, radius
    private boolean deadReckoned;
    private final double[] pose = new double[12];    // R (row-major), t of the last valid pose
    private boolean hasPose, poseValid;
    private double focal = 1300, k1;
    private float treeHeight, treeRadius;

    // GL thread.
    private float[] gl = new float[0], glExp = new float[0];
    private final float[] glReg = new float[regions.length], glHunt = new float[5];
    private float pulse;
    private final double[] target = new double[12];
    private final double[] rs = new double[9], cs = new double[3], c = new double[3], ts = new double[3];
    private boolean smoothed;
    private final float[] p0 = new float[3], p1 = new float[3];
    private double f, k, near;

    public PerspectiveView(Context ctx) {
        this(ctx, null);
    }

    public PerspectiveView(Context ctx, AttributeSet a) {
        super(ctx, a);
    }

    /** New engine state (any thread). */
    public void update(LiveSnapshot s) {
        synchronized (lock) {
            int n = s.nLeds * LiveNative.LED_STRIDE;
            if (leds.length != n) leds = new float[n];
            System.arraycopy(s.leds, 0, leds, 0, n);
            nLeds = s.nLeds;
            int ne = s.nExpected();
            if (expected.length < ne * LiveNative.EXPECTED_STRIDE) expected = new float[s.expected.length];
            System.arraycopy(s.expected, 0, expected, 0, ne * LiveNative.EXPECTED_STRIDE);
            nExpected = ne;
            nRegions = s.nRegions();
            System.arraycopy(s.regions, 0, regions, 0, nRegions * LiveNative.REGION_STRIDE);
            for (int i = 0; i < 5; i++) hunt[i] = (float) s.d[LiveNative.D_HUNT + i];
            deadReckoned = s.ints[LiveNative.I_DEAD_RECKONED] != 0;
            poseValid = s.poseValid();
            if (poseValid) {
                System.arraycopy(s.d, LiveNative.D_R, pose, 0, 12);
                hasPose = true;
                if (s.d[LiveNative.D_FOCAL] > 100) focal = s.d[LiveNative.D_FOCAL];
                k1 = s.d[LiveNative.D_K1];
            }
            treeHeight = (float) s.d[LiveNative.D_TREE_HEIGHT];
            treeRadius = (float) s.d[LiveNative.D_TREE_RADIUS];
        }
        requestRender();
    }

    @Override
    public void onSurfaceChanged(GL10 g, int w, int h) {
        super.onSurfaceChanged(g, w, h);
        map.setViewport(w, h);
    }

    @Override
    protected boolean render(float dt) {
        int n, ne, nr;
        boolean valid, dead;
        float th, tr;
        synchronized (lock) {
            if (!hasPose) return false;
            if (gl.length != leds.length) gl = new float[leds.length];
            System.arraycopy(leds, 0, gl, 0, leds.length);
            if (glExp.length != expected.length) glExp = new float[expected.length];
            System.arraycopy(expected, 0, glExp, 0, nExpected * LiveNative.EXPECTED_STRIDE);
            n = nLeds;
            ne = nExpected;
            nr = nRegions;
            System.arraycopy(regions, 0, glReg, 0, nr * LiveNative.REGION_STRIDE);
            System.arraycopy(hunt, 0, glHunt, 0, 5);
            dead = deadReckoned;
            System.arraycopy(pose, 0, target, 0, 12);
            valid = poseValid;
            f = focal;
            k = k1;
            th = treeHeight;
            tr = treeRadius;
        }
        boolean moving = smooth(dt, Math.max(th, 0.5f));
        near = 0.03 * Math.max(th, 0.3f);
        float fade = valid ? (dead ? 0.75f : 1f) : 0.4f;
        float margin = 24 * density;

        // Ground circle and trunk: faint guides that make a wrong pose obvious.
        float gw = 1.1f * density;
        if (tr > 0) {
            double rad = tr * 1.1;
            int segs = 64;
            boolean prev = project(rad, 0, 0, p0);
            for (int s = 1; s <= segs; s++) {
                double a = 2 * Math.PI * s / segs;
                boolean cur = project(rad * Math.cos(a), rad * Math.sin(a), 0, p1);
                if (prev && cur) draw.line(p0[0], p0[1], p1[0], p1[1], gw, 0.31f, 0.76f, 0.97f, 0.28f * fade);
                p0[0] = p1[0];
                p0[1] = p1[1];
                prev = cur;
            }
        }
        if (th > 0 && project(0, 0, 0, p0) && project(0, 0, th, p1))
            draw.line(p0[0], p0[1], p1[0], p1[1], gw, 0.31f, 0.76f, 0.97f, 0.2f * fade);

        // Where the unmapped LEDs hide: an amber haze per region (brighter once glimpsed), drawn
        // under the LEDs. The one being hunted right now gets a pulsing ring.
        for (int i = 0; i < nr; i++) {
            int o = i * LiveNative.REGION_STRIDE;
            if (!project(glReg[o], glReg[o + 1], glReg[o + 2], p0) || outside(p0, margin)) continue;
            float rPx = clamp((float) (f * Math.max(glReg[o + 3], 0.04f) / p0[2]) * map.scale(), 10 * density, 0.45f * vw);
            int state = (int) glReg[o + 5];
            float a = (state == 0 ? 0.10f : 0.17f) + Math.min(0.12f, 0.012f * glReg[o + 4]);
            draw.glow(p0[0], p0[1], rPx * 2.2f, 1f, state == 0 ? 0.35f : 0.62f, 0.10f, a * fade);
        }
        if (glHunt[0] != 0 && project(glHunt[1], glHunt[2], glHunt[3], p0) && !outside(p0, margin)) {
            pulse = (pulse + dt * 1.2f) % 1f;
            float rPx = clamp((float) (f * Math.max(glHunt[4], 0.06f) / p0[2]) * map.scale(), 16 * density, 0.48f * vw);
            draw.ring(p0[0], p0[1], rPx, 2.4f * density, 1f, 0.78f, 0.20f, 0.95f * fade);
            draw.ring(p0[0], p0[1], rPx * (1f + 0.35f * pulse), 1.4f * density, 1f, 0.78f, 0.20f, 0.6f * (1 - pulse) * fade);
            moving = true;
        }

        // LEDs: glow size shrinks with distance (relative to the tree's distance).
        double ref = Math.max(1e-3, Math.sqrt(cs[0] * cs[0] + cs[1] * cs[1] + sq(cs[2] - th * 0.5)));
        float base = 7 * density, lo = 3 * density, hi = 14 * density;
        for (int i = 0; i < n; i++) {
            int o = i * LiveNative.LED_STRIDE;
            int status = (int) gl[o];
            if (status == LiveNative.LED_UNKNOWN) continue;
            float x = gl[o + 1], y = gl[o + 2], z = gl[o + 3];
            if (x == 0 && y == 0 && z == 0) continue;            // no position yet
            if (!project(x, y, z, p0) || outside(p0, margin)) continue;
            boolean lit = gl[o + 5] != 0 || gl[o + 6] != 0;
            float size = clamp((float) (base * ref / p0[2]), lo, hi) * (lit ? 1.15f : 1f);
            float a = (lit ? 1f : 0.55f) * fade;
            switch (status) {
                case LiveNative.LED_MAPPED:
                    draw.glow(p0[0], p0[1], size, 0.26f, 0.85f, 0.42f, a);
                    break;
                case LiveNative.LED_APPROX:
                    draw.glow(p0[0], p0[1], size, 1f, 0.70f, 0f, a);
                    break;
                case LiveNative.LED_GLIMPSE:   // seen for a moment: roughly here
                    draw.ring(p0[0], p0[1], size * 0.45f, 1.2f * density, 1f, 0.70f, 0f, 0.8f * fade);
                    break;
                default:   // seen / interpolated
                    draw.glow(p0[0], p0[1], size * 0.8f, 0.55f, 0.62f, 0.78f, 0.35f * fade);
                    break;
            }
        }
        for (int i = 0; i < ne; i++) {
            if (project(glExp[E * i], glExp[E * i + 1], glExp[E * i + 2], p0) && !outside(p0, margin))
                draw.ring(p0[0], p0[1], 6 * density, 1.6f * density, 0.90f, 0.22f, 0.21f, 0.95f * fade);
        }
        return moving;
    }

    /**
     * Glides the drawn pose towards the engine's (rotation blended and re-orthonormalised, camera
     * centre blended); snaps on big jumps (relocalisation). True while still moving.
     */
    private boolean smooth(float dt, float size) {
        double[] r = target;
        for (int i = 0; i < 3; i++) c[i] = -(r[i] * r[9] + r[3 + i] * r[10] + r[6 + i] * r[11]);   // -R^T t
        double dot = 0, dc = 0;
        for (int i = 0; i < 9; i++) dot += rs[i] * r[i];
        for (int i = 0; i < 3; i++) dc += sq(cs[i] - c[i]);
        boolean jump = !smoothed || (dot - 1) / 2 < JUMP_COS || Math.sqrt(dc) > 0.3 * size;
        boolean moving;
        if (jump) {
            System.arraycopy(r, 0, rs, 0, 9);
            System.arraycopy(c, 0, cs, 0, 3);
            smoothed = true;
            moving = false;
        } else {
            double a = 1 - Math.exp(-dt / TAU);
            for (int i = 0; i < 9; i++) rs[i] += a * (r[i] - rs[i]);
            for (int i = 0; i < 3; i++) cs[i] += a * (c[i] - cs[i]);
            orthonormalise(rs);
            moving = (dot - 1) / 2 < 0.99999 || Math.sqrt(dc) > 1e-3 * size;
        }
        for (int i = 0; i < 3; i++) ts[i] = -(rs[3 * i] * cs[0] + rs[3 * i + 1] * cs[1] + rs[3 * i + 2] * cs[2]);
        return moving;
    }

    /** Tree point -> view pixels (out[0], out[1]) and depth (out[2]); false if behind the camera. */
    private boolean project(double x, double y, double z, float[] out) {
        double xc = rs[0] * x + rs[1] * y + rs[2] * z + ts[0];
        double yc = rs[3] * x + rs[4] * y + rs[5] * z + ts[1];
        double zc = rs[6] * x + rs[7] * y + rs[8] * z + ts[2];
        if (zc < near) return false;
        double xn = xc / zc, yn = yc / zc, d = 1 + k * (xn * xn + yn * yn);
        float u = (float) (f * xn * d + Cam2.WIDTH / 2.0), v = (float) (f * yn * d + Cam2.HEIGHT / 2.0);
        out[0] = map.sx(u, v);
        out[1] = map.sy(u, v);
        out[2] = (float) zc;
        return true;
    }

    private boolean outside(float[] p, float margin) {
        return p[0] < -margin || p[0] > vw + margin || p[1] < -margin || p[1] > vh + margin;
    }

    /** Rows of a nearly-rotation matrix -> exact rotation (Gram-Schmidt, third row = first × second). */
    private static void orthonormalise(double[] r) {
        double n0 = Math.sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
        r[0] /= n0;
        r[1] /= n0;
        r[2] /= n0;
        double d = r[3] * r[0] + r[4] * r[1] + r[5] * r[2];
        r[3] -= d * r[0];
        r[4] -= d * r[1];
        r[5] -= d * r[2];
        double n1 = Math.sqrt(r[3] * r[3] + r[4] * r[4] + r[5] * r[5]);
        r[3] /= n1;
        r[4] /= n1;
        r[5] /= n1;
        r[6] = r[1] * r[5] - r[2] * r[4];
        r[7] = r[2] * r[3] - r[0] * r[5];
        r[8] = r[0] * r[4] - r[1] * r[3];
    }

    private static double sq(double v) {
        return v * v;
    }

    private static float clamp(float v, float lo, float hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
