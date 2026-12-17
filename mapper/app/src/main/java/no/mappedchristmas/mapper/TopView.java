package no.mappedchristmas.mapper;

import android.content.Context;
import android.util.AttributeSet;

/**
 * The walk seen from above (tree frame: z up out of the screen, x right, y up). LEDs as dots, the
 * walked trail fading into the past, the phone as a cone pointing where the camera looks, hollow
 * red circles where missing LEDs are expected, and an arc around the tree marking the directions
 * it has been filmed from. Fits itself to the tree and the walk.
 */
public class TopView extends PanelView {
    private static final int BINS = 72;              // coverage arc in 5° steps
    private static final float TAU = 0.08f;          // camera smoothing, s
    private static final float TAU_FIT = 0.4f;       // zoom smoothing, s

    // Latest snapshot (guarded by lock).
    private final Object lock = new Object();
    private float[] leds = new float[0];
    private static final int E = LiveNative.EXPECTED_STRIDE;
    private float[] expected = new float[0];
    private final float[] trail = new float[LiveNative.MAX_TRAIL * 3];
    private int nLeds, nExpected, nTrail, nRegions;
    private final float[] regions = new float[LiveNative.MAX_REGIONS * LiveNative.REGION_STRIDE];
    private final float[] hunt = new float[12];      // LiveNative.H_*
    private final float[] gReg = new float[regions.length], gHunt = new float[12];
    private float pulse;
    private final boolean[] covered = new boolean[BINS];
    private int lastBin = -1;
    private boolean hasPose, poseValid, scaleKnown;
    private float camX, camY, headX, headY;          // camera centre and optical axis on the ground
    private float treeRadius, halfFov = 0.5f;

    // GL thread.
    private float[] gLeds = new float[0], gExp = new float[0];
    private final float[] gTrail = new float[trail.length];
    private final boolean[] gCovered = new boolean[BINS];
    private float extent, sx, sy, shx, shy;          // smoothed zoom, camera, heading
    private boolean smoothed;

    public TopView(Context ctx) {
        this(ctx, null);
    }

    public TopView(Context ctx, AttributeSet a) {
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
            for (int i = 0; i < 12; i++) hunt[i] = (float) s.d[LiveNative.D_HUNT + i];
            nTrail = s.nTrail();
            System.arraycopy(s.trail, 0, trail, 0, nTrail * 3);
            treeRadius = (float) s.d[LiveNative.D_TREE_RADIUS];
            scaleKnown = s.ints[LiveNative.I_SCALE_KNOWN] != 0;
            double f = s.d[LiveNative.D_FOCAL];
            if (f > 100) halfFov = (float) Math.atan(Cam2.HEIGHT / 2.0 / f);   // portrait: image height is across
            poseValid = s.poseValid();
            if (poseValid) {
                double[] d = s.d;
                int r = LiveNative.D_R, t = LiveNative.D_T;
                camX = (float) -(d[r] * d[t] + d[r + 3] * d[t + 1] + d[r + 6] * d[t + 2]);
                camY = (float) -(d[r + 1] * d[t] + d[r + 4] * d[t + 1] + d[r + 7] * d[t + 2]);
                float hx = (float) d[r + 6], hy = (float) d[r + 7];   // camera z axis in the tree frame
                float hl = (float) Math.hypot(hx, hy);
                if (hl > 0.2f) {
                    headX = hx / hl;
                    headY = hy / hl;
                } else {
                    headX = headY = 0;   // looking straight up or down
                }
                hasPose = true;
                markCovered((float) Math.toDegrees(Math.atan2(camY, camX)));
            }
        }
        requestRender();
    }

    /** Marks the camera's direction from the tree (filling small gaps between ticks). */
    private void markCovered(float azDeg) {
        int bin = (int) Math.floor(((azDeg % 360 + 360) % 360) / (360f / BINS)) % BINS;
        if (lastBin >= 0) {
            int diff = ((bin - lastBin) % BINS + BINS) % BINS;
            if (diff > BINS / 2) diff -= BINS;
            if (Math.abs(diff) <= BINS / 12) {   // ≤ 30°: walked, not a jump
                int step = diff > 0 ? 1 : -1;
                for (int b = lastBin; b != bin; b = (b + step + BINS) % BINS) covered[b] = true;
            }
        }
        covered[bin] = true;
        lastBin = bin;
    }

    @Override
    protected boolean render(float dt) {
        int n, ne, nt, nr;
        boolean has, valid, metric;
        float cx, cy, hx, hy, tr, fov;
        synchronized (lock) {
            if (gLeds.length != leds.length) gLeds = new float[leds.length];
            System.arraycopy(leds, 0, gLeds, 0, leds.length);
            if (gExp.length != expected.length) gExp = new float[expected.length];
            System.arraycopy(expected, 0, gExp, 0, nExpected * LiveNative.EXPECTED_STRIDE);
            System.arraycopy(trail, 0, gTrail, 0, nTrail * 3);
            System.arraycopy(covered, 0, gCovered, 0, BINS);
            n = nLeds;
            ne = nExpected;
            nt = nTrail;
            nr = nRegions;
            System.arraycopy(regions, 0, gReg, 0, nr * LiveNative.REGION_STRIDE);
            System.arraycopy(hunt, 0, gHunt, 0, 12);
            has = hasPose;
            valid = poseValid;
            metric = scaleKnown;
            cx = camX;
            cy = camY;
            hx = headX;
            hy = headY;
            tr = treeRadius;
            fov = halfFov;
        }

        // Zoom: the tree, the walk and the expected LEDs all fit, gliding rather than jumping.
        float want = Math.max(0.6f, tr * 1.35f);
        for (int i = 0; i < nt; i++) want = Math.max(want, 1.08f * (float) Math.hypot(gTrail[3 * i], gTrail[3 * i + 1]));
        for (int i = 0; i < ne; i++) want = Math.max(want, 1.1f * (float) Math.hypot(gExp[E * i], gExp[E * i + 1]));
        if (has) want = Math.max(want, 1.12f * (float) Math.hypot(cx, cy));
        boolean moving = false;
        if (extent <= 0) {
            extent = want;
        } else {
            extent += (want - extent) * (1 - (float) Math.exp(-dt / TAU_FIT));
            moving = Math.abs(want - extent) > 0.002f * want;
        }
        if (has) {
            float jump = (float) Math.hypot(cx - sx, cy - sy);
            if (!smoothed || jump > 0.25f * extent) {
                sx = cx;
                sy = cy;
                shx = hx;
                shy = hy;
                smoothed = true;
            } else {
                float a = 1 - (float) Math.exp(-dt / TAU);
                sx += a * (cx - sx);
                sy += a * (cy - sy);
                shx += a * (hx - shx);
                shy += a * (hy - shy);
                moving |= jump > 0.002f * extent || Math.abs(hx - shx) + Math.abs(hy - shy) > 0.002f;
            }
        }

        float ox = vw / 2f, oy = vh / 2f;
        float scale = (Math.min(vw, vh) / 2f - 10 * density) / extent;
        float d = density;

        // Grid: 0.5 m (or 1 m) rings once the scale is known, else rings at the tree's radius.
        if (metric) {
            float step = extent > 3 ? 1f : 0.5f;
            for (float r = step; r <= extent * 1.05f; r += step)
                draw.circle(ox, oy, r * scale, 1f * d, 0.20f, 0.30f, 0.46f, 0.45f);
        } else if (tr > 0) {
            for (int k = 2; k <= 4 && tr * k <= extent * 1.05f; k += 2)
                draw.circle(ox, oy, tr * k * scale, 1f * d, 0.20f, 0.30f, 0.46f, 0.45f);
        }
        float span = extent * scale;
        draw.line(ox - span, oy, ox + span, oy, 1f * d, 0.20f, 0.30f, 0.46f, 0.25f);
        draw.line(ox, oy - span, ox, oy + span, 1f * d, 0.20f, 0.30f, 0.46f, 0.25f);
        if (tr > 0) draw.circle(ox, oy, tr * scale, 1.2f * d, 0.31f, 0.76f, 0.97f, 0.35f);

        // Covered directions: a bright arc over a faint full track around the tree.
        float ra = Math.max(tr * 1.3f, extent * 0.42f) * scale;
        draw.circle(ox, oy, ra, 3f * d, 0.31f, 0.76f, 0.97f, 0.12f);
        float binRad = (float) (2 * Math.PI / BINS);
        for (int b = 0; b < BINS; b++) {
            // world angles grow counter-clockwise and screen y points down, hence the minus;
            // neighbouring bins meet end to end, so a run reads as one arc
            if (gCovered[b]) draw.arc(ox, oy, ra, -b * binRad, -(b + 1) * binRad, 3f * d, 0.31f, 0.76f, 0.97f, 0.9f);
        }

        // Where the unmapped LEDs hide (amber haze), and the spot to film the hunted ones from.
        for (int i = 0; i < nr; i++) {
            int o = i * LiveNative.REGION_STRIDE;
            int state = (int) gReg[o + 5];
            float a = (state == 0 ? 0.14f : 0.22f) + Math.min(0.15f, 0.015f * gReg[o + 4]);
            draw.glow(ox + gReg[o] * scale, oy - gReg[o + 1] * scale, Math.max(gReg[o + 3] * scale * 2.2f, 8 * d),
                    1f, state == 0 ? 0.35f : 0.62f, 0.10f, a);
        }
        if (gHunt[LiveNative.H_ACTIVE] != 0) {
            pulse = (pulse + dt * 1.2f) % 1f;
            float hx0 = ox + gHunt[LiveNative.H_X] * scale, hy0 = oy - gHunt[LiveNative.H_X + 1] * scale;
            float hr = Math.max(gHunt[LiveNative.H_RADIUS] * scale, 6 * d);
            draw.ring(hx0, hy0, hr, 2f * d, 1f, 0.78f, 0.20f, 0.95f);
            draw.ring(hx0, hy0, hr * (1f + 0.5f * pulse), 1.2f * d, 1f, 0.78f, 0.20f, 0.6f * (1 - pulse));
            float vx = gHunt[LiveNative.H_VIEW], vy = gHunt[LiveNative.H_VIEW + 1];
            if (vx != 0 || vy != 0) {   // stand here, look there
                float px = ox + vx * scale, py = oy - vy * scale;
                draw.line(px, py, hx0, hy0, 1.6f * d, 1f, 0.78f, 0.20f, 0.9f, 0.15f);
                draw.ring(px, py, 9 * d, 2f * d, 1f, 0.78f, 0.20f, 0.95f);
            }
            moving = true;
        }

        // Trail, fading into the past; breaks where the pose jumped.
        for (int i = 1; i < nt; i++) {
            float x0 = gTrail[3 * i - 3], y0 = gTrail[3 * i - 2], x1 = gTrail[3 * i], y1 = gTrail[3 * i + 1];
            if (Math.hypot(x1 - x0, y1 - y0) > 0.5f * extent) continue;
            float a0 = 0.08f + 0.62f * (i - 1) / nt, a1 = 0.08f + 0.62f * i / nt;
            draw.line(ox + x0 * scale, oy - y0 * scale, ox + x1 * scale, oy - y1 * scale, 1.6f * d,
                    0.75f, 0.88f, 1f, a0, a1);
        }

        // LEDs: small crisp dots (from above, a whole curtain lies within a few dp: glows would blur into one).
        for (int i = 0; i < n; i++) {
            int o = i * LiveNative.LED_STRIDE;
            int status = (int) gLeds[o];
            if (status == LiveNative.LED_UNKNOWN) continue;
            float x = gLeds[o + 1], y = gLeds[o + 2];
            if (x == 0 && y == 0 && gLeds[o + 3] == 0) continue;
            float px = ox + x * scale, py = oy - y * scale;
            boolean lit = gLeds[o + 5] != 0 || gLeds[o + 6] != 0;
            float rad = (lit ? 1.9f : 1.5f) * d, a = lit ? 0.95f : 0.6f;
            if (status == LiveNative.LED_MAPPED) draw.disc(px, py, rad, 0.30f, 0.86f, 0.45f, a);
            else if (status == LiveNative.LED_APPROX || status == LiveNative.LED_GLIMPSE) draw.disc(px, py, rad, 1f, 0.70f, 0f, a);
            else draw.disc(px, py, 1.3f * d, 0.55f, 0.62f, 0.78f, 0.4f);
        }
        for (int i = 0; i < ne; i++)
            draw.ring(ox + gExp[E * i] * scale, oy - gExp[E * i + 1] * scale, 4 * d, 1.4f * d, 0.90f, 0.22f, 0.21f, 0.95f);

        // The phone: a cone along the camera's ground heading, and a dot.
        if (has) {
            float px = ox + sx * scale, py = oy - sy * scale;
            float r = valid ? 0.31f : 0.6f, g = valid ? 0.76f : 0.65f, b = valid ? 0.97f : 0.72f;
            float hl = (float) Math.hypot(shx, shy);
            if (hl > 0.2f) {
                float ux = shx / hl, uy = shy / hl;
                float len = Math.max(0.25f * extent, Math.min(0.9f * extent, 0.85f * (float) Math.hypot(sx, sy))) * scale;
                float c = (float) Math.cos(fov), s = (float) Math.sin(fov);
                // rotate the heading by ±fov in the world (y up), then flip y for the screen
                float lx = (ux * c - uy * s) * len, ly = (ux * s + uy * c) * len;
                float rx = (ux * c + uy * s) * len, ry = (-ux * s + uy * c) * len;
                draw.tri(px, py, px + lx, py - ly, px + rx, py - ry, r, g, b, valid ? 0.16f : 0.08f);
                draw.line(px, py, px + lx, py - ly, 1.2f * d, r, g, b, valid ? 0.6f : 0.3f, 0f);
                draw.line(px, py, px + rx, py - ry, 1.2f * d, r, g, b, valid ? 0.6f : 0.3f, 0f);
            }
            draw.ring(px, py, 7 * d, 2f * d, r, g, b, valid ? 1f : 0.5f);
            draw.disc(px, py, 3.5f * d, 1f, 1f, 1f, valid ? 1f : 0.5f);
        }
        return moving;
    }
}
