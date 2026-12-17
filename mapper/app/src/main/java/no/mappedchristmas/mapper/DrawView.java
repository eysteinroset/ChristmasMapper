package no.mappedchristmas.mapper;

import android.content.Context;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.AttributeSet;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.ViewConfiguration;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.util.Arrays;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * "Draw live": the 3D map as a canvas. The camera is level and aimed at the middle of the tree; it can
 * only walk around it (two fingers dragged left/right) and zoom (pinch). One finger paints; a tap
 * paints one dab (painting waits a moment so the first finger of a pinch leaves no mark). Only the half of the tree
 * that faces the viewer is painted; the back half is dimmed, or hidden with {@link #setHideBack}.
 * Every change goes to {@link Canvas#changed} as (id, rgb, meta).
 *
 * "Living paint": every LED also has a paint type (PaintNative.SOLID .. RUNNER) and two parameters,
 * meta = type << 16 | a << 8 | b, and the preview is rendered by the firmware's own code (PaintNative),
 * so it moves like the tree. The RUNNER paint ("magic stroke") remembers when the brush passed each
 * LED of a stroke; when the finger lifts, a light runs along the stroke in the same tempo, in a loop.
 * {@link #setBook} shows a flip book (saved drawings cross-fading) instead of the canvas.
 */
public class DrawView extends GLSurfaceView implements GLSurfaceView.Renderer {
    public interface Canvas {
        /** On the UI thread: LED id now has colour rgb (0xRRGGBB) and paint meta (type << 16 | a << 8 | b). */
        void changed(int id, int rgb, int meta);

        /** On the UI thread: the view was touched while a book plays. */
        void bookTouched();
    }

    /** The brush that removes paint. */
    public static final int ERASER = -1;

    private static final float FOV = 45f;
    private static final long HOLD_MS = 90;

    private LedMap map;
    private Canvas canvas;
    private int[] colour = new int[0];          // per map index, 0xRRGGBB, 0 = not painted
    private int[] meta = new int[0];            // per map index, type << 16 | a << 8 | b
    private final Object cellLock = new Object();
    private byte[] cells = new byte[0];         // the canvas as the renderer wants it (map index order)
    private short[] posMm = new short[0];       // x, y, z in mm per map index
    private byte[] cellsGl = new byte[0], rgbGl = new byte[0];   // GL thread
    private float[] colGl = new float[0];
    private volatile byte[][] book;             // pages (map index order), or null
    private volatile int bookSec = 6;
    private volatile long bookT0;
    private int brushType = PaintNative.SOLID;
    // The stroke being painted: every LED takes paint once per stroke.
    private int[] strokeMark = new int[0], strokeIdx = new int[0], strokeT = new int[0];
    private int strokeNo = 0, strokeCount = 0;
    private long strokeT0 = -1;
    private volatile boolean hideBack;
    private int brush = 0xFF0000;
    private float brushR = 0.1f;                 // metres (map units)
    private float treeR = 0.5f;

    private final Object camLock = new Object();
    private float yaw = 0, pitch = 0, dist = 2.5f, ty = 0.5f;
    private float homeDist = 2.5f;
    private final float[] mvp = new float[16];
    private float eyeX, eyeZ;                    // horizontal direction to the camera (GL x, z)
    private int vw = 1, vh = 1;
    /** Pixels covered by the top and bottom bars; the tree is centred (and fitted) in the open field between them. */
    private int padTop = 0, padBottom = 0;

    // Touch: one finger paints (PENDING for a moment first), two fingers turn and zoom.
    private static final int IDLE = 0, PENDING = 1, PAINT = 2, MULTI = 4;
    private int state = IDLE;
    private float downX, downY, lastX, lastY, focusX;
    private final float slop;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final Runnable hold = () -> {
        if (state == PENDING) {
            state = PAINT;
            project();
            paintSegment(downX, downY, lastX, lastY);
        }
    };
    private final ScaleGestureDetector scale;

    // Per-event screen projections (UI thread).
    private float[] sx = new float[0], sy = new float[0], sr = new float[0];
    private boolean[] front = new boolean[0];

    private int prog;
    private FloatBuffer posBuf, colBuf;
    private int count;

    public DrawView(Context c) {
        this(c, null);
    }

    public DrawView(Context c, AttributeSet a) {
        super(c, a);
        setEGLContextClientVersion(2);
        setEGLConfigChooser(8, 8, 8, 8, 16, 4);
        setRenderer(this);
        setRenderMode(RENDERMODE_CONTINUOUSLY);
        slop = ViewConfiguration.get(c).getScaledTouchSlop();
        scale = new ScaleGestureDetector(c, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override
            public boolean onScale(ScaleGestureDetector d) {
                synchronized (camLock) {
                    dist = clamp(dist / d.getScaleFactor(), 0.3f, 12f);
                }
                return true;
            }
        });
    }

    public void setMap(LedMap m, Canvas c) {
        map = m;
        canvas = c;
        int n = m.ids.length;
        colour = new int[n];
        meta = new int[n];
        strokeMark = new int[n];
        strokeIdx = new int[n];
        strokeT = new int[n];
        short[] mm = new short[3 * n];
        for (int i = 0; i < 3 * n; i++) mm[i] = (short) Math.max(-32000, Math.min(32000, Math.round(m.xyz[i] * 1000f)));
        synchronized (cellLock) {
            cells = new byte[PaintNative.CELL * n];
            posMm = mm;
        }
        sx = new float[n];
        sy = new float[n];
        sr = new float[n];
        front = new boolean[n];
        float zMin = Float.MAX_VALUE, zMax = -Float.MAX_VALUE;
        float[] radii = new float[n];
        for (int i = 0; i < n; i++) {
            radii[i] = (float) Math.hypot(m.xyz[3 * i], m.xyz[3 * i + 1]);
            zMin = Math.min(zMin, m.xyz[3 * i + 2]);
            zMax = Math.max(zMax, m.xyz[3 * i + 2]);
        }
        if (n == 0) zMin = zMax = 0.5f;
        Arrays.sort(radii);
        treeR = n > 0 ? Math.max(0.1f, radii[(int) (0.97f * (n - 1))]) : 0.5f;
        float half = Math.max(0.3f, (zMax - zMin) / 2 + 0.05f);
        synchronized (camLock) {
            ty = (zMin + zMax) / 2;
            homeDist = 1.15f * Math.max(half, treeR) / (float) Math.tan(Math.toRadians(FOV / 2));
            dist = homeDist;
        }
        float[] p = new float[3 * n], tmp = new float[3];
        for (int i = 0; i < n; i++) {
            gl(m.xyz, i, tmp);
            System.arraycopy(tmp, 0, p, 3 * i, 3);
        }
        FloatBuffer b = buffer(p);
        queueEvent(() -> {
            posBuf = b;
            count = n;
            cellsGl = new byte[PaintNative.CELL * n];
            rgbGl = new byte[3 * n];
            colGl = new float[4 * n];
            colBuf = buffer(colGl);
        });
    }

    /** The widest radius of the tree (map units), for the brush slider. */
    public float treeRadius() {
        return treeR;
    }

    /** type = PaintNative.SOLID .. RUNNER, or ERASER. */
    public void setBrush(int rgb, float radius, int type) {
        brush = rgb & 0xFFFFFF;
        brushR = radius;
        brushType = type;
    }

    /** One LED of the canvas (map index i): arrays, renderer cells and the listener. */
    private void put(int i, int rgb, int m) {
        colour[i] = rgb;
        meta[i] = m;
        synchronized (cellLock) {
            int o = PaintNative.CELL * i;
            cells[o] = (byte) (rgb >> 16);
            cells[o + 1] = (byte) (rgb >> 8);
            cells[o + 2] = (byte) rgb;
            cells[o + 3] = (byte) (m >> 16);
            cells[o + 4] = (byte) (m >> 8);
            cells[o + 5] = (byte) m;
        }
        if (canvas != null) canvas.changed(map.ids[i], rgb, m);
    }

    /**
     * Shows a book instead of the canvas: pages[k] = {rgb by id - 1, meta by id - 1}, sec seconds each
     * with the firmware's cross-fade. null = the canvas again.
     */
    public void setBook(java.util.List<int[][]> pages, int sec) {
        if (pages == null || map == null) {
            book = null;
            return;
        }
        byte[][] b = new byte[pages.size()][PaintNative.CELL * map.ids.length];
        for (int k = 0; k < b.length; k++) {
            int[] rgb = pages.get(k)[0], m = pages.get(k)[1];
            for (int i = 0; i < map.ids.length; i++) {
                int id = map.ids[i], o = PaintNative.CELL * i;
                if (id < 1 || id > rgb.length) continue;
                int c = rgb[id - 1], mm = id <= m.length ? m[id - 1] : 0;
                b[k][o] = (byte) (c >> 16);
                b[k][o + 1] = (byte) (c >> 8);
                b[k][o + 2] = (byte) c;
                b[k][o + 3] = (byte) (mm >> 16);
                b[k][o + 4] = (byte) (mm >> 8);
                b[k][o + 5] = (byte) mm;
            }
        }
        bookSec = Math.max(1, sec);
        bookT0 = SystemClock.uptimeMillis();
        book = b;
    }

    public void setHideBack(boolean hide) {
        hideBack = hide;
    }

    /** Everything black again (the caller clears the tree). */
    public void clearAll() {
        Arrays.fill(colour, 0);
        Arrays.fill(meta, 0);
        synchronized (cellLock) {
            Arrays.fill(cells, (byte) 0);
        }
    }

    /** The canvas by LED id - 1, n LEDs long: {rgb (0 = not painted), meta}. */
    public int[][] snapshot(int n) {
        int[][] out = new int[2][n];
        if (map == null) return out;
        for (int i = 0; i < map.ids.length; i++) {
            int id = map.ids[i];
            if (id >= 1 && id <= n) {
                out[0][id - 1] = colour[i];
                out[1][id - 1] = meta[i];
            }
        }
        return out;
    }

    /** Replaces the whole canvas (by LED id - 1; meta may be shorter) and reports every LED to the Canvas. */
    public void restore(int[] rgb, int[] m) {
        if (map == null) return;
        for (int i = 0; i < map.ids.length; i++) {
            int id = map.ids[i];
            boolean in = id >= 1 && id <= rgb.length;
            put(i, in ? rgb[id - 1] & 0xFFFFFF : 0, in && id <= m.length ? m[id - 1] & 0xFFFFFF : 0);
        }
    }

    private static float clamp(float v, float lo, float hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** Map (x, y, z up) -> GL (x, y up, z). */
    private static void gl(float[] xyz, int i, float[] out) {
        out[0] = xyz[3 * i];
        out[1] = xyz[3 * i + 2];
        out[2] = -xyz[3 * i + 1];
    }

    // ---- touch

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        if (book != null) {
            if (e.getActionMasked() == MotionEvent.ACTION_DOWN && canvas != null) canvas.bookTouched();
            return true;
        }
        scale.onTouchEvent(e);
        int a = e.getActionMasked();
        float x = e.getX(), y = e.getY();
        switch (a) {
            case MotionEvent.ACTION_DOWN:
                state = PENDING;
                downX = lastX = x;
                downY = lastY = y;
                strokeNo++;
                strokeCount = 0;
                strokeT0 = -1;
                ui.postDelayed(hold, HOLD_MS);
                break;
            case MotionEvent.ACTION_POINTER_DOWN:
            case MotionEvent.ACTION_POINTER_UP:
                // Two fingers (or more): walk around and zoom. Stays so until every finger is up.
                ui.removeCallbacks(hold);
                if (state == PAINT) endStroke();
                state = MULTI;
                focusX = focusX(e, a == MotionEvent.ACTION_POINTER_UP ? e.getActionIndex() : -1);
                break;
            case MotionEvent.ACTION_MOVE:
                if (state == PENDING && Math.hypot(x - downX, y - downY) > slop) {
                    ui.removeCallbacks(hold);
                    state = PAINT;
                    project();
                    paintSegment(downX, downY, x, y);
                    lastX = x;
                    lastY = y;
                } else if (state == PAINT) {
                    project();
                    paintSegment(lastX, lastY, x, y);
                    lastX = x;
                    lastY = y;
                } else if (state == MULTI && e.getPointerCount() >= 2) {
                    float fx = focusX(e, -1);
                    turn(fx - focusX);
                    focusX = fx;
                }
                break;
            case MotionEvent.ACTION_UP:
                ui.removeCallbacks(hold);
                if (state == PENDING) {   // a tap: one dab
                    project();
                    paintSegment(downX, downY, downX, downY);
                    state = PAINT;
                }
                if (state == PAINT) endStroke();
                state = IDLE;
                break;
            case MotionEvent.ACTION_CANCEL:
                ui.removeCallbacks(hold);
                if (state == PAINT) endStroke();
                state = IDLE;
                break;
            default:
                break;
        }
        return true;
    }

    /** Mean x of the fingers that are down (skip = the one being lifted, or -1). */
    private static float focusX(MotionEvent e, int skip) {
        float sum = 0;
        int n = 0;
        for (int i = 0; i < e.getPointerCount(); i++) {
            if (i == skip) continue;
            sum += e.getX(i);
            n++;
        }
        return n > 0 ? sum / n : 0;
    }

    /** Walk around the tree: the camera stays level, at the middle height. */
    private void turn(float dx) {
        synchronized (camLock) {
            yaw -= dx * 0.3f;
        }
    }

    /** Screen position, brush radius in pixels and front/back for every LED, with the current camera. */
    private void project() {
        if (map == null) return;
        float[] m = new float[16];
        float ex, ez, w, h;
        synchronized (camLock) {
            System.arraycopy(mvp, 0, m, 0, 16);
            ex = eyeX;
            ez = eyeZ;
            w = vw;
            h = vh;
        }
        float k;
        synchronized (camLock) {
            k = (float) (freeH() / (2 * Math.tan(Math.toRadians(FOV / 2))));
        }
        float[] in = new float[4], out = new float[4];
        for (int i = 0; i < map.ids.length; i++) {
            gl(map.xyz, i, in);
            in[3] = 1;
            front[i] = in[0] * ex + in[2] * ez > 0;
            Matrix.multiplyMV(out, 0, m, 0, in, 0);
            if (out[3] <= 0) {
                front[i] = false;
                continue;
            }
            sx[i] = (out[0] / out[3] * 0.5f + 0.5f) * w;
            sy[i] = (1 - (out[1] / out[3] * 0.5f + 0.5f)) * h;
            sr[i] = brushR * k / out[3];
        }
    }

    /** Paints every front LED within the brush of the segment (x0, y0) -> (x1, y1); once per stroke each. */
    private void paintSegment(float x0, float y0, float x1, float y1) {
        if (map == null) return;
        long now = SystemClock.uptimeMillis();
        if (strokeT0 < 0) strokeT0 = now;
        boolean erase = brushType == ERASER, runner = brushType == PaintNative.RUNNER;
        int rgb = erase ? 0 : brush, m = erase ? 0 : brushType << 16;   // a runner is solid (b = 0) until the stroke ends
        float dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy;
        for (int i = 0; i < map.ids.length; i++) {
            if (!front[i] || strokeMark[i] == strokeNo) continue;
            // Distance from the LED to the segment, in pixels.
            float t = len2 > 0 ? clamp(((sx[i] - x0) * dx + (sy[i] - y0) * dy) / len2, 0, 1) : 0;
            float ddx = sx[i] - (x0 + t * dx), ddy = sy[i] - (y0 + t * dy);
            if (ddx * ddx + ddy * ddy > sr[i] * sr[i]) continue;
            strokeMark[i] = strokeNo;
            if (runner) {
                strokeIdx[strokeCount] = i;
                strokeT[strokeCount++] = (int) (now - strokeT0);
            } else if (colour[i] == rgb && meta[i] == m) {
                continue;
            }
            put(i, rgb, m);
        }
    }

    /** The finger lifted: a magic stroke gets its loop (the time the stroke took + a short pause). */
    private void endStroke() {
        if (brushType != PaintNative.RUNNER || strokeCount == 0 || strokeT0 < 0) return;
        long took = SystemClock.uptimeMillis() - strokeT0;
        int b = (int) clamp((took + 450) / 100f, 6, 255);   // loop length in 0.1 s
        int loop = b * 100;
        for (int k = 0; k < strokeCount; k++) {
            int i = strokeIdx[k];
            if (meta[i] >> 16 != PaintNative.RUNNER) continue;   // painted over since
            int a = Math.min(255, strokeT[k] * 256 / loop);
            put(i, colour[i], PaintNative.RUNNER << 16 | a << 8 | b);
        }
        strokeCount = 0;
    }

    // ---- GL

    private static final String VS =
            "uniform mat4 uMvp; uniform float uScale; uniform vec2 uEye; uniform float uHide;\n"
                    + "attribute vec3 aPos; attribute vec4 aColor;\n"
                    + "varying vec4 vColor;\n"
                    + "void main() {\n"
                    + "  gl_Position = uMvp * vec4(aPos, 1.0);\n"
                    + "  bool back = dot(aPos.xz, uEye) < 0.0;\n"
                    + "  float size = clamp(aColor.a * uScale / gl_Position.w, 3.0, 96.0);\n"
                    + "  if (back && uHide > 0.5) { gl_Position = vec4(2.0, 2.0, 2.0, 1.0); size = 0.0; }\n"
                    + "  gl_PointSize = size;\n"
                    + "  vColor = vec4(aColor.rgb * (back ? 0.3 : 1.0), 1.0);\n"
                    + "}\n";
    private static final String FS =
            "precision mediump float;\n"
                    + "varying vec4 vColor;\n"
                    + "void main() {\n"
                    + "  vec2 d = gl_PointCoord - vec2(0.5);\n"
                    + "  float r = length(d) * 2.0;\n"
                    + "  if (r > 1.0) discard;\n"
                    + "  float core = smoothstep(0.5, 0.15, r);\n"
                    + "  float glow = exp(-r * r * 4.0) * 0.7;\n"
                    + "  vec3 c = mix(vColor.rgb, vec3(1.0), 0.35 * core) * (core + glow);\n"
                    + "  gl_FragColor = vec4(c, 1.0);\n"
                    + "}\n";

    @Override
    public void onSurfaceCreated(GL10 gl, EGLConfig config) {
        GLES20.glClearColor(0.01f, 0.015f, 0.03f, 1f);
        prog = program(VS, FS);
    }

    /** Height (px) of the top and bottom bars drawn over the view. */
    public void setFreeArea(int top, int bottom) {
        synchronized (camLock) {
            padTop = Math.max(0, top);
            padBottom = Math.max(0, bottom);
        }
    }

    /** Height of the open field (call with camLock held). */
    private float freeH() {
        return Math.max(vh * 0.3f, vh - padTop - padBottom);
    }

    @Override
    public void onSurfaceChanged(GL10 gl, int w, int h) {
        GLES20.glViewport(0, 0, w, h);
        synchronized (camLock) {
            vw = w;
            vh = h;
        }
    }

    /** The canvas (or the book) as it looks right now -> colBuf. */
    private void buildColours() {
        int n = count;
        if (cellsGl.length < PaintNative.CELL * n) return;
        byte[][] bk = book;
        byte[] a = cellsGl, b = null;
        float mix = 0;
        long now = SystemClock.uptimeMillis();
        short[] pos;
        synchronized (cellLock) {
            pos = posMm;
            if (bk == null && cells.length == cellsGl.length) System.arraycopy(cells, 0, cellsGl, 0, cells.length);
        }
        if (bk != null && bk.length > 0 && bk[0].length == cellsGl.length) {   // the firmware's showDraw(), on the phone
            long period = bookSec * 1000L, el = now - bookT0;
            int page = (int) ((el / period) % bk.length);
            long within = el % period, fade = period < 2000 ? period / 2 : 1000;
            a = bk[page];
            if (bk.length > 1 && within > period - fade) {
                mix = (float) (within - (period - fade)) / fade;
                b = bk[(page + 1) % bk.length];
            }
        }
        PaintNative.render(a, b, mix, n, pos, (int) now, rgbGl);
        float[] c = colGl;
        for (int i = 0; i < n; i++) {
            int o = PaintNative.CELL * i;
            boolean painted = (a[o] | a[o + 1] | a[o + 2] | a[o + 3]) != 0
                    || (b != null && (b[o] | b[o + 1] | b[o + 2] | b[o + 3]) != 0);
            if (painted) {   // a dim LED still shows on the tree: lift the low end for the screen
                // One factor for all three channels (from the strongest), so the hue stays what it is.
                int r = rgbGl[3 * i] & 255, g = rgbGl[3 * i + 1] & 255, bl = rgbGl[3 * i + 2] & 255;
                int mx = Math.max(r, Math.max(g, bl));
                float k = mx > 0 ? LIFT[mx] / mx : 0;
                c[4 * i] = r * k;
                c[4 * i + 1] = g * k;
                c[4 * i + 2] = bl * k;
                c[4 * i + 3] = 0.05f;   // point size in map units
            } else {
                c[4 * i] = 0.16f;
                c[4 * i + 1] = 0.17f;
                c[4 * i + 2] = 0.2f;
                c[4 * i + 3] = 0.032f;
            }
        }
        colBuf.position(0);
        colBuf.put(c).position(0);
    }

    private static final float[] LIFT = new float[256];

    static {
        for (int i = 0; i < 256; i++) LIFT[i] = (float) Math.pow(i / 255.0, 0.6);
    }

    @Override
    public void onDrawFrame(GL10 gl) {
        if (posBuf != null && colBuf != null) buildColours();
        float[] view = new float[16], proj = new float[16], m = new float[16];
        float ex, ez;
        synchronized (camLock) {
            double y = Math.toRadians(yaw), p = Math.toRadians(pitch);
            ex = (float) (dist * Math.cos(p) * Math.sin(y));
            float ey = ty + (float) (dist * Math.sin(p));
            ez = (float) (dist * Math.cos(p) * Math.cos(y));
            Matrix.setLookAtM(view, 0, ex, ey, ez, 0, ty, 0, 0, 1, 0);
            // Off-axis: fit the view to the open field between the bars and centre it there.
            float fh = freeH();
            Matrix.perspectiveM(proj, 0, FOV, vw / fh, 0.02f, 100f);
            float s = fh / vh, dy = (float) (padBottom - padTop) / vh;
            proj[5] *= s;
            proj[9] = s * proj[9] - dy;
            Matrix.multiplyMM(m, 0, proj, 0, view, 0);
            System.arraycopy(m, 0, mvp, 0, 16);
            eyeX = (float) Math.sin(y);
            eyeZ = (float) Math.cos(y);
        }
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        if (posBuf == null || colBuf == null || count == 0) return;
        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        GLES20.glEnable(GLES20.GL_BLEND);
        GLES20.glBlendFunc(GLES20.GL_ONE, GLES20.GL_ONE);   // light adds up
        GLES20.glUseProgram(prog);
        GLES20.glUniformMatrix4fv(GLES20.glGetUniformLocation(prog, "uMvp"), 1, false, m, 0);
        float k;
        synchronized (camLock) {
            k = (float) (vh / (2 * Math.tan(Math.toRadians(FOV / 2))));
        }
        GLES20.glUniform1f(GLES20.glGetUniformLocation(prog, "uScale"), k);
        GLES20.glUniform2f(GLES20.glGetUniformLocation(prog, "uEye"), eyeX, eyeZ);
        GLES20.glUniform1f(GLES20.glGetUniformLocation(prog, "uHide"), hideBack ? 1f : 0f);
        attrib("aPos", posBuf, 3);
        attrib("aColor", colBuf, 4);
        GLES20.glDrawArrays(GLES20.GL_POINTS, 0, count);
    }

    private void attrib(String name, FloatBuffer buf, int size) {
        int loc = GLES20.glGetAttribLocation(prog, name);
        buf.position(0);
        GLES20.glVertexAttribPointer(loc, size, GLES20.GL_FLOAT, false, size * 4, buf);
        GLES20.glEnableVertexAttribArray(loc);
    }

    private static FloatBuffer buffer(float[] a) {
        FloatBuffer b = ByteBuffer.allocateDirect(Math.max(4, a.length * 4)).order(ByteOrder.nativeOrder()).asFloatBuffer();
        b.put(a).position(0);
        return b;
    }

    private static int program(String vs, String fs) {
        int p = GLES20.glCreateProgram();
        GLES20.glAttachShader(p, shader(GLES20.GL_VERTEX_SHADER, vs));
        GLES20.glAttachShader(p, shader(GLES20.GL_FRAGMENT_SHADER, fs));
        GLES20.glLinkProgram(p);
        return p;
    }

    private static int shader(int type, String src) {
        int s = GLES20.glCreateShader(type);
        GLES20.glShaderSource(s, src);
        GLES20.glCompileShader(s);
        int[] ok = new int[1];
        GLES20.glGetShaderiv(s, GLES20.GL_COMPILE_STATUS, ok, 0);
        if (ok[0] == 0) throw new RuntimeException("shader: " + GLES20.glGetShaderInfoLog(s));
        return s;
    }
}
