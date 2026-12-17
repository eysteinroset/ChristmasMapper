package no.mappedchristmas.mapper;

import android.content.Context;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.util.AttributeSet;
import android.view.GestureDetector;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * The LED map in 3D. One finger: walk around the tree (left/right) and look from higher or
 * lower (up/down); pinch: zoom; two fingers: move; double tap: back to the start view;
 * tap a light: select it. It turns slowly by itself until touched.
 */
public class MapView extends GLSurfaceView implements GLSurfaceView.Renderer {
    public interface OnSelect {
        void selected(int index);   // index into the map, -1 = none
    }

    private static final float FOV = 45f;
    private static final float[] AMBER = {1f, 0.70f, 0f}, INTERP = {0.85f, 0.28f, 0.24f};

    private LedMap map;
    private OnSelect onSelect;
    private volatile int selected = -1;

    // Camera, orbiting a target point (GL coordinates: y up).
    private final Object camLock = new Object();
    private float yaw, pitch, dist, tx, ty, tz;
    private float homeDist = 2.5f, homeY = 0.5f;
    private float vyaw, vpitch;               // fling, degrees per second
    private boolean auto = true, touching;
    private long lastNs;
    private final float[] mvp = new float[16];
    private int vw = 1, vh = 1;

    private final ScaleGestureDetector scale;
    private final GestureDetector gestures;
    private float lastFx, lastFy;
    private int lastPointers;

    private int pointProg, lineProg;
    private FloatBuffer pointBuf, lineBuf;
    private int pointCount, lineCount;
    private float radius = 0.3f;

    public MapView(Context c) {
        this(c, null);
    }

    public MapView(Context c, AttributeSet a) {
        super(c, a);
        setEGLContextClientVersion(2);
        setEGLConfigChooser(8, 8, 8, 8, 16, 4);
        setRenderer(this);
        setRenderMode(RENDERMODE_CONTINUOUSLY);
        scale = new ScaleGestureDetector(c, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override
            public boolean onScale(ScaleGestureDetector d) {
                synchronized (camLock) {
                    dist = clamp(dist / d.getScaleFactor(), 0.15f, 12f);
                }
                return true;
            }
        });
        gestures = new GestureDetector(c, new GestureDetector.SimpleOnGestureListener() {
            @Override
            public boolean onDown(MotionEvent e) {
                return true;
            }

            @Override
            public boolean onScroll(MotionEvent e1, MotionEvent e2, float dx, float dy) {
                if (e2.getPointerCount() > 1) return false;
                synchronized (camLock) {
                    yaw += dx * 0.3f;
                    pitch = clamp(pitch - dy * 0.3f, -80f, 85f);
                }
                return true;
            }

            @Override
            public boolean onFling(MotionEvent e1, MotionEvent e2, float vx, float vy) {
                if (e2.getPointerCount() > 1) return false;
                synchronized (camLock) {
                    vyaw = -vx * 0.3f;
                    vpitch = vy * 0.3f;
                }
                return true;
            }

            @Override
            public boolean onDoubleTap(MotionEvent e) {
                home();
                return true;
            }

            @Override
            public boolean onSingleTapConfirmed(MotionEvent e) {
                pick(e.getX(), e.getY());
                return true;
            }
        });
        home();
    }

    public void setMap(LedMap m, OnSelect listener) {
        map = m;
        onSelect = listener;
        float r = 0.2f, zMin = Float.MAX_VALUE, zMax = -Float.MAX_VALUE;
        for (int i = 0; i < m.ids.length; i++) {
            r = Math.max(r, (float) Math.hypot(m.xyz[3 * i], m.xyz[3 * i + 1]));
            zMin = Math.min(zMin, m.xyz[3 * i + 2]);
            zMax = Math.max(zMax, m.xyz[3 * i + 2]);
        }
        if (m.ids.length == 0) zMin = zMax = 0.5f;
        radius = r;
        // Look at the middle of the tree from far enough away to see all of it (old maps: height 1; live maps: metres).
        float half = Math.max(0.5f, (zMax - zMin) / 2 + 0.05f);
        homeY = (zMin + zMax) / 2;
        homeDist = Math.max(1.6f, 1.25f / (float) Math.tan(Math.toRadians(FOV / 2)) * Math.max(Math.max(0.55f, r), half));
        home();
        queueEvent(this::buildBuffers);
    }

    public void home() {
        synchronized (camLock) {
            yaw = 25;
            pitch = 15;
            dist = homeDist;
            tx = 0;
            ty = homeY;
            tz = 0;
            vyaw = vpitch = 0;
        }
    }

    public void select(int index) {
        selected = index;
        queueEvent(this::buildBuffers);
        if (onSelect != null) onSelect.selected(index);
    }

    private static float clamp(float v, float lo, float hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    // ---- touch

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        int a = e.getActionMasked();
        if (a == MotionEvent.ACTION_DOWN) {
            touching = true;
            auto = false;
            synchronized (camLock) {
                vyaw = vpitch = 0;
            }
        } else if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_CANCEL) {
            touching = false;
        }
        scale.onTouchEvent(e);
        gestures.onTouchEvent(e);
        // Two fingers: move the scene with the midpoint between them.
        int n = e.getPointerCount();
        float fx = 0, fy = 0;
        for (int i = 0; i < n; i++) {
            fx += e.getX(i);
            fy += e.getY(i);
        }
        fx /= n;
        fy /= n;
        if (n >= 2 && lastPointers >= 2 && a == MotionEvent.ACTION_MOVE) pan(fx - lastFx, fy - lastFy);
        lastFx = fx;
        lastFy = fy;
        lastPointers = (a == MotionEvent.ACTION_POINTER_UP || a == MotionEvent.ACTION_UP) ? n - 1 : n;
        return true;
    }

    private void pan(float dx, float dy) {
        synchronized (camLock) {
            float perPx = (float) (2 * dist * Math.tan(Math.toRadians(FOV / 2)) / vh);
            double y = Math.toRadians(yaw), p = Math.toRadians(pitch);
            // Camera right and up vectors.
            float rx = (float) Math.cos(y), rz = (float) -Math.sin(y);
            float ux = (float) (-Math.sin(p) * Math.sin(y)), uy = (float) Math.cos(p), uz = (float) (-Math.sin(p) * Math.cos(y));
            tx -= (rx * dx - ux * dy) * perPx;
            ty -= (-uy * dy) * perPx;
            tz -= (rz * dx - uz * dy) * perPx;
        }
    }

    private void pick(float sx, float sy) {
        if (map == null) return;
        float[] m = new float[16];
        int w, h;
        synchronized (camLock) {
            System.arraycopy(mvp, 0, m, 0, 16);
            w = vw;
            h = vh;
        }
        float maxPx = 28 * getResources().getDisplayMetrics().density;
        int best = -1;
        float bestD = maxPx, bestW = 0;
        float[] in = new float[4], out = new float[4];
        for (int i = 0; i < map.ids.length; i++) {
            gl(map.xyz, i, in);
            in[3] = 1;
            Matrix.multiplyMV(out, 0, m, 0, in, 0);
            if (out[3] <= 0) continue;
            float px = (out[0] / out[3] * 0.5f + 0.5f) * w, py = (1 - (out[1] / out[3] * 0.5f + 0.5f)) * h;
            float d = (float) Math.hypot(px - sx, py - sy);
            // Nearest on screen; among close ones the one in front.
            if (d < bestD - 4 || (d < bestD + 4 && best >= 0 && out[3] < bestW)) {
                bestD = Math.min(d, bestD);
                bestW = out[3];
                best = i;
            }
        }
        select(best == selected ? -1 : best);
    }

    /** Map (x, y, z up) -> GL (x, y up, z). */
    private static void gl(float[] xyz, int i, float[] out) {
        out[0] = xyz[3 * i];
        out[1] = xyz[3 * i + 2];
        out[2] = -xyz[3 * i + 1];
    }

    // ---- GL

    private static final String POINT_VS =
            "uniform mat4 uMvp; uniform float uScale;\n"
                    + "attribute vec3 aPos; attribute vec4 aColor;\n"
                    + "varying vec4 vColor;\n"
                    + "void main() {\n"
                    + "  gl_Position = uMvp * vec4(aPos, 1.0);\n"
                    + "  gl_PointSize = clamp(aColor.a * uScale / gl_Position.w, 3.0, 96.0);\n"
                    + "  vColor = aColor;\n"
                    + "}\n";
    private static final String POINT_FS =
            "precision mediump float;\n"
                    + "varying vec4 vColor;\n"
                    + "void main() {\n"
                    + "  vec2 d = gl_PointCoord - vec2(0.5);\n"
                    + "  float r = length(d) * 2.0;\n"
                    + "  if (r > 1.0) discard;\n"
                    + "  float core = smoothstep(0.45, 0.15, r);\n"
                    + "  float glow = exp(-r * r * 5.0) * 0.55;\n"
                    + "  gl_FragColor = vec4(vColor.rgb * glow + vec3(core), 1.0) * (core + glow);\n"
                    + "}\n";
    private static final String LINE_VS =
            "uniform mat4 uMvp; attribute vec3 aPos; attribute vec4 aColor; varying vec4 vColor;\n"
                    + "void main() { gl_Position = uMvp * vec4(aPos, 1.0); vColor = aColor; }\n";
    private static final String LINE_FS =
            "precision mediump float; varying vec4 vColor; void main() { gl_FragColor = vColor; }\n";

    @Override
    public void onSurfaceCreated(GL10 gl, EGLConfig config) {
        GLES20.glClearColor(0.02f, 0.03f, 0.06f, 1f);
        pointProg = program(POINT_VS, POINT_FS);
        lineProg = program(LINE_VS, LINE_FS);
        buildBuffers();
    }

    @Override
    public void onSurfaceChanged(GL10 gl, int w, int h) {
        GLES20.glViewport(0, 0, w, h);
        synchronized (camLock) {
            vw = w;
            vh = h;
        }
    }

    private void buildBuffers() {
        LedMap m = map;
        // Points: x y z r g b size (size in world units, carried in alpha).
        int n = m == null ? 0 : m.ids.length;
        float[] p = new float[7 * n];
        float[] tmp = new float[3];
        for (int i = 0; i < n; i++) {
            gl(m.xyz, i, tmp);
            // Mapped: a hue per column as before; approximate: amber; interpolated: dim red.
            int st = i < m.status.length ? m.status[i] : LiveNative.LED_MAPPED;
            float[] c = st == LiveNative.LED_APPROX || st == LiveNative.LED_GLIMPSE ? AMBER : st == LiveNative.LED_INTERP ? INTERP
                    : hsv(((m.ids[i] - 1) / 20) / 20f, 0.6f, 1f);
            boolean sel = i == selected;
            System.arraycopy(tmp, 0, p, 7 * i, 3);
            p[7 * i + 3] = sel ? 1 : c[0];
            p[7 * i + 4] = sel ? 1 : c[1];
            p[7 * i + 5] = sel ? 1 : c[2];
            p[7 * i + 6] = sel ? 0.09f : st == LiveNative.LED_INTERP ? 0.032f : 0.045f;
        }
        pointBuf = buffer(p);
        pointCount = n;

        // Floor rings, spokes and the trunk axis: x y z r g b a.
        java.util.ArrayList<Float> l = new java.util.ArrayList<>();
        float R = Math.max(0.5f, (float) Math.ceil(radius * 4) / 4 + 0.25f);
        for (float r = 0.25f; r <= R + 1e-3f; r += 0.25f) {
            int seg = 72;
            for (int s = 0; s < seg; s++) {
                double a0 = 2 * Math.PI * s / seg, a1 = 2 * Math.PI * (s + 1) / seg;
                line(l, (float) (r * Math.cos(a0)), 0, (float) (r * Math.sin(a0)),
                        (float) (r * Math.cos(a1)), 0, (float) (r * Math.sin(a1)), 0.25f, 0.35f, 0.6f, 0.35f);
            }
        }
        for (int s = 0; s < 12; s++) {
            double a = 2 * Math.PI * s / 12;
            line(l, 0, 0, 0, (float) (R * Math.cos(a)), 0, (float) (R * Math.sin(a)), 0.25f, 0.35f, 0.6f, 0.2f);
        }
        line(l, 0, 0, 0, 0, Math.max(1f, homeY * 2), 0, 0.45f, 0.55f, 0.8f, 0.35f);
        float[] la = new float[l.size()];
        for (int i = 0; i < la.length; i++) la[i] = l.get(i);
        lineBuf = buffer(la);
        lineCount = la.length / 7;
    }

    private static void line(java.util.List<Float> l, float x0, float y0, float z0, float x1, float y1, float z1,
                             float r, float g, float b, float a) {
        float[] v = {x0, y0, z0, r, g, b, a, x1, y1, z1, r, g, b, a};
        for (float f : v) l.add(f);
    }

    @Override
    public void onDrawFrame(GL10 gl) {
        long now = System.nanoTime();
        float dt = lastNs == 0 ? 0 : Math.min(0.1f, (now - lastNs) / 1e9f);
        lastNs = now;
        float[] view = new float[16], proj = new float[16], m = new float[16];
        synchronized (camLock) {
            if (!touching) {
                yaw += vyaw * dt;
                pitch = clamp(pitch + vpitch * dt, -80f, 85f);
                float k = (float) Math.exp(-dt * 2.5);
                vyaw *= k;
                vpitch *= k;
                if (auto) yaw += 10f * dt;
            }
            double y = Math.toRadians(yaw), p = Math.toRadians(pitch);
            float ex = tx + (float) (dist * Math.cos(p) * Math.sin(y));
            float ey = ty + (float) (dist * Math.sin(p));
            float ez = tz + (float) (dist * Math.cos(p) * Math.cos(y));
            Matrix.setLookAtM(view, 0, ex, ey, ez, tx, ty, tz, 0, 1, 0);
            Matrix.perspectiveM(proj, 0, FOV, (float) vw / vh, 0.02f, 100f);
            Matrix.multiplyMM(m, 0, proj, 0, view, 0);
            System.arraycopy(m, 0, mvp, 0, 16);
        }
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        GLES20.glEnable(GLES20.GL_BLEND);

        if (lineBuf != null && lineCount > 0) {
            GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA);
            GLES20.glUseProgram(lineProg);
            GLES20.glUniformMatrix4fv(GLES20.glGetUniformLocation(lineProg, "uMvp"), 1, false, m, 0);
            attrib(lineProg, "aPos", lineBuf, 0, 3);
            attrib(lineProg, "aColor", lineBuf, 3, 4);
            GLES20.glDrawArrays(GLES20.GL_LINES, 0, lineCount);
        }
        if (pointBuf != null && pointCount > 0) {
            GLES20.glBlendFunc(GLES20.GL_ONE, GLES20.GL_ONE);   // light adds up
            GLES20.glUseProgram(pointProg);
            GLES20.glUniformMatrix4fv(GLES20.glGetUniformLocation(pointProg, "uMvp"), 1, false, m, 0);
            float scale = (float) (vh / (2 * Math.tan(Math.toRadians(FOV / 2))));
            GLES20.glUniform1f(GLES20.glGetUniformLocation(pointProg, "uScale"), scale);
            attrib(pointProg, "aPos", pointBuf, 0, 3);
            attrib(pointProg, "aColor", pointBuf, 3, 4);
            GLES20.glDrawArrays(GLES20.GL_POINTS, 0, pointCount);
        }
    }

    private static void attrib(int prog, String name, FloatBuffer buf, int offset, int size) {
        int loc = GLES20.glGetAttribLocation(prog, name);
        buf.position(offset);
        GLES20.glVertexAttribPointer(loc, size, GLES20.GL_FLOAT, false, 7 * 4, buf);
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

    private static float[] hsv(float h, float s, float v) {
        float[] out = new float[3];
        int i = (int) Math.floor(h * 6);
        float f = h * 6 - i, p = v * (1 - s), q = v * (1 - f * s), t = v * (1 - (1 - f) * s);
        switch (((i % 6) + 6) % 6) {
            case 0: out[0] = v; out[1] = t; out[2] = p; break;
            case 1: out[0] = q; out[1] = v; out[2] = p; break;
            case 2: out[0] = p; out[1] = v; out[2] = t; break;
            case 3: out[0] = p; out[1] = q; out[2] = v; break;
            case 4: out[0] = t; out[1] = p; out[2] = v; break;
            default: out[0] = v; out[1] = p; out[2] = q; break;
        }
        return out;
    }
}
