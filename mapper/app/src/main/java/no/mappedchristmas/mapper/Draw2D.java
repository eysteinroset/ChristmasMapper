package no.mappedchristmas.mapper;

import android.opengl.GLES20;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;

/**
 * A small immediate-mode 2D renderer for the GL views (GLES 2, screen pixels, origin top-left).
 * Triangles and anti-aliased thick lines with per-vertex colour; glowing dots (additive) and
 * anti-aliased rings/discs as point sprites. Fill it every frame between begin() and flush();
 * the arrays and buffers are reused and only grow, so a steady frame allocates nothing.
 * GL thread only; call create() from onSurfaceCreated.
 */
final class Draw2D {
    // Triangles: x, y, across (px from the line centre, 0 for fills), half width (px), r, g, b, a.
    private static final int TRI = 8;
    // Sprites: x, y, size (px), radius (px), width (px), r, g, b, a.
    private static final int SPR = 9;
    private static final float SOLID = 1e4f;   // "half width" of plain triangles: never feathered

    private static final String TRI_VS =
            "uniform vec2 uView;\n"
                    + "attribute vec2 aPos; attribute vec2 aEdge; attribute vec4 aCol;\n"
                    + "varying vec2 vEdge; varying vec4 vCol;\n"
                    + "void main() {\n"
                    + "  vec2 n = aPos / uView * 2.0 - 1.0;\n"
                    + "  gl_Position = vec4(n.x, -n.y, 0.0, 1.0);\n"
                    + "  vEdge = aEdge; vCol = aCol;\n"
                    + "}\n";
    private static final String TRI_FS =
            "precision mediump float;\n"
                    + "varying vec2 vEdge; varying vec4 vCol;\n"
                    + "void main() {\n"
                    + "  float a = clamp(vEdge.y + 0.5 - abs(vEdge.x), 0.0, 1.0) * vCol.a;\n"
                    + "  gl_FragColor = vec4(vCol.rgb * a, a);\n"
                    + "}\n";
    private static final String SPR_VS =
            "uniform vec2 uView;\n"
                    + "attribute vec2 aPos; attribute vec3 aShape; attribute vec4 aCol;\n"
                    + "varying vec3 vShape; varying vec4 vCol;\n"
                    + "void main() {\n"
                    + "  vec2 n = aPos / uView * 2.0 - 1.0;\n"
                    + "  gl_Position = vec4(n.x, -n.y, 0.0, 1.0);\n"
                    + "  gl_PointSize = aShape.x;\n"
                    + "  vShape = aShape; vCol = aCol;\n"
                    + "}\n";
    // A hot white core in a coloured halo, added on top of what is there (light adds up).
    private static final String GLOW_FS =
            "precision mediump float;\n"
                    + "varying vec3 vShape; varying vec4 vCol;\n"
                    + "void main() {\n"
                    + "  float r = length(gl_PointCoord - vec2(0.5)) * 2.0;\n"
                    + "  if (r > 1.0) discard;\n"
                    + "  float core = smoothstep(0.42, 0.12, r);\n"
                    + "  float halo = exp(-r * r * 4.5) * 0.7;\n"
                    + "  vec3 c = vCol.rgb * halo + mix(vCol.rgb, vec3(1.0), 0.5) * core;\n"
                    + "  gl_FragColor = vec4(c * vCol.a, 0.0);\n"
                    + "}\n";
    // A ring of width vShape.z at radius vShape.y (px), anti-aliased; radius 0 = a filled disc.
    private static final String RING_FS =
            "precision mediump float;\n"
                    + "varying vec3 vShape; varying vec4 vCol;\n"
                    + "void main() {\n"
                    + "  float d = length(gl_PointCoord - vec2(0.5)) * vShape.x;\n"
                    + "  float a = clamp(vShape.z * 0.5 + 0.5 - abs(d - vShape.y), 0.0, 1.0) * vCol.a;\n"
                    + "  if (a <= 0.0) discard;\n"
                    + "  gl_FragColor = vec4(vCol.rgb * a, a);\n"
                    + "}\n";

    private float[] tri = new float[TRI * 3 * 1024];
    private float[] glow = new float[SPR * 2048];
    private float[] ring = new float[SPR * 1024];
    private int nTri, nGlow, nRing;              // floats used
    private FloatBuffer triBuf, glowBuf, ringBuf;

    private int triProg, glowProg, ringProg;
    private float maxPointSize = 64;
    private int vw = 1, vh = 1;

    void create() {
        triProg = GlUtil.buildProgram(TRI_VS, TRI_FS);
        glowProg = GlUtil.buildProgram(SPR_VS, GLOW_FS);
        ringProg = GlUtil.buildProgram(SPR_VS, RING_FS);
        float[] range = new float[2];
        GLES20.glGetFloatv(GLES20.GL_ALIASED_POINT_SIZE_RANGE, range, 0);
        if (range[1] > 1) maxPointSize = range[1];
        triBuf = direct(tri.length);
        glowBuf = direct(glow.length);
        ringBuf = direct(ring.length);
    }

    void begin(int w, int h) {
        vw = Math.max(1, w);
        vh = Math.max(1, h);
        nTri = nGlow = nRing = 0;
    }

    // ---- triangles and lines

    private void vertex(float x, float y, float across, float half, float r, float g, float b, float a) {
        if (nTri + TRI > tri.length) tri = grow(tri);
        float[] t = tri;
        int i = nTri;
        t[i] = x;
        t[i + 1] = y;
        t[i + 2] = across;
        t[i + 3] = half;
        t[i + 4] = r;
        t[i + 5] = g;
        t[i + 6] = b;
        t[i + 7] = a;
        nTri += TRI;
    }

    void tri(float x0, float y0, float x1, float y1, float x2, float y2, float r, float g, float b, float a) {
        vertex(x0, y0, 0, SOLID, r, g, b, a);
        vertex(x1, y1, 0, SOLID, r, g, b, a);
        vertex(x2, y2, 0, SOLID, r, g, b, a);
    }

    /** A line w px wide, anti-aliased on its long edges; alpha a0 at the start, a1 at the end. */
    void line(float x0, float y0, float x1, float y1, float w, float r, float g, float b, float a0, float a1) {
        float dx = x1 - x0, dy = y1 - y0;
        float len = (float) Math.sqrt(dx * dx + dy * dy);
        if (len < 1e-3f) return;
        float half = w * 0.5f, ext = half + 1f;           // one extra pixel to fade out in
        float nx = -dy / len * ext, ny = dx / len * ext;
        vertex(x0 + nx, y0 + ny, ext, half, r, g, b, a0);
        vertex(x0 - nx, y0 - ny, -ext, half, r, g, b, a0);
        vertex(x1 + nx, y1 + ny, ext, half, r, g, b, a1);
        vertex(x1 + nx, y1 + ny, ext, half, r, g, b, a1);
        vertex(x0 - nx, y0 - ny, -ext, half, r, g, b, a0);
        vertex(x1 - nx, y1 - ny, -ext, half, r, g, b, a1);
    }

    void line(float x0, float y0, float x1, float y1, float w, float r, float g, float b, float a) {
        line(x0, y0, x1, y1, w, r, g, b, a, a);
    }

    /** An arc (or full circle) as a polyline; angles in radians, screen y down. */
    void arc(float cx, float cy, float rad, float from, float to, float w, float r, float g, float b, float a) {
        int segs = Math.max(6, Math.min(160, (int) (Math.abs(to - from) * rad / 4f)));
        float px = cx + rad * (float) Math.cos(from), py = cy + rad * (float) Math.sin(from);
        for (int s = 1; s <= segs; s++) {
            float ang = from + (to - from) * s / segs;
            float x = cx + rad * (float) Math.cos(ang), y = cy + rad * (float) Math.sin(ang);
            line(px, py, x, y, w, r, g, b, a);
            px = x;
            py = y;
        }
    }

    void circle(float cx, float cy, float rad, float w, float r, float g, float b, float a) {
        arc(cx, cy, rad, 0, (float) (2 * Math.PI), w, r, g, b, a);
    }

    // ---- sprites

    private float[] sprite(float[] s, int n, float x, float y, float size, float radius, float width,
                           float r, float g, float b, float a) {
        if (n + SPR > s.length) s = grow(s);
        s[n] = x;
        s[n + 1] = y;
        s[n + 2] = size;
        s[n + 3] = radius;
        s[n + 4] = width;
        s[n + 5] = r;
        s[n + 6] = g;
        s[n + 7] = b;
        s[n + 8] = a;
        return s;
    }

    /** A glowing light, size px across, added to what is below. */
    void glow(float x, float y, float size, float r, float g, float b, float a) {
        if (size < 1) return;
        glow = sprite(glow, nGlow, x, y, Math.min(size, maxPointSize), 0, 0, r, g, b, a);
        nGlow += SPR;
    }

    /** An anti-aliased ring: centre line at radius px, width px wide. */
    void ring(float x, float y, float radius, float width, float r, float g, float b, float a) {
        float size = 2 * (radius + width * 0.5f + 1.5f);
        if (size > maxPointSize) {   // too big for a point sprite on this GPU: shrink to fit
            float k = maxPointSize / size;
            radius *= k;
            width *= k;
            size = maxPointSize;
        }
        ring = sprite(ring, nRing, x, y, size, radius, width, r, g, b, a);
        nRing += SPR;
    }

    void disc(float x, float y, float radius, float r, float g, float b, float a) {
        ring(x, y, 0, 2 * radius, r, g, b, a);
    }

    /** Paints the outside of rounded corners in the page colour, so the panel looks rounded. */
    void roundCorners(float rad, float r, float g, float b) {
        int segs = 10;
        for (int k = 0; k < 4; k++) {
            float cornerX = (k & 1) == 0 ? 0 : vw, cornerY = (k & 2) == 0 ? 0 : vh;
            float cx = (k & 1) == 0 ? rad : vw - rad, cy = (k & 2) == 0 ? rad : vh - rad;
            // the quarter of the arc that faces this corner
            float start = (float) (Math.atan2(cornerY - cy, cornerX - cx) - Math.PI / 4);
            float px = cx + rad * (float) Math.cos(start), py = cy + rad * (float) Math.sin(start);
            for (int s = 1; s <= segs; s++) {
                float ang = start + (float) (Math.PI / 2) * s / segs;
                float x = cx + rad * (float) Math.cos(ang), y = cy + rad * (float) Math.sin(ang);
                tri(cornerX, cornerY, px, py, x, y, r, g, b, 1f);
                px = x;
                py = y;
            }
        }
    }

    // ---- drawing

    /** Draws triangles/lines, then glows (additive), then rings, and starts over. */
    void flush() {
        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        GLES20.glEnable(GLES20.GL_BLEND);
        if (nTri > 0) {
            triBuf = upload(triBuf, tri, nTri);
            GLES20.glBlendFunc(GLES20.GL_ONE, GLES20.GL_ONE_MINUS_SRC_ALPHA);
            GLES20.glUseProgram(triProg);
            GLES20.glUniform2f(GLES20.glGetUniformLocation(triProg, "uView"), vw, vh);
            int pos = attrib(triProg, "aPos", triBuf, 0, 2, TRI);
            int edge = attrib(triProg, "aEdge", triBuf, 2, 2, TRI);
            int col = attrib(triProg, "aCol", triBuf, 4, 4, TRI);
            GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, nTri / TRI);
            disable(pos, edge, col);
        }
        if (nGlow > 0) {
            glowBuf = upload(glowBuf, glow, nGlow);
            GLES20.glBlendFunc(GLES20.GL_ONE, GLES20.GL_ONE);   // light adds up
            drawSprites(glowProg, glowBuf, nGlow / SPR);
        }
        if (nRing > 0) {
            ringBuf = upload(ringBuf, ring, nRing);
            GLES20.glBlendFunc(GLES20.GL_ONE, GLES20.GL_ONE_MINUS_SRC_ALPHA);
            drawSprites(ringProg, ringBuf, nRing / SPR);
        }
        nTri = nGlow = nRing = 0;
    }

    private void drawSprites(int prog, FloatBuffer buf, int n) {
        GLES20.glUseProgram(prog);
        GLES20.glUniform2f(GLES20.glGetUniformLocation(prog, "uView"), vw, vh);
        int pos = attrib(prog, "aPos", buf, 0, 2, SPR);
        int shape = attrib(prog, "aShape", buf, 2, 3, SPR);
        int col = attrib(prog, "aCol", buf, 5, 4, SPR);
        GLES20.glDrawArrays(GLES20.GL_POINTS, 0, n);
        disable(pos, shape, col);
    }

    private static int attrib(int prog, String name, FloatBuffer buf, int offset, int size, int stride) {
        int loc = GLES20.glGetAttribLocation(prog, name);
        if (loc < 0) return -1;
        buf.position(offset);
        GLES20.glVertexAttribPointer(loc, size, GLES20.GL_FLOAT, false, stride * 4, buf);
        GLES20.glEnableVertexAttribArray(loc);
        return loc;
    }

    private static void disable(int a, int b, int c) {
        if (a >= 0) GLES20.glDisableVertexAttribArray(a);
        if (b >= 0) GLES20.glDisableVertexAttribArray(b);
        if (c >= 0) GLES20.glDisableVertexAttribArray(c);
    }

    private static FloatBuffer upload(FloatBuffer b, float[] data, int n) {
        if (b == null || b.capacity() < n) b = direct(data.length);
        b.clear();
        b.put(data, 0, n);
        b.position(0);
        return b;
    }

    private static FloatBuffer direct(int floats) {
        return ByteBuffer.allocateDirect(Math.max(4, floats) * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
    }

    private static float[] grow(float[] a) {
        float[] b = new float[a.length * 2];
        System.arraycopy(a, 0, b, 0, a.length);
        return b;
    }
}
