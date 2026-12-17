package no.mappedchristmas.mapper;

import android.opengl.GLES20;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;

/** Draws green rings at screen-pixel positions. */
public class RingRenderer {
    private static final String VERT =
            "attribute vec2 a_Position;\n" +   // screen pixels, origin top-left
            "uniform vec2 u_Viewport;\n" +
            "void main() {\n" +
            "  vec2 ndc = a_Position / u_Viewport * 2.0 - 1.0;\n" +
            "  gl_Position = vec4(ndc.x, -ndc.y, 0.0, 1.0);\n" +
            "}\n";
    private static final String FRAG =
            "precision mediump float;\n" +
            "uniform vec4 u_Color;\n" +
            "void main() { gl_FragColor = u_Color; }\n";

    private static final int SEGMENTS = 20;
    private static final int MAX_RINGS = 4000;

    private final FloatBuffer verts;
    private int program, aPosition, uViewport, uColor;
    private final float[] color;
    private float lineWidth = 3f;
    private int ringCount;

    public RingRenderer() {
        this(0.2f, 1f, 0.3f);
    }

    public RingRenderer(float r, float g, float b) {
        color = new float[]{r, g, b, 1f};
        verts = ByteBuffer.allocateDirect(MAX_RINGS * SEGMENTS * 2 * 2 * 4)
                .order(ByteOrder.nativeOrder()).asFloatBuffer();
    }

    public RingRenderer width(float w) {
        lineWidth = w;
        return this;
    }

    public void createOnGlThread() {
        program = GlUtil.buildProgram(VERT, FRAG);
        aPosition = GLES20.glGetAttribLocation(program, "a_Position");
        uViewport = GLES20.glGetUniformLocation(program, "u_Viewport");
        uColor = GLES20.glGetUniformLocation(program, "u_Color");
    }

    /** rings = [x, y, r, ...] in screen pixels. Builds GL_LINES segments. */
    public void setRings(float[] rings, int count) {
        ringCount = Math.min(count, MAX_RINGS);
        verts.clear();
        for (int i = 0; i < ringCount; i++) {
            float cx = rings[i * 3], cy = rings[i * 3 + 1], r = rings[i * 3 + 2];
            for (int s = 0; s < SEGMENTS; s++) {
                double a0 = 2 * Math.PI * s / SEGMENTS, a1 = 2 * Math.PI * (s + 1) / SEGMENTS;
                verts.put(cx + r * (float) Math.cos(a0)).put(cy + r * (float) Math.sin(a0));
                verts.put(cx + r * (float) Math.cos(a1)).put(cy + r * (float) Math.sin(a1));
            }
        }
        verts.position(0);
    }

    public void draw(int viewportW, int viewportH) {
        if (ringCount == 0) return;
        GLES20.glUseProgram(program);
        GLES20.glUniform2f(uViewport, viewportW, viewportH);
        GLES20.glUniform4fv(uColor, 1, color, 0);
        GLES20.glLineWidth(lineWidth);
        GLES20.glVertexAttribPointer(aPosition, 2, GLES20.GL_FLOAT, false, 0, verts);
        GLES20.glEnableVertexAttribArray(aPosition);
        GLES20.glDrawArrays(GLES20.GL_LINES, 0, ringCount * SEGMENTS * 2);
        GLES20.glDisableVertexAttribArray(aPosition);
    }
}
