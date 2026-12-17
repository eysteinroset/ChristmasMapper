package no.mappedchristmas.mapper;

import android.graphics.SurfaceTexture;
import android.opengl.GLES11Ext;
import android.opengl.GLES20;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;

/**
 * Draws the camera stream (a SurfaceTexture) rotated to portrait and scaled to cover
 * the view. The same mapping (see {@link ImageToScreen}) is used for detected spots.
 */
public class BackgroundRenderer {
    private static final String VERT =
            "attribute vec2 a_Position;\n" +    // screen pixels
            "attribute vec2 a_TexCoord;\n" +
            "uniform vec2 u_Viewport;\n" +
            "uniform mat4 u_TexMatrix;\n" +
            "varying vec2 v_TexCoord;\n" +
            "void main() {\n" +
            "  vec2 ndc = a_Position / u_Viewport * 2.0 - 1.0;\n" +
            "  gl_Position = vec4(ndc.x, -ndc.y, 0.0, 1.0);\n" +
            "  v_TexCoord = (u_TexMatrix * vec4(a_TexCoord, 0.0, 1.0)).xy;\n" +
            "}\n";
    private static final String FRAG =
            "#extension GL_OES_EGL_image_external : require\n" +
            "precision mediump float;\n" +
            "varying vec2 v_TexCoord;\n" +
            "uniform samplerExternalOES s_Texture;\n" +
            "void main() { gl_FragColor = texture2D(s_Texture, v_TexCoord); }\n";

    private final FloatBuffer pos = floats(8), tex = floats(8);
    private final float[] texMatrix = new float[16];
    private int textureId = -1;
    private int program, aPosition, aTexCoord, uViewport, uTexMatrix;
    private volatile SurfaceTexture surfaceTexture;   // created on the GL thread, read on the UI thread

    public void createOnGlThread() {
        int[] t = new int[1];
        GLES20.glGenTextures(1, t, 0);
        textureId = t[0];
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, textureId);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
        surfaceTexture = new SurfaceTexture(textureId);

        program = GlUtil.buildProgram(VERT, FRAG);
        aPosition = GLES20.glGetAttribLocation(program, "a_Position");
        aTexCoord = GLES20.glGetAttribLocation(program, "a_TexCoord");
        uViewport = GLES20.glGetUniformLocation(program, "u_Viewport");
        uTexMatrix = GLES20.glGetUniformLocation(program, "u_TexMatrix");
    }

    public SurfaceTexture getSurfaceTexture() {
        return surfaceTexture;
    }

    public void draw(ImageToScreen map, int viewportW, int viewportH) {
        surfaceTexture.updateTexImage();
        surfaceTexture.getTransformMatrix(texMatrix);

        // Quad corners in screen pixels (portrait image area) with the landscape texture
        // coordinate each corner comes from.
        float[] c = map.corners();   // x0,y0, x1,y1 (top-left, bottom-right on screen)
        pos.clear();
        pos.put(c[0]).put(c[1]).put(c[2]).put(c[1]).put(c[0]).put(c[3]).put(c[2]).put(c[3]);
        pos.position(0);
        float[] uv = map.cornerUv();   // uv for TL, TR, BL, BR
        tex.clear();
        tex.put(uv).position(0);

        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, textureId);
        GLES20.glUseProgram(program);
        GLES20.glUniform2f(uViewport, viewportW, viewportH);
        GLES20.glUniformMatrix4fv(uTexMatrix, 1, false, texMatrix, 0);
        GLES20.glVertexAttribPointer(aPosition, 2, GLES20.GL_FLOAT, false, 0, pos);
        GLES20.glVertexAttribPointer(aTexCoord, 2, GLES20.GL_FLOAT, false, 0, tex);
        GLES20.glEnableVertexAttribArray(aPosition);
        GLES20.glEnableVertexAttribArray(aTexCoord);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4);
        GLES20.glDisableVertexAttribArray(aPosition);
        GLES20.glDisableVertexAttribArray(aTexCoord);
    }

    private static FloatBuffer floats(int n) {
        return ByteBuffer.allocateDirect(n * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
    }
}
