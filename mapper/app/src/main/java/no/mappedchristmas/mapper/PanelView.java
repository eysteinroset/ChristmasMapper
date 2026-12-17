package no.mappedchristmas.mapper;

import android.content.Context;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.util.AttributeSet;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * A rounded GL panel for the live views below the camera. Redraws when new data arrives
 * (~15 Hz) and keeps going at ~60 fps only while something is still gliding into place.
 */
abstract class PanelView extends GLSurfaceView implements GLSurfaceView.Renderer {
    private static final float[] PANEL = {0x0A / 255f, 0x12 / 255f, 0x20 / 255f};
    private static final float[] PAGE = {0x05 / 255f, 0x08 / 255f, 0x0F / 255f};

    protected final Draw2D draw = new Draw2D();
    protected final float density;
    protected int vw = 1, vh = 1;
    private final Runnable redraw = this::requestRender;
    private long lastNs;

    PanelView(Context c, AttributeSet a) {
        super(c, a);
        density = c.getResources().getDisplayMetrics().density;
        setEGLContextClientVersion(2);
        setEGLConfigChooser(8, 8, 8, 8, 0, 0);
        setPreserveEGLContextOnPause(true);
        setRenderer(this);
        setRenderMode(RENDERMODE_WHEN_DIRTY);
    }

    /** GL thread: draw into {@link #draw}; dt = seconds since the last frame. True = keep animating. */
    protected abstract boolean render(float dt);

    @Override
    public void onSurfaceCreated(GL10 gl, EGLConfig config) {
        GLES20.glClearColor(PANEL[0], PANEL[1], PANEL[2], 1f);
        draw.create();
    }

    @Override
    public void onSurfaceChanged(GL10 gl, int w, int h) {
        GLES20.glViewport(0, 0, w, h);
        vw = w;
        vh = h;
    }

    @Override
    public void onDrawFrame(GL10 gl) {
        long now = System.nanoTime();
        float dt = lastNs == 0 ? 0.016f : Math.min(0.25f, (now - lastNs) / 1e9f);
        lastNs = now;
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT);
        draw.begin(vw, vh);
        boolean more = render(dt);
        draw.flush();
        draw.roundCorners(16 * density, PAGE[0], PAGE[1], PAGE[2]);
        draw.flush();
        if (more) {
            removeCallbacks(redraw);
            postDelayed(redraw, 16);
        }
    }
}
