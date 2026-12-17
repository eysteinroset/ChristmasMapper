package no.mappedchristmas.mapper;

/**
 * Maps landscape camera image pixels (W x H, sensor orientation 90°) to a portrait view:
 * rotate 90° clockwise, then scale to fit inside the view (letterboxed), centred, so
 * the whole image the detector sees is on screen.
 */
public class ImageToScreen {
    private final int imgW, imgH;
    private float scale, ox, oy;

    public ImageToScreen(int imgW, int imgH) {
        this.imgW = imgW;
        this.imgH = imgH;
    }

    public void setViewport(int vw, int vh) {
        // Portrait image is imgH wide and imgW tall.
        scale = Math.min(vw / (float) imgH, vh / (float) imgW);
        ox = (vw - imgH * scale) / 2f;
        oy = (vh - imgW * scale) / 2f;
    }

    public float scale() {
        return scale;
    }

    /** Image (x, y) -> screen (x, y). */
    public float sx(float x, float y) {
        return ox + (imgH - y) * scale;
    }

    public float sy(float x, float y) {
        return oy + x * scale;
    }

    /** Screen rectangle of the whole image: x0, y0, x1, y1. */
    public float[] corners() {
        return new float[]{ox, oy, ox + imgH * scale, oy + imgW * scale};
    }

    /**
     * Texture coordinates for screen TL, TR, BL, BR (before the SurfaceTexture matrix).
     * The preview buffer already carries a rotation from the camera service, so this is
     * tuned empirically on the A56 rather than derived from the sensor orientation.
     */
    public float[] cornerUv() {
        return new float[]{0f, 1f, 1f, 1f, 0f, 0f, 1f, 0f};
    }
}
