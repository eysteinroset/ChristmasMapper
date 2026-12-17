package no.mappedchristmas.mapper;

import java.nio.ByteBuffer;

/** JNI bridge to detector.cpp. */
public final class Detector {
    static {
        System.loadLibrary("detector");
    }

    private Detector() {}

    /** Number of floats per spot in the result. */
    public static final int STRIDE = 6;

    /**
     * Finds bright blobs on the Y plane. Returns [x, y, r, cr, cb, peak, ...] with x/y/r in image
     * pixels, cr/cb the blob's mean chroma (128 = neutral; red has high cr, green low both)
     * and peak its brightest luma.
     */
    public static native float[] detect(ByteBuffer yPlane, int w, int h, int yRowStride,
                                        ByteBuffer uPlane, ByteBuffer vPlane, int cRowStride,
                                        int cPixelStride, int threshold);
}
