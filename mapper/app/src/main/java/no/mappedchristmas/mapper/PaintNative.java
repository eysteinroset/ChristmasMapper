package no.mappedchristmas.mapper;

/**
 * "Living paint": the firmware's renderer (firmware/livemap/paint.h) on the phone, so the preview
 * moves like the tree. A canvas is CELL bytes per LED: r, g, b, type, a, b.
 */
final class PaintNative {
    static final int CELL = 6;
    static final int SOLID = 0, GLITTER = 1, PULSE = 2, RAINBOW = 3, FIRE = 4, SNOW = 5, RUNNER = 6;

    static {
        System.loadLibrary("paint");
    }

    private PaintNative() {}

    /**
     * Renders n LEDs at time ms into out (3 bytes per LED). cellsB/mix cross-fade to a second canvas
     * (null = none). pos = x, y, z in mm per LED (z up, trunk at 0, x = -32768: no position) or null.
     */
    static native void render(byte[] cellsA, byte[] cellsB, float mix, int n, short[] pos, int ms, byte[] out);
}
