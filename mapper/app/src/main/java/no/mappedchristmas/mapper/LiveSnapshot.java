package no.mappedchristmas.mapper;

/** One engine snapshot in preallocated arrays (layout: {@link LiveNative#snapshot}). Reused every tick. */
final class LiveSnapshot {
    final int nLeds;
    final int[] ints = new int[LiveNative.N_INTS];
    final double[] d = new double[LiveNative.N_DOUBLES];
    final float[] leds;
    final float[] tracks = new float[LiveNative.MAX_TRACKS * LiveNative.TRACK_STRIDE];
    final float[] trail = new float[LiveNative.MAX_TRAIL * 3];
    final float[] expected;
    final float[] regions = new float[LiveNative.MAX_REGIONS * LiveNative.REGION_STRIDE];
    String status = "";

    LiveSnapshot(int nLeds) {
        this.nLeds = nLeds;
        leds = new float[nLeds * LiveNative.LED_STRIDE];
        expected = new float[Math.max(1, nLeds) * LiveNative.EXPECTED_STRIDE];
    }

    int phase() {
        return ints[LiveNative.I_PHASE];
    }

    boolean poseValid() {
        return ints[LiveNative.I_POSE_VALID] != 0;
    }

    int nTracks() {
        return Math.min(ints[LiveNative.I_N_TRACKS2D], LiveNative.MAX_TRACKS);
    }

    int nTrail() {
        return Math.min(ints[LiveNative.I_N_TRAIL], LiveNative.MAX_TRAIL);
    }

    int nRegions() {
        return Math.min(ints[LiveNative.I_N_REGIONS], LiveNative.MAX_REGIONS);
    }

    boolean huntActive() {
        return d[LiveNative.D_HUNT + LiveNative.H_ACTIVE] != 0;
    }

    int nExpected() {
        return Math.min(ints[LiveNative.I_N_EXPECTED], expected.length / LiveNative.EXPECTED_STRIDE);
    }

    /** The number on the counter: Mapped + Approx, and Interp once the map is finished. */
    int placed() {
        int n = ints[LiveNative.I_MAPPED] + ints[LiveNative.I_APPROX];
        if (phase() == LiveNative.PHASE_FINISHED) n += ints[LiveNative.I_INTERP];
        return n;
    }
}
