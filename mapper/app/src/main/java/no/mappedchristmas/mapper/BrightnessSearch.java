package no.mappedchristmas.mapper;

import java.util.List;
import java.util.Locale;

/**
 * The calibration's brightness search along one axis, gain = LED level × exposure (ms) × ISO:
 * which setting to try next and which measured one to keep. Pure arithmetic (no camera, no LEDs),
 * so it can be exercised on the PC. A low LED level is preferred (less glow in the branches) while
 * the camera stays within 2 ms and ISO 3200; a bright background caps the camera gain instead, so
 * in a lit room the exposure goes down and the LED level up.
 */
final class BrightnessSearch {
    static final int TARGET_PEAK = 150, TARGET_TOL = 30, SATURATED = 250, MIN_SPOTS = 5;
    static final double SAT_MAX = 0.10;                    // at most this share of clipped spots
    static final double CAM_MAX = 2.0 * 3200;              // camera gain = exposure (ms) × ISO
    static final double CAM_BASE = 1.0 * 1600;
    static final double EXP_MAX_MS = 2.0, ISO_MAX = 3200, ISO_BASE = 1600;
    static final double BG_TARGET = 40;                    // background peak acceptable at the camera gain
    static final double GAMMA = 0.6;                       // peak ~ gain^gamma (tone curve), first guess

    static final class Setting {
        final int level;
        final long exposureNs;
        final int iso;

        Setting(int level, long exposureNs, int iso) {
            this.level = level;
            this.exposureNs = exposureNs;
            this.iso = iso;
        }

        double camera() {
            return exposureNs / 1e6 * iso;
        }

        double gain() {
            return level * camera();
        }

        boolean same(Setting o) {
            return o.level == level && Math.abs(o.exposureNs - exposureNs) < exposureNs / 50 + 1000
                    && Math.abs(o.iso - iso) <= Math.max(2, iso / 50);
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "level %d, %.3f ms, ISO %d", level, exposureNs / 1e6, iso);
        }
    }

    /** One measurement: the gain actually used and the spots' median peak and clipped share. */
    static final class Meas {
        final Setting s;
        final double gain, median, sat;
        final int n;

        Meas(Setting s, double gain, int n, double median, double sat) {
            this.s = s;
            this.gain = gain;
            this.n = n;
            this.median = median;
            this.sat = sat;
        }

        boolean seen() {
            return n >= MIN_SPOTS;
        }

        boolean good() {
            return seen() && sat < SAT_MAX && Math.abs(median - TARGET_PEAK) <= TARGET_TOL;
        }
    }

    final double expMinMs, isoMin, camMin;
    double camMax = CAM_MAX;

    BrightnessSearch(double expMinMs, double isoMin) {
        this.expMinMs = Math.max(0.01, expMinMs);
        this.isoMin = Math.max(25, isoMin);
        camMin = this.expMinMs * this.isoMin;
    }

    /** The background's peak bg at camera gain c0: cap the camera gain so the background stays dark. */
    void capForBackground(int bg, double c0) {
        if (bg > 0.75 * BG_TARGET) camMax = clamp(c0 * Math.pow(BG_TARGET / bg, 1 / GAMMA), camMin, CAM_MAX);
    }

    /** 1 ms, ISO 1600, level 2 – unless the background cap forces the camera lower. */
    Setting start() {
        Setting s = new Setting(2, 1_000_000, 1600);
        return s.camera() > camMax ? split(s.gain()) : s;
    }

    /** Gain -> setting: the lowest LED level whose camera part fits under the cap, then exposure/ISO. */
    Setting split(double g) {
        int lvl = (int) Math.max(1, Math.min(255, Math.ceil(g / camMax - 1e-9)));
        double c = clamp(g / lvl, camMin, camMax);
        double expMs = c >= CAM_BASE ? Math.min(EXP_MAX_MS, c / ISO_BASE) : Math.max(expMinMs, c / ISO_BASE);
        double iso = clamp(c / expMs, isoMin, ISO_MAX);
        expMs = clamp(c / iso, expMinMs, EXP_MAX_MS);
        return new Setting(lvl, Math.round(expMs * 1e6), (int) Math.round(iso));
    }

    /**
     * The next gain to try: a step along peak ~ gain^gamma (gamma from the last two usable
     * measurements), kept strictly inside the bracket of what is known to be too dark/too bright.
     */
    double next(List<Meas> pts) {
        Meas last = pts.get(pts.size() - 1);
        double lo = 0, hi = Double.MAX_VALUE;
        for (Meas m : pts) {
            boolean bright;
            if (!m.seen()) {   // nothing seen: too dark, unless a darker setting did see spots (blown out)
                bright = false;
                for (Meas o : pts) if (o.seen() && o.gain < m.gain) bright = true;
            } else {
                bright = m.sat >= SAT_MAX || m.median > TARGET_PEAK;
            }
            if (bright) hi = Math.min(hi, m.gain);
            else lo = Math.max(lo, m.gain);
        }
        double g;
        if (!last.seen()) {
            g = last.gain >= hi ? last.gain / 4 : last.gain * 4;
        } else if (last.sat >= SAT_MAX && last.median >= SATURATED - 10) {
            g = last.gain / 3;   // clipped: the median says little, step down hard
        } else {
            g = last.gain * Math.pow(TARGET_PEAK / Math.max(1.0, last.median), 1 / slope(pts));
            if (last.sat >= SAT_MAX) g = Math.min(g, last.gain * 0.7);
        }
        if (lo > 0 && hi < Double.MAX_VALUE) {
            if (g <= lo || g >= hi) g = Math.sqrt(lo * hi);
        } else if (lo > 0 && g <= lo) {
            g = lo * 1.5;
        } else if (hi < Double.MAX_VALUE && g >= hi) {
            g = hi / 1.5;
        }
        return clamp(g, camMin, 255 * camMax);
    }

    /** d log(peak) / d log(gain) from the last two unclipped measurements, else the default. */
    static double slope(List<Meas> pts) {
        Meas a = null, b = null;
        for (int i = pts.size() - 1; i >= 0; i--) {
            Meas m = pts.get(i);
            if (!m.seen() || m.sat >= SAT_MAX || m.median >= SATURATED - 10) continue;
            if (a == null) a = m;
            else if (Math.abs(Math.log(m.gain / a.gain)) > 0.15) {
                b = m;
                break;
            }
        }
        if (a == null || b == null) return GAMMA;
        double gamma = Math.log(a.median / b.median) / Math.log(a.gain / b.gain);
        return Double.isNaN(gamma) ? GAMMA : clamp(gamma, 0.3, 1.2);
    }

    /** The measured setting closest to the target without clipping; else the darkest that saw LEDs. */
    static Meas best(List<Meas> pts) {
        Meas best = null;
        double bestErr = Double.MAX_VALUE;
        for (Meas m : pts) {
            if (!m.seen() || m.sat >= SAT_MAX) continue;
            double err = Math.abs(Math.log(m.median / TARGET_PEAK));
            if (err < bestErr) {
                bestErr = err;
                best = m;
            }
        }
        if (best != null) return best;
        for (Meas m : pts) if (m.seen() && (best == null || m.gain < best.gain)) best = m;
        return best;
    }

    static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
