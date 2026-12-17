// ChristmasMapper – effects that use the 3D map (treemap.h, made by tools/map2fx.py).
//
// Plain C++ without Arduino dependencies, so the PC preview (mapping/native/fx_preview.cpp)
// renders exactly the frames the board shows. fx::begin(n) once, then fx::render(effect, t, dt,
// out, n) per frame writes 0..255 RGB per LED (index = id - 1). The caller applies the global
// brightness, except for RED/PURPLE, which wants its exact values 1..5 (the mapper's LED levels).
//
// CLOCK and TEXT write around the tree: the lower quarter of the tree is dark, the middle half
// carries the 5x7 letters (fxfont.h), the top quarter is dark. The text turns around the tree
// (a marquee); setText / setStyle / setClock set what is shown and how.
//
// CONFETTI ignores the map: every LED gets a fresh random colour and every chain runs at its own
// random frame rate. setChains() tells it where the chains are.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "fxfont.h"
#include "treemap.h"

namespace fx {

enum Effect { OFF = 0, FIRE = 1, RAINBOW = 2, ACROSS = 3, RED = 4, SNOW = 5, CLOCK = 6, TEXT = 7, CONFETTI = 8, PURPLE = 9, N_EFFECTS = 10 };
struct RGB { uint8_t r, g, b; };

// How the clock/text is coloured.
enum ColourMode { SOLID = 0, RAINBOW_FOLLOW = 1, RAINBOW_STATIC = 2, RAINBOW_DOWN = 3 };
struct Style {
    int mode = SOLID;
    uint8_t r = 255, g = 60, b = 0;
    bool mirror = false;      // flip the writing direction (if the map's handedness surprises us)
    float cellRad = 0.18f;    // width of one font column in radians (0.18 = 10 cm at the middle; 0.09 was unreadable)
    float speed = 0.35f;      // rotation, radians per second
};

static const char *const NAMES[N_EFFECTS] = {"off", "fire", "rainbow", "across", "red", "snow", "clock", "text", "confetti", "purple"};

inline const char *name(int e) { return e >= 0 && e < N_EFFECTS ? NAMES[e] : "?"; }

inline int byName(const char *s) {
    for (int e = 0; e < N_EFFECTS; e++)
        if (!strcmp(s, NAMES[e])) return e;
    return -1;
}

namespace detail {

static const float TWO_PI_F = 6.2831853f;
static const int PROF_N = 16;

static int n_ = 0;                                            // LEDs with a position considered
static float X[TREE_COUNT], Y[TREE_COUNT], Z[TREE_COUNT];      // metres
static float H[TREE_COUNT];                                   // height 0 (bottom) .. 1 (top)
static float A[TREE_COUNT];                                   // azimuth around the trunk, -pi..pi
static bool valid_[TREE_COUNT];
static float zmin_, zmax_, height_;
static float profile_[PROF_N + 1];                            // mean radius of the LED cloud, bottom..top

inline float clamp01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }
inline float lerp(float a, float b, float t) { return a + (b - a) * t; }

inline uint32_t hash3(int32_t x, int32_t y, int32_t z) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u + (uint32_t)z * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}

inline float hash01(uint32_t h) { return (float)(h & 0xFFFFFF) * (1.0f / 16777215.0f); }

// Smooth 3D value noise, 0..1 (mean 0.5).
inline float noise3(float x, float y, float z) {
    float fx = floorf(x), fy = floorf(y), fz = floorf(z);
    int xi = (int)fx, yi = (int)fy, zi = (int)fz;
    float u = x - fx, v = y - fy, w = z - fz;
    u = u * u * (3 - 2 * u);
    v = v * v * (3 - 2 * v);
    w = w * w * (3 - 2 * w);
    float c000 = hash01(hash3(xi, yi, zi)), c100 = hash01(hash3(xi + 1, yi, zi));
    float c010 = hash01(hash3(xi, yi + 1, zi)), c110 = hash01(hash3(xi + 1, yi + 1, zi));
    float c001 = hash01(hash3(xi, yi, zi + 1)), c101 = hash01(hash3(xi + 1, yi, zi + 1));
    float c011 = hash01(hash3(xi, yi + 1, zi + 1)), c111 = hash01(hash3(xi + 1, yi + 1, zi + 1));
    float y0 = lerp(lerp(c000, c100, u), lerp(c010, c110, u), v);
    float y1 = lerp(lerp(c001, c101, u), lerp(c011, c111, u), v);
    return lerp(y0, y1, w);
}

inline void hsv(float h, float s, float v, float &r, float &g, float &b) {
    h -= floorf(h);
    float i = floorf(h * 6), f = h * 6 - i;
    float p = v * (1 - s), q = v * (1 - s * f), t = v * (1 - s * (1 - f));
    switch ((int)i % 6) {
        case 0: r = v; g = t; b = p; break;
        case 1: r = q; g = v; b = p; break;
        case 2: r = p; g = v; b = t; break;
        case 3: r = p; g = q; b = v; break;
        case 4: r = t; g = p; b = v; break;
        default: r = v; g = p; b = q; break;
    }
}

inline void put(RGB &o, float r, float g, float b) {
    o.r = (uint8_t)(clamp01(r) * 255 + 0.5f);
    o.g = (uint8_t)(clamp01(g) * 255 + 0.5f);
    o.b = (uint8_t)(clamp01(b) * 255 + 0.5f);
}

// Black -> red -> orange -> yellow-white, heat 0..1.
inline void heat(float h, float &r, float &g, float &b) {
    r = clamp01(h * 2.2f);
    g = clamp01((h - 0.3f) * 1.4f) * 0.55f;
    b = clamp01((h - 0.8f) * 2.0f) * 0.45f;
}

inline float profileAt(float z) {
    float p = (z - zmin_) / height_ * PROF_N;
    if (p <= 0) return profile_[0];
    if (p >= PROF_N) return profile_[PROF_N];
    int k = (int)p;
    return lerp(profile_[k], profile_[k + 1], p - k);
}

// ---- Snow. Flakes slide down the outside of the tree and pile up from the
// bottom; when the snow has reached a third of the tree it melts away and it starts over.
struct Flake { float ang, z, speed, rad, drift, rf, px, py; };
static const int N_FLAKES = 48;
static Flake flakes_[N_FLAKES];
static bool snowInit_ = false;
static float snowT_ = 0;
static uint32_t rng_ = 12345;
static const float SNOW_RISE_S = 70, SNOW_HOLD_S = 6, SNOW_MELT_S = 4;

inline float rnd() {
    rng_ = rng_ * 1664525u + 1013904223u;
    return (float)(rng_ >> 8) * (1.0f / 16777216.0f);
}

inline void respawn(Flake &f, bool anywhere) {
    f.ang = rnd() * TWO_PI_F;
    f.z = anywhere ? zmin_ + rnd() * height_ : zmax_ + rnd() * 0.4f;
    f.speed = 0.25f + 0.3f * rnd();
    f.rad = 0.10f + 0.07f * rnd();
    f.drift = (rnd() - 0.5f) * 0.5f;
    f.rf = 0.85f + 0.3f * rnd();
}

inline void renderSnow(float t, float dt, RGB *out) {
    if (!snowInit_) {
        snowInit_ = true;
        for (int k = 0; k < N_FLAKES; k++) respawn(flakes_[k], true);
    }
    snowT_ += dt;
    const float cycle = SNOW_RISE_S + SNOW_HOLD_S + SNOW_MELT_S;
    if (snowT_ >= cycle) snowT_ -= cycle;
    float level = (snowT_ < SNOW_RISE_S ? snowT_ / SNOW_RISE_S : 1.0f) * 0.33f * height_;
    float melt = snowT_ < SNOW_RISE_S + SNOW_HOLD_S ? 1.0f
                 : 1.0f - (snowT_ - SNOW_RISE_S - SNOW_HOLD_S) / SNOW_MELT_S;
    if (melt < 0) melt = 0;
    for (int k = 0; k < N_FLAKES; k++) {
        Flake &f = flakes_[k];
        f.z -= f.speed * dt;
        f.ang += f.drift * dt;
        if (f.z < zmin_ - 0.05f) respawn(f, false);
        float r = f.rf * profileAt(f.z);
        f.px = r * cosf(f.ang);
        f.py = r * sinf(f.ang);
    }
    int step = (int)(t * 2.0f);
    float ph = t * 2.0f - step;
    for (int i = 0; i < n_; i++) {
        if (!valid_[i]) {
            out[i] = RGB{0, 0, 0};
            continue;
        }
        float r = 0, g = 0.004f, b = 0.03f;   // the night
        float d = level - (Z[i] - zmin_);
        if (d > -0.08f) {
            float e = clamp01((d + 0.08f) / 0.16f) * melt;
            r += 0.85f * e;
            g += 0.9f * e;
            b += 1.0f * e;
        }
        for (int k = 0; k < N_FLAKES; k++) {
            const Flake &f = flakes_[k];
            float dz = Z[i] - f.z;
            if (dz > f.rad || dz < -f.rad) continue;
            float dx = X[i] - f.px, dy = Y[i] - f.py;
            float d2 = dx * dx + dy * dy + dz * dz;
            if (d2 >= f.rad * f.rad) continue;
            float w = 1 - sqrtf(d2) / f.rad;
            w *= w;
            r += 0.9f * w;
            g += 0.95f * w;
            b += 1.0f * w;
        }
        if (hash01(hash3(i, step, 777)) < 0.004f) {   // a star blinks
            float w = 1 - ph;
            r += w;
            g += w;
            b += 0.9f * w;
        }
        put(out[i], r, g, b);
    }
}

// ---- Confetti: every LED a fresh random colour, each channel 75..255, blasted
// out as is. Every chain runs at its own random frame rate between 3 and 60 fps (log-uniform, so the
// slow and the fast end get equal time) and draws a new rate every 0.5-3 s. No map needed.
static const int FX_MAX_CHAINS = 8;
static int nChains_ = 0;                        // 0 = setChains() not called: the strip is one chain
static int chainLen_[FX_MAX_CHAINS];
struct ConfettiChain { float fps, hold, since; };  // hold = seconds until a new fps, since = since the last frame
static ConfettiChain confetti_[FX_MAX_CHAINS];
static bool confettiInit_ = false;
static int lastEffect_ = -1;
static const float CONFETTI_FPS_MIN = 3, CONFETTI_FPS_MAX = 60, CONFETTI_HOLD_MIN = 0.5f, CONFETTI_HOLD_MAX = 3.0f;

inline float confettiFps() { return CONFETTI_FPS_MIN * expf(rnd() * logf(CONFETTI_FPS_MAX / CONFETTI_FPS_MIN)); }
inline float confettiHold() { return CONFETTI_HOLD_MIN + rnd() * (CONFETTI_HOLD_MAX - CONFETTI_HOLD_MIN); }
inline uint8_t confettiChannel() { return (uint8_t)(75 + rnd() * 181); }   // 75..255

// Chains that are not due keep their colours: out must be the same buffer from frame to frame.
inline void renderConfetti(float dt, RGB *out, int numLeds) {
    const int nc = nChains_ > 0 ? nChains_ : 1;
    if (!confettiInit_) {
        confettiInit_ = true;
        for (int c = 0; c < nc; c++) confetti_[c] = {confettiFps(), confettiHold(), 1e9f};   // every chain draws at once
    }
    int start = 0;
    for (int c = 0; c < nc && start < numLeds; c++) {
        int end = nChains_ > 0 ? start + chainLen_[c] : numLeds;
        if (end > numLeds) end = numLeds;
        ConfettiChain &m = confetti_[c];
        m.since += dt;
        m.hold -= dt;
        if (m.hold <= 0) {
            m.fps = confettiFps();
            m.hold = confettiHold();
        }
        const float interval = 1.0f / m.fps;
        if (m.since >= interval) {
            m.since -= interval;                   // keeps the pace right between the caller's ticks
            if (m.since >= interval) m.since = 0;  // but never catches up with a burst after a stall
            for (int i = start; i < end; i++) out[i] = RGB{confettiChannel(), confettiChannel(), confettiChannel()};
        }
        start = end;
    }
}

// ---- text and clock
static const int MAX_TEXT = 64;                 // glyphs
static const int MAX_CELLS = MAX_TEXT * 6 + 1;  // font columns incl. the gaps
static char text_[MAX_TEXT * 4 + 1] = "";       // as given (UTF-8), for the status reply
static uint8_t glyphCols_[font::N_GLYPHS][5];   // column bitmasks (bit = row, 0 = top), left-trimmed
static uint8_t glyphW_[font::N_GLYPHS];         // used columns (space = 3)
static bool fontReady_ = false;
static uint8_t cellBits_[MAX_CELLS];            // the laid-out text: one column bitmask per cell
static int nCells_ = 0;
static Style style_;
static float rot_ = 0, phase_ = 0;
static int clockSec_ = -1;                      // seconds since midnight, -1 = unknown
static char shown_[32] = "";                    // what the cells hold now (clock string or text)

inline void buildFont() {
    if (fontReady_) return;
    fontReady_ = true;
    for (int g = 0; g < font::N_GLYPHS; g++) {
        uint8_t cols[5] = {0, 0, 0, 0, 0};
        for (int r = 0; r < 7; r++)
            for (int c = 0; c < 5; c++)
                if (font::GLYPHS[g].rows[r][c] == '#') cols[c] |= 1 << r;
        int first = -1, last = -1;
        for (int c = 0; c < 5; c++)
            if (cols[c]) {
                if (first < 0) first = c;
                last = c;
            }
        memset(glyphCols_[g], 0, 5);
        if (first < 0) {
            glyphW_[g] = 3;   // space
            continue;
        }
        glyphW_[g] = last - first + 1;
        for (int c = first; c <= last; c++) glyphCols_[g][c - first] = cols[c];
    }
}

inline int glyphIndex(int cp) {
    if (cp >= 'a' && cp <= 'z') cp -= 32;
    if (cp == 0xE6) cp = 0xC6;   // U+00E6 -> U+00C6
    if (cp == 0xF8) cp = 0xD8;   // U+00F8 -> U+00D8
    if (cp == 0xE5) cp = 0xC5;   // U+00E5 -> U+00C5
    for (int g = 0; g < font::N_GLYPHS; g++)
        if (font::GLYPHS[g].cp == cp) return g;
    return 0;   // unknown: a space
}

inline int decodeUtf8(const char *&p) {
    unsigned char c = (unsigned char)*p++;
    if (c < 0x80) return c;
    if (c < 0xC0) return ' ';   // a stray continuation byte
    int n = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : 1;
    int cp = c & (0x3F >> n);
    for (int i = 0; i < n && ((unsigned char)*p & 0xC0) == 0x80; i++) cp = (cp << 6) | ((unsigned char)*p++ & 0x3F);
    return cp;
}

// Lays the UTF-8 string out into cells (font columns + one empty column per glyph).
inline void layout(const char *utf8) {
    buildFont();
    nCells_ = 0;
    const char *p = utf8;
    int glyphs = 0;
    while (*p && glyphs < MAX_TEXT) {
        int g = glyphIndex(decodeUtf8(p));
        glyphs++;
        for (int c = 0; c < glyphW_[g]; c++) cellBits_[nCells_++] = glyphCols_[g][c];
        cellBits_[nCells_++] = 0;
    }
}

inline void renderText(int effect, float dt, RGB *out) {
    if (effect == CLOCK) {
        char s[16];
        if (clockSec_ < 0) strcpy(s, "--:--:--");
        else snprintf(s, sizeof s, "%02d:%02d:%02d", clockSec_ / 3600, (clockSec_ / 60) % 60, clockSec_ % 60);
        if (strcmp(s, shown_)) {
            strcpy(shown_, s);
            layout(s);
        }
    } else if (strcmp(shown_, "<text>")) {
        strcpy(shown_, "<text>");
        layout(text_);
    }
    const float cell = style_.cellRad;
    const float lenText = nCells_ * cell;             // incl. the trailing gap
    const float unit = lenText + 6 * cell;            // text + a character's worth of space
    float period;
    if (unit <= TWO_PI_F) {                           // short text: repeated evenly around the tree
        int copies = (int)(TWO_PI_F / unit);
        period = TWO_PI_F / copies;
    } else {
        period = unit;                                // long text: a marquee, part of it visible
    }
    rot_ += style_.speed * dt;
    if (rot_ >= period) rot_ = fmodf(rot_, period);
    phase_ += dt;
    if (phase_ >= 1000) phase_ -= 1000;
    const float zb = zmin_ + 0.25f * height_, zt = zmin_ + 0.75f * height_;
    for (int i = 0; i < n_; i++) {
        out[i] = RGB{0, 0, 0};
        if (!valid_[i] || nCells_ == 0) continue;
        float v = (Z[i] - zb) / (zt - zb);
        if (v < 0 || v >= 1) continue;
        int row = (int)((1 - v) * 7);
        float a = style_.mirror ? -A[i] : A[i];
        float u = fmodf(a + rot_, period);
        if (u < 0) u += period;
        float uc = u / cell;
        int c0 = (int)uc;
        float w = 0;
        if (c0 < nCells_ && ((cellBits_[c0] >> row) & 1)) {
            w = 1;
        } else {   // a little wider than the font, so thin strokes always catch a column of LEDs
            int cm = (int)(uc - 0.35f), cp = (int)(uc + 0.35f);
            if ((cm >= 0 && cm < nCells_ && ((cellBits_[cm] >> row) & 1)) ||
                (cp < nCells_ && ((cellBits_[cp] >> row) & 1)))
                w = 0.55f;
        }
        if (w == 0) continue;
        float r, g, b;
        switch (style_.mode) {
            case RAINBOW_FOLLOW: hsv(u / lenText, 1, w, r, g, b); break;
            case RAINBOW_STATIC: hsv(A[i] / TWO_PI_F, 1, w, r, g, b); break;
            case RAINBOW_DOWN: hsv(v + phase_ * 0.3f, 1, w, r, g, b); break;
            default:
                r = style_.r / 255.0f * w;
                g = style_.g / 255.0f * w;
                b = style_.b / 255.0f * w;
                break;
        }
        put(out[i], r, g, b);
    }
}

}  // namespace detail

/** Builds the position tables for LED ids 1..numLeds (ids beyond the map stay dark). */
inline void begin(int numLeds) {
    using namespace detail;
    n_ = numLeds < TREE_COUNT ? numLeds : TREE_COUNT;
    if (n_ < 0) n_ = 0;
    zmin_ = TREE_ZMIN * 0.001f;
    zmax_ = TREE_ZMAX * 0.001f;
    height_ = zmax_ - zmin_ > 0.1f ? zmax_ - zmin_ : 0.1f;
    float sum[PROF_N] = {0};
    int cnt[PROF_N] = {0};
    for (int i = 0; i < TREE_COUNT; i++) {
        valid_[i] = i < n_ && TREE_XYZ[i][0] != TREE_NONE;
        X[i] = TREE_XYZ[i][0] * 0.001f;
        Y[i] = TREE_XYZ[i][1] * 0.001f;
        Z[i] = TREE_XYZ[i][2] * 0.001f;
        H[i] = clamp01((Z[i] - zmin_) / height_);
        A[i] = atan2f(Y[i], X[i]);
        if (!valid_[i]) continue;
        int k = (int)(H[i] * PROF_N);
        if (k >= PROF_N) k = PROF_N - 1;
        sum[k] += sqrtf(X[i] * X[i] + Y[i] * Y[i]);
        cnt[k]++;
    }
    float bins[PROF_N];
    float last = 0.5f;
    for (int k = 0; k < PROF_N; k++) {   // empty bins borrow the one below
        bins[k] = cnt[k] ? sum[k] / cnt[k] : last;
        last = bins[k];
    }
    for (int k = PROF_N - 1; k >= 0; k--)
        if (!cnt[k] && k + 1 < PROF_N) bins[k] = bins[k + 1];
    profile_[0] = bins[0];
    profile_[PROF_N] = bins[PROF_N - 1];
    for (int k = 1; k < PROF_N; k++) profile_[k] = 0.5f * (bins[k - 1] + bins[k]);
    snowInit_ = false;
    snowT_ = 0;
    confettiInit_ = false;
    lastEffect_ = -1;
    buildFont();
    shown_[0] = 0;
}

/** The LED chains as counts in id order (chain 1 = ids 1..n1, ...), for CONFETTI's per-chain pace. Optional. */
inline void setChains(const int *counts, int n) {
    using namespace detail;
    nChains_ = 0;
    for (int c = 0; c < n && nChains_ < FX_MAX_CHAINS; c++)
        if (counts[c] > 0) chainLen_[nChains_++] = counts[c];
    confettiInit_ = false;
}

/** The text for TEXT (UTF-8; A-Z, U+00C6 U+00D8 U+00C5, digits, .,:!?-+'/()*=<> and ♥; lower case is raised). */
inline void setText(const char *utf8) {
    using namespace detail;
    strncpy(text_, utf8, sizeof text_ - 1);
    text_[sizeof text_ - 1] = 0;
    shown_[0] = 0;   // lay out again on the next frame
}

inline const char *text() { return detail::text_; }

inline void setStyle(const Style &s) {
    detail::style_ = s;
    if (detail::style_.cellRad < 0.03f) detail::style_.cellRad = 0.03f;
    if (detail::style_.cellRad > 0.5f) detail::style_.cellRad = 0.5f;
}

inline const Style &style() { return detail::style_; }

/** Seconds since local midnight for CLOCK, or -1 when the time is not known ("--:--:--"). */
inline void setClock(int secOfDay) { detail::clockSec_ = secOfDay; }

/** One frame: t = seconds (may wrap), dt = seconds since the last frame. */
inline void render(int effect, float t, float dt, RGB *out, int numLeds) {
    using namespace detail;
    if (dt < 0) dt = 0;
    if (dt > 0.1f) dt = 0.1f;
    if (effect != lastEffect_) {   // a fresh start for the effects that keep state between frames
        lastEffect_ = effect;
        confettiInit_ = false;
    }
    if (effect == CONFETTI) {         // no map: every LED, also the ones without a position
        renderConfetti(dt, out, numLeds);
        return;
    }
    for (int i = n_; i < numLeds; i++) out[i] = RGB{0, 0, 0};
    if (effect == SNOW) {
        renderSnow(t, dt, out);
        return;
    }
    if (effect == CLOCK || effect == TEXT) {
        renderText(effect, dt, out);
        return;
    }
    const float th = t * 0.15f;             // ACROSS: the direction turns slowly
    const float cs = cosf(th), sn = sinf(th);
    for (int i = 0; i < n_; i++) {
        if (!valid_[i] || effect == OFF) {
            out[i] = RGB{0, 0, 0};
            continue;
        }
        float r = 0, g = 0, b = 0;
        switch (effect) {
            case FIRE: {
                // Hot at the bottom, flames licking upwards; the noise drifts up like real flames.
                float n = 0.65f * noise3(X[i] * 4, Y[i] * 4, Z[i] * 4 - t * 1.3f)
                        + 0.35f * noise3(X[i] * 9 + 13, Y[i] * 9, Z[i] * 9 - t * 2.6f);
                float h = 0.85f - 1.25f * H[i] + (n - 0.5f) * 2.6f;
                heat(h, r, g, b);
                break;
            }
            case RAINBOW:   // bands moving from the top down, one full rainbow over the tree
                hsv(H[i] + t * 0.2f, 1, 1, r, g, b);
                break;
            case ACROSS: {  // bands moving sideways through the tree
                float p = X[i] * cs + Y[i] * sn;
                hsv(p * 0.8f + t * 0.25f, 1, 1, r, g, b);
                break;
            }
            case RED:       // every LED breathes between 1 and 5 with its own period 5–15 s
            case PURPLE: {  // same, but red + blue
                float period = 5 + 10 * hash01(hash3(i, 1, 1));
                float phase = TWO_PI_F * hash01(hash3(i, 2, 2));
                float v = 3 + 2 * sinf(TWO_PI_F * t / period + phase);
                uint8_t q = (uint8_t)(v + 0.5f);
                out[i] = RGB{q, 0, effect == PURPLE ? q : (uint8_t)0};
                continue;
            }
            default:
                break;
        }
        put(out[i], r, g, b);
    }
}

}  // namespace fx
