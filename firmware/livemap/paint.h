// ChristmasMapper – "living paint": paint that moves by itself ("Draw live" in the app).
//
// Plain C++ without Arduino dependencies: the firmware (livemap.ino) and the phone's preview
// (mapper/app/src/main/cpp/paint/jni_paint.cpp) run this very file, so the screen shows what the tree shows.
//
// A canvas is CELL (6) bytes per LED, index = id - 1:   r, g, b, type, a, b
//   SOLID    the colour
//   GLITTER  dim colour with random sparkles
//   PULSE    the colour breathes (all pulse paint together)
//   RAINBOW  the hue wanders (down the tree when the LED has a position); the colour is ignored
//   FIRE     the colour flickers
//   SNOW     drops of the colour fall down through the painted area
//   RUNNER   "magic stroke": a light runs along a stroke in the tempo it was drawn. b = loop length in
//            0.1 s (0 = not finished: solid), a = when the brush passed this LED, in 1/256 of the loop.
// Everything is a pure function of (cell, LED, time), so there is no state to keep in step.
#pragma once
#include <math.h>
#include <stdint.h>

namespace paint {

enum Type { SOLID = 0, GLITTER = 1, PULSE = 2, RAINBOW = 3, FIRE = 4, SNOW = 5, RUNNER = 6, N_TYPES = 7 };
static const int CELL = 6;
static const int16_t NO_POS = -32768;   // x of an LED without a position (as TREE_NONE in treemap.h)

namespace detail {

inline uint32_t hash2(uint32_t a, uint32_t b) {
    uint32_t h = a * 0x9E3779B1u ^ (b + 0x7F4A7C15u) * 0x85EBCA6Bu;
    h ^= h >> 15;
    h *= 0x2C1B3C6Du;
    h ^= h >> 12;
    h *= 0x297A2D39u;
    h ^= h >> 15;
    return h;
}
inline float hash01(uint32_t a, uint32_t b) { return (float)(hash2(a, b) & 0xFFFFFF) * (1.0f / 16777215.0f); }
inline float frac(float v) { return v - floorf(v); }

inline void hue(float h, float &r, float &g, float &b) {
    h = frac(h) * 6.0f;
    float x = 1.0f - fabsf(fmodf(h, 2.0f) - 1.0f);
    switch ((int)h) {
        case 0: r = 1; g = x; b = 0; break;
        case 1: r = x; g = 1; b = 0; break;
        case 2: r = 0; g = 1; b = x; break;
        case 3: r = 0; g = x; b = 1; break;
        case 4: r = x; g = 0; b = 1; break;
        default: r = 1; g = 0; b = x; break;
    }
}

// One LED at time ms -> r, g, b in 0..255.
inline void cell(const uint8_t *c, int i, const int16_t *p, uint32_t ms, float &r, float &g, float &b) {
    r = c[0];
    g = c[1];
    b = c[2];
    const bool hasPos = p && p[0] != NO_POS;
    switch (c[3]) {
        case GLITTER: {
            uint32_t slot = ms / 160u;
            float f = (float)(ms % 160u) * (1.0f / 160.0f);
            float env = hash2((uint32_t)i, slot) % 100u < 7u ? 1.0f - fabsf(2.0f * f - 1.0f) : 0.0f;
            float v = 0.12f + 0.88f * env, w = 0.55f * env * 255.0f;
            r = r * v * (1.0f - 0.55f * env) + w;
            g = g * v * (1.0f - 0.55f * env) + w;
            b = b * v * (1.0f - 0.55f * env) + w;
            break;
        }
        case PULSE: {
            float ph = (float)(ms % 2600u) * (1.0f / 2600.0f);
            float v = 0.10f + 0.90f * (0.5f - 0.5f * cosf(6.2831853f * ph));
            r *= v; g *= v; b *= v;
            break;
        }
        case RAINBOW: {
            float where = hasPos ? p[2] * (1.0f / 1800.0f) : (float)i * (1.0f / 40.0f);
            hue((float)(ms % 6000u) * (1.0f / 6000.0f) + where, r, g, b);
            r *= 255.0f; g *= 255.0f; b *= 255.0f;
            break;
        }
        case FIRE: {
            uint32_t k = ms / 110u;
            float f = (float)(ms % 110u) * (1.0f / 110.0f);
            float n0 = hash01((uint32_t)i, k), n1 = hash01((uint32_t)i, k + 1u);
            float v = 0.22f + 0.78f * (n0 + (n1 - n0) * f);
            r *= v; g *= v * v; b *= v * v;   // the weaker channels dip more: red-orange flickers like embers
            break;
        }
        case SNOW: {
            float z, col;
            if (hasPos) {
                z = p[2];
                col = floorf((atan2f((float)p[1], (float)p[0]) + 3.1415927f) * (1.0f / 0.16f));
            } else {
                z = -(float)(i % 20) * 100.0f;
                col = (float)(i / 20);
            }
            // Drops 700 mm apart falling 280 mm/s; every column has its own offset.
            float ph = frac(z * (1.0f / 700.0f) + (float)(ms % 2500u) * (1.0f / 2500.0f) + hash01((uint32_t)col, 77u));
            float v = ph < 0.2f ? 1.0f - ph * 5.0f : 0.0f;
            v = 0.05f + 0.95f * v * v;
            r *= v; g *= v; b *= v;
            break;
        }
        case RUNNER: {
            if (c[5] == 0) break;
            uint32_t loop = (uint32_t)c[5] * 100u;
            float ph = frac((float)(ms % loop) / (float)loop - (float)c[4] * (1.0f / 256.0f) + 1.0f);
            float e = ph * (float)loop * (1.0f / 650.0f);   // 0.65 s tail
            float v = e < 1.0f ? (1.0f - e) * (1.0f - e) : 0.0f;
            v = 0.05f + 0.95f * v;
            r *= v; g *= v; b *= v;
            break;
        }
        default:
            break;
    }
}

inline uint8_t u8(float v) { return v <= 0 ? 0 : v >= 255 ? 255 : (uint8_t)(v + 0.5f); }

}  // namespace detail

// Renders n LEDs to out (3 bytes per LED). cellsB + mix (0..1) cross-fades to a second canvas (the
// flip book); pass nullptr for one canvas. pos = x, y, z in mm per LED (3 x int16, z up, trunk at
// x = y = 0) for the first posCount LEDs, or nullptr.
inline void render(const uint8_t *cells, const uint8_t *cellsB, float mix, int n, const int16_t *pos, int posCount,
                   uint32_t ms, uint8_t *out) {
    for (int i = 0; i < n; i++) {
        const int16_t *p = pos && i < posCount ? pos + 3 * i : nullptr;
        float r, g, b;
        detail::cell(cells + CELL * i, i, p, ms, r, g, b);
        if (cellsB && mix > 0) {
            float r2, g2, b2;
            detail::cell(cellsB + CELL * i, i, p, ms, r2, g2, b2);
            r += (r2 - r) * mix;
            g += (g2 - g) * mix;
            b += (b2 - b) * mix;
        }
        out[3 * i] = detail::u8(r);
        out[3 * i + 1] = detail::u8(g);
        out[3 * i + 2] = detail::u8(b);
    }
}

inline uint32_t crc32(const uint8_t *d, uint32_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < n; i++) {
        c ^= d[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

}  // namespace paint
