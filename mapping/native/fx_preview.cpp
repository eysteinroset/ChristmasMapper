// Renders the firmware's effects (firmware/livemap/fx.h) on the mapped tree to PPM images, so
// they can be looked at on the PC before flashing.
//
//   g++ -O2 -std=c++17 -I firmware/livemap mapping/native/fx_preview.cpp -o build/fx_preview
//   build/fx_preview OUTDIR            -> OUTDIR/<effect>-<k>.ppm (front view | side view)
//                                         and OUTDIR/paint-<type>-<k>.ppm: the whole tree in one
//                                         "living paint" (paint.h, the "Draw live" paints)
//
// For clock/text only the near half of the tree is drawn in each view (front: y < 0, viewer at
// -y looking towards +y; side: x > 0), so the writing is readable and not overlaid by the far side.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "fx.h"
#include "paint.h"

static const int N_LEDS = TREE_COUNT;
static const int W = 330, HGT = 420;   // per view
static const float PX_PER_M = 150;

static void disc(std::vector<float> &img, int ox, float u, float v, float r, float g, float b) {
    int cx = (int)u, cy = (int)v;
    for (int dy = -5; dy <= 5; dy++)
        for (int dx = -5; dx <= 5; dx++) {
            int x = cx + dx + ox, y = cy + dy;
            if (x < 0 || y < 0 || x >= 2 * W || y >= HGT) continue;
            float d2 = (float)(dx * dx + dy * dy);
            float w = expf(-d2 / 6.0f);
            float *p = &img[(size_t)(y * 2 * W + x) * 3];
            p[0] += r * w;
            p[1] += g * w;
            p[2] += b * w;
        }
}

static void dump(const char *dir, const char *name, int k, const fx::RGB *px, float gain, bool nearOnly) {
    std::vector<float> img((size_t)2 * W * HGT * 3, 0.0f);
    for (int i = 0; i < N_LEDS; i++) {
        if (TREE_XYZ[i][0] == TREE_NONE) continue;
        float x = TREE_XYZ[i][0] * 0.001f, y = TREE_XYZ[i][1] * 0.001f, z = TREE_XYZ[i][2] * 0.001f;
        float r = px[i].r / 255.0f * gain, g = px[i].g / 255.0f * gain, b = px[i].b / 255.0f * gain;
        float v = HGT - 20 - z * PX_PER_M;
        if (!nearOnly || y < 0) disc(img, 0, W / 2 + x * PX_PER_M, v, r, g, b);   // front: x right, z up
        if (!nearOnly || x > 0) disc(img, W, W / 2 + y * PX_PER_M, v, r, g, b);   // side: y right, z up
    }
    char path[512];
    snprintf(path, sizeof path, "%s/%s-%d.ppm", dir, name, k);
    FILE *f = fopen(path, "wb");
    fprintf(f, "P6\n%d %d\n255\n", 2 * W, HGT);
    for (size_t i = 0; i < img.size(); i++) {
        float v = img[i] * 0.85f + 0.02f;
        fputc((int)(255 * (v < 0 ? 0 : v > 1 ? 1 : v)), f);
    }
    fclose(f);
}

// The tree unrolled: azimuth (-pi..pi, left to right) against height. What someone outside sees
// locally, without the cone's foreshortening; for checking the font and the reading direction.
static void dumpUnrolled(const char *dir, const char *name, int k, const fx::RGB *px, float gain) {
    std::vector<float> img((size_t)2 * W * HGT * 3, 0.0f);
    for (int i = 0; i < N_LEDS; i++) {
        if (TREE_XYZ[i][0] == TREE_NONE) continue;
        float x = TREE_XYZ[i][0] * 0.001f, y = TREE_XYZ[i][1] * 0.001f, z = TREE_XYZ[i][2] * 0.001f;
        float r = px[i].r / 255.0f * gain, g = px[i].g / 255.0f * gain, b = px[i].b / 255.0f * gain;
        float a = atan2f(y, x);
        disc(img, 0, (a + 3.14159265f) / 6.2831853f * 2 * W, HGT - 20 - z * PX_PER_M, r, g, b);
    }
    char path[512];
    snprintf(path, sizeof path, "%s/%su-%d.ppm", dir, name, k);
    FILE *f = fopen(path, "wb");
    fprintf(f, "P6\n%d %d\n255\n", 2 * W, HGT);
    for (size_t i = 0; i < img.size(); i++) {
        float v = img[i] * 0.85f + 0.02f;
        fputc((int)(255 * (v < 0 ? 0 : v > 1 ? 1 : v)), f);
    }
    fclose(f);
}

int main(int argc, char **argv) {
    const char *dir = argc > 1 ? argv[1] : ".";
    struct Job { int effect; float gain; std::vector<float> times; int mode; };
    std::vector<Job> jobs = {
        {fx::FIRE, 1.0f, {0.0f, 0.4f, 0.8f, 1.2f, 1.6f}, 0},
        {fx::RAINBOW, 1.0f, {0.0f, 1.25f, 2.5f, 3.75f}, 0},
        {fx::ACROSS, 1.0f, {0.0f, 1.0f, 2.0f, 3.0f, 10.0f}, 0},
        {fx::RED, 40.0f, {0.0f, 2.0f, 4.0f, 6.0f}, 0},
        {fx::PURPLE, 40.0f, {0.0f, 2.0f, 4.0f, 6.0f}, 0},
        {fx::SNOW, 1.0f, {1.0f, 10.0f, 30.0f, 60.0f, 74.0f, 78.0f}, 0},
        {fx::CLOCK, 1.0f, {0.0f, 2.0f, 4.0f, 6.0f, 8.0f, 10.0f}, fx::SOLID},
        {fx::TEXT, 1.0f, {0.0f, 2.0f, 4.0f, 6.0f, 8.0f, 10.0f}, fx::RAINBOW_FOLLOW},
        {fx::CONFETTI, 1.0f, {0.0f, 0.5f, 1.0f, 2.0f}, 0},
    };
    static const int CHAINS[] = {400, 400, 400, 400, 400};   // five chains of 400 (as in examples/map3d-2000.json)
    std::vector<fx::RGB> px(N_LEDS);
    for (const Job &j : jobs) {
        fx::begin(N_LEDS);
        fx::setChains(CHAINS, 5);
        fx::Style st;
        st.mode = j.mode;
        st.r = 255;
        st.g = 255;
        st.b = 255;
        fx::setStyle(st);
        fx::setText("MERRY CHRISTMAS ♥");
        fx::setClock(12 * 3600 + 34 * 60 + 56);
        const float dt = 1.0f / 30;
        size_t k = 0;
        bool text = j.effect == fx::CLOCK || j.effect == fx::TEXT;
        for (float t = 0; k < j.times.size(); t += dt) {
            fx::render(j.effect, t, dt, px.data(), N_LEDS);
            if (t + dt * 0.5f >= j.times[k]) {
                dump(dir, fx::name(j.effect), (int)k, px.data(), j.gain, text);
                if (text) dumpUnrolled(dir, fx::name(j.effect), (int)k, px.data(), j.gain);
                k++;
            }
        }
        // Statistics for the tuning: mean channel value and how many LEDs are lit at all.
        fx::render(j.effect, 1.0f, dt, px.data(), N_LEDS);
        long sum = 0;
        int lit = 0;
        for (int i = 0; i < N_LEDS; i++) {
            sum += px[i].r + px[i].g + px[i].b;
            lit += (px[i].r | px[i].g | px[i].b) != 0;
        }
        printf("%-8s mean %.1f/255 per channel, %d of %d lit\n", fx::name(j.effect),
               sum / (3.0 * N_LEDS), lit, N_LEDS);
    }

    // The living paints (paint.h): every LED in one paint type. The magic stroke ("runner") is a
    // stroke drawn from the bottom to the top in 2 s, so its light climbs the tree.
    struct Paint { const char *name; uint8_t r, g, b; };
    static const Paint paints[paint::N_TYPES] = {{"solid", 40, 255, 60},  {"glitter", 255, 190, 40},
                                                 {"pulse", 255, 30, 40},  {"rainbow", 255, 255, 255},
                                                 {"fire", 255, 90, 10},   {"snow", 170, 210, 255},
                                                 {"runner", 120, 80, 255}};
    std::vector<uint8_t> cells((size_t)N_LEDS * paint::CELL), rgb((size_t)N_LEDS * 3);
    for (int t = 0; t < paint::N_TYPES; t++) {
        for (int i = 0; i < N_LEDS; i++) {
            uint8_t *c = &cells[(size_t)i * paint::CELL];
            float z = TREE_XYZ[i][2] == TREE_NONE ? 0 : (float)(TREE_XYZ[i][2] - TREE_ZMIN) / (TREE_ZMAX - TREE_ZMIN);
            c[0] = paints[t].r;
            c[1] = paints[t].g;
            c[2] = paints[t].b;
            c[3] = (uint8_t)t;
            c[4] = t == paint::RUNNER ? (uint8_t)(z * 2.0f / 2.5f * 255) : 0;   // when the brush passed
            c[5] = t == paint::RUNNER ? 25 : 0;                                // loop: 2.5 s
        }
        const uint32_t times[] = {0, 400, 800, 1200};
        for (int k = 0; k < 4; k++) {
            paint::render(cells.data(), nullptr, 0, N_LEDS, &TREE_XYZ[0][0], TREE_COUNT, 5000 + times[k], rgb.data());
            for (int i = 0; i < N_LEDS; i++) px[i] = {rgb[3 * i], rgb[3 * i + 1], rgb[3 * i + 2]};
            dump(dir, (std::string("paint-") + paints[t].name).c_str(), k, px.data(), 1.0f, false);
        }
    }
    return 0;
}
