// Glimpses: short anonymous fragments of a light, pooled in 3D.
//
// Deep LEDs are seen through gaps in the branches for a fraction of a second at a time (2026-11-11:
// ~17 coloured, undecoded fragments per second inside the tree, median 0.2 s; the decoder needs a
// ~1.1 s track). With the pose known, every fragment is a ray; fragments whose rays meet at one point
// are one light seen several times, and their colour evidence (per absolute code slot) adds up.
// A point decodes like a track (margin >= 8 over >= 8 of the 12 data positions), but the candidates
// are only the LEDs that were lit at every moment the point was seen: with pages of a third of the
// unmapped LEDs, that alone rules out most of them.
#pragma once
#include <array>
#include <functional>
#include <map>
#include <vector>

#include "common.hpp"
#include "tracker.hpp"

namespace live {

struct GlimpseRay {
    Vec3 C, d;          // camera centre, unit direction (map coordinates)
    double t = 0;
};

struct GlimpsePoint {
    bool has_x = false;
    Vec3 X = Vec3::Zero();
    std::vector<GlimpseRay> rays;
    std::map<long long, std::array<float, 4>> ev;   // abs slot -> sum w*l[R,G,B], sum w
    double t_last = 0;
    int led = 0;                  // decided (0 = not yet)
    bool dirty = false;
    float margin = 0;
};

// The lit sets over time (normal code only), for "was LED c lit when this was seen?".
struct LitHistory {
    std::vector<double> t;                    // change times (ascending)
    std::vector<std::vector<char>> sets;      // lit set from t[k] on
    void add(double when, const std::vector<char> &lit_normal);
    const std::vector<char> *at(double when) const;   // null before the first set
    // Is `when` within `guard` of a change (the firmware and camera are not in sync then)?
    bool near_change(double when, double guard) const;
};

struct GlimpseDecode {
    int best = 0, second = 0;
    float margin = 0;
    int positions = 0;        // distinct data positions (of 12) with evidence
    int candidates = 0;
    float sync_mean = 0, sync_w = 0;
};

class GlimpsePool {
public:
    static constexpr double TOL = 0.15;         // ray-to-point distance, in LED spacings (gap_map)
    static constexpr double MIN_ANGLE_DEG = 5;  // two rays must cross at least this much to place a point
    static constexpr double RAY_TTL = 20;       // s: a lone ray that meets nothing is forgotten
    static constexpr double POINT_TTL = 90;     // s: a placed point that gets nothing new
    static constexpr double COVER = 0.9;        // share of the evidence slots the candidate must be lit for
    static constexpr int MAX_POINTS = 1500;

    std::vector<GlimpsePoint> pts;
    int n_rays = 0, n_decoded = 0;

    // A fragment's ray + its evidence; returns the point index it went to. A new point (two rays
    // crossing) is placed only where inside(X) says the tree is.
    int add(const GlimpseRay &r, const std::vector<std::pair<long long, std::array<float, 4>>> &ev, double tol,
            const std::function<bool(const Vec3 &)> &inside);
    void expire(double now);
    // Decodes point p against all LEDs; codes[id-1], lit history, slot clock (t0, slot).
    bool decode(const GlimpsePoint &p, const std::vector<std::array<uint8_t, CODE_DATA>> &codes, const LitHistory &lh,
                double t0, double slot, GlimpseDecode &out, std::vector<float> &scratch) const;
};

}  // namespace live
