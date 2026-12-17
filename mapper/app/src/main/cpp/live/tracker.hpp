// 2D tracks: spots linked frame to frame (decode.cpp::track, online). Prediction = last position +
// last frame's common image motion + the change of the camera's rotation rate (phone sensor) + a
// per-track residual velocity; then a global shift vote and a similarity RANSAC on the nearest
// matches. Only unambiguous matches, so a track never jumps to a neighbour.
#pragma once
#include <array>
#include <climits>
#include <vector>

#include "colour.hpp"
#include "common.hpp"
#include "grid.hpp"

namespace live {

// Colour evidence of one track in one absolute code slot.
struct SlotEv {
    long long abs = LLONG_MIN;
    float l[3] = {0, 0, 0};   // sum of w * log P(colour)
    float w = 0;              // sum of w
    uint8_t n = 0;            // frames
    uint8_t nc = 0, noff = 0; // coloured frames, and those off every class ray (a blend)
};

struct Track {
    static constexpr int RING = 128;   // observations kept (~4 s)
    static constexpr int EVN = 32;     // evidence slots kept (> 2 cycles)
    struct Ob {
        int frame;
        float x, y;
        double t;          // frame time
        float e;           // exposure
        float l[3], w;     // colour evidence of the spot
        float r, peak;     // blob radius and peak (glow detection)
        uint8_t off;       // colour off every class ray
    };

    int id = -1;
    bool alive = false;
    float x = 0, y = 0, r = 0;         // last observed (or predicted while missed) position
    float px = 0, py = 0;              // prediction for the current frame (scratch)
    float vx = 0, vy = 0;              // residual velocity, px per frame
    int miss = 0, hits = 0, first_frame = 0, last_frame = 0;
    int spot = -1;                     // spot index in the current frame, -1 if missed
    std::array<Ob, RING> ring;
    int n_ob = 0;                      // observations so far; ob k is ring[k % RING]
    int valid_from = 0;                // observations before this one belong to an earlier identity
    double wsum = 0;                   // sum of colour weights over its life (greyness)

    // ---- decoder state
    std::array<SlotEv, EVN> ev;
    int ev_frame = -1;                 // frame index up to which evidence was added
    long long ev_last_abs = LLONG_MIN; // latest abs slot with evidence
    long long attempt_abs = LLONG_MIN; // abs slot of the last decode attempt
    int led = 0;                       // decoded LED (0 = none)
    float margin = 0;
    long long id_abs = 0;              // abs slot when identified
    int cand = 0;                      // current best candidate (even if not decided)
    int checks = 0, check_bits = 0;    // per-slot consistency checks of the identity (bit = miss)
    long long checked_abs = LLONG_MIN;
    bool merged = false;
    int assoc = 0;                     // mapped LED associated by projection (pose), 0 = none
    int assoc_frames = 0;
    int pose_led = 0;                  // LED used for the pose in the current frame (scratch)
    // ---- "is it one of ours?" (from the decoder's sync-slot evidence; see Engine::Impl::classify)
    float sync_mean = 0, sync_w = 0;   // latest decode attempt: mean log P(sync colour), its weight
    bool blinks = false;               // the sync slots look like our code
    bool is_static = false;            // coloured, long, and the sync slots clearly do not: a steady light
    // ---- glimpse ray (anonymous fragments, see glimpse.hpp): sums since the last flush
    int g_n = 0;
    Vec3 g_C = Vec3::Zero(), g_d = Vec3::Zero();
    double g_t = 0;
    long long g_flushed_abs = LLONG_MIN;
    TrackStatus status = TrackStatus::New;

    const Ob &ob(int k) const { return ring[k % RING]; }
    int ob_count() const { return std::min(n_ob, RING); }
    int ob_first() const { return n_ob - ob_count(); }
};

struct TrackerStats {
    int matched = 0, born = 0, died = 0;
    double shift = 0;        // global image shift after the sensor prediction (px)
    int sim_inliers = 0;
    int relinked = 0;        // dead tracks continued this frame
    double gate = 0;         // matching gate used (px)
};

class Tracker {
public:
    std::vector<Track> tracks;      // pool; dead ones are reused
    std::vector<int> active;        // indices of live tracks
    int next_id = 0;
    TrackerStats stats;

    // spots of frame `frame`; Rrel = rotation camera(previous frame) -> camera(this frame) from the
    // sensor, or null. spot_track[i] = track index of spot i (always set: new tracks are born).
    void update(int frame, double t, double exposure, const Spot *spots, int n, const SpotColour *col,
                const Mat3 *Rrel, const Intrinsics &K, std::vector<int> &spot_track);
    void clear();

    int max_miss = 3;
    static constexpr double MAX_GATE = 30;   // px, the widest gate (sparse spots)
    bool wide = false;                       // allow the wide gate (the engine: close to the tree)
    // Re-linking: a track that died is kept for grave_frames; a new spot right where it would be now
    // (it moved with the image) continues it, evidence and all. Motivation (2026-11-11): dim LEDs deep
    // in the tree flicker around the detection threshold and their tracks break every ~0.2 s. Measured:
    // 9 frames / 8 px re-linked ~9 tracks per frame but gained only +8 LEDs on the 2000-LED recording
    // and lost 84 on live-20261020-182634 (and 1-2 on the other 1200 ones), so it is OFF (0) by default.
    int grave_frames = 0;
    static constexpr double RELINK_PX = 8.0;
    int relinked = 0;                 // total
    std::vector<int> died;            // pool indices that died in the last update (still intact)

private:
    std::vector<P2> Q_, pred_, src_, dst_;
    std::vector<int> hist_, free_, tid_, pairs_q_, pairs_t_, idx_, dup_;
    struct Grave {
        int k;          // pool index
        int died;       // frame
    };
    std::vector<Grave> grave_;
    std::vector<double> fx_, fy_;
    GridIndex qindex_, pindex_, qwide_;
    Rng rng_{12345};
    P2 glob_{0, 0};                  // last frame's common image motion
    Mat3 prev_rot_ = Mat3::Identity();   // last frame's sensor rotation (camera prev -> this)
    bool have_prev_rot_ = false;
    int new_track(int frame, const Spot &s);
};

}  // namespace live
