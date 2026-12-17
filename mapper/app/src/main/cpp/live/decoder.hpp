// Soft, continuous decoding per track (decode.cpp's chunk decoder, as a sliding window): colour
// evidence per absolute data slot, scored against the code words of the LEDs lit right now.
// Identified when the best code leads the runner-up by >= 8 over >= 8 distinct data slots and the
// sync slots look like sync. A long track with good sync that never decodes is a merged blob.
#pragma once
#include <array>
#include <vector>

#include "common.hpp"
#include "tracker.hpp"

namespace live {

// The candidates: LEDs lit now and their code words (unique among them, the planner's rule).
struct LitCodes {
    std::vector<int> ids;
    std::vector<std::array<uint8_t, CODE_DATA>> codes;
    void build(const std::vector<char> &lit, const std::vector<std::array<uint8_t, CODE_DATA>> &all_codes);
};

struct DecodeOut {
    int best = 0, second = 0;     // LED ids (0 = none)
    float margin = 0;
    int slots = 0;                // distinct data slots with evidence
    int entries = 0;              // data slot entries with evidence in the window
    int span = 0;                 // abs slots covered by the window's evidence
    float sync_mean = 0, sync_w = 0;
    bool sync_ok = true;
    float mixed = 0;              // share of coloured data-slot frames off every class ray
};

struct Decoder {
    static constexpr double MIN_MARGIN = 8.0;
    static constexpr int MIN_SLOTS = 8;
    static constexpr int WINDOW = 2 * CODE_PERIOD;   // two cycles
    static constexpr double SYNC_MIN = -1.2039728;   // log(0.3)
    static constexpr double MAX_MIXED = 0.15;        // more blended frames than this: two LEDs (real single LEDs: < 1 %)

    static void add(Track &t, long long abs, const float l[3], float w, bool off = false);
    // Scores the window's evidence against the lit codes.
    static bool decode(const Track &t, const LitCodes &lit, DecodeOut &out, std::vector<float> &scratch);
    // Per completed data slot: does the evidence contradict the code of `code`? Updates
    // t.check_bits (bit 0 = latest, 1 = miss). Returns the number of new checks.
    static int check(Track &t, const std::array<uint8_t, CODE_DATA> &code);
    static bool suspect(const Track &t) { return __builtin_popcount(t.check_bits & 0xF) >= 2; }
    // A merged blob (two LEDs in one spot): long enough (>= 3 s of frames), the window covers well
    // over a cycle with good sync evidence (both LEDs show the same sync colours), and still no
    // code wins.
    // Blended colours in the slots where the two codes differ give it away even when a code
    // happens to win for a moment.
    static bool merged(const DecodeOut &d, int frames) {
        return (d.margin < MIN_MARGIN || d.mixed >= MAX_MIXED) && d.slots >= MIN_SLOTS && d.span >= 24 &&
               d.entries >= 16 && d.sync_ok && d.sync_w >= 2 && frames >= 90;
    }
};

}  // namespace live
