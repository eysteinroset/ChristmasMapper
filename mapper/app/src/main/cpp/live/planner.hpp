// The planner: which LEDs are lit (anchors + a page of unmapped ones), and the phases.
//
// Anchors: <= 120 well-conditioned mapped LEDs, farthest-point sampled in 3D, re-chosen every 10 s;
// they keep blinking so the pose never loses its bearings. Mapped LEDs that are not anchors are off.
// The page's LEDs get their code words first; anchors are then taken from a larger farthest-point
// pool, skipping those whose code a page LED uses (so no unmapped LED is ever blocked by an anchor).
// Pages: every 4 s a new page of <= max_lit - |anchors| unmapped LEDs, no code word twice: the
// ones lit longest ago first (ties in a fixed random order), so every unmapped LED gets its turn
// once per rotation whatever gets mapped, re-anchored or merged meanwhile. Stubborn phase:
// anchors + the remaining ones (random halves when > 30 remain).
//
// Hunt (hard mode, 2026-11): when the camera is close to the tree, or after the laps (Phase::Stubborn
// = the hunt), a hunt set of <= max_hunt unmapped LEDs is lit at the hunt level (firmware "H": no
// sync, word[abs % 12]). Its LEDs come from the candidates the engine passes (the unmapped LEDs whose
// wire region is in view, the target region first); any two of them differ in >= 2 symbols in every
// 8-slot window (true for any two Golay words), so a 0.8 s look tells them apart. Anchors then come from the LEDs in view first.
#pragma once
#include <array>
#include <vector>

#include "common.hpp"

namespace live {

struct PlannerLed {
    uint8_t state = 0;          // 0 unknown, 1 seen (decoded, not in 3D), 2 done (mapped / approx)
    bool anchor_ok = false;     // well conditioned (>= 8 views, < 2 px, >= 10 deg spread)
    bool anchor_loose = false;  // mapped with >= 3 views (fallback while few are well conditioned)
    Vec3 X = Vec3::Zero();
};

struct PlannerIn {
    double now = 0;
    bool map_ready = false;
    bool walk_complete = false;  // the walk covered its arc (and >= 40 s)
    int yield_20s = 0;           // LEDs done in the last 20 s
    bool lost = false;           // the pose has been lost for a while (map ready, nothing to hold on to)
    std::vector<PlannerLed> leds;  // index id - 1
    // ---- hunt / close range (filled by the engine from the pose and the wire regions)
    bool hunt = false;           // light a hunt set (close to the tree, or the hunt phase)
    bool close = false;          // close: no page, only anchors in view + the hunt set
    bool after_laps = false;     // the laps are done: switch to the hunt phase when the yield drops
    std::vector<int> hunt_cands; // unmapped LEDs in view, best first
    std::vector<char> in_view;   // done LEDs that project into the current view (index id - 1)
};

class Planner {
public:
    static constexpr int MAX_ANCHORS = 120;
    static constexpr double PAGE_S = 4.0, ANCHOR_S = 10.0, STUBBORN_PASS_S = 30.0;
    static constexpr double HUNT_S = 3.0;      // the hunt set and the anchors in view are re-chosen this often
    static constexpr int VIEW_ANCHORS = 60;    // anchors from the LEDs in view (close range / hunt)
    static constexpr int HUNT_WINDOW = 8, HUNT_MIN_DIFF = 2;   // Golay d >= 6 over 12: every 8-window differs by >= 2

    void configure(int n_leds, int max_lit, const std::vector<int> &code_index, uint64_t seed);
    // The code words (for the hunt set's window rule) and the hunt set's size.
    void set_words(const std::vector<std::array<uint8_t, CODE_DATA>> &words, int max_hunt);
    // Two words differ in >= HUNT_MIN_DIFF symbols in every cyclic HUNT_WINDOW-slot window of 12.
    bool hunt_compatible(int id_a, int id_b) const;
    void start(double now);
    void tick(const PlannerIn &in);
    void force_finish() { phase = Phase::Finished; }

    Phase phase = Phase::Idle;
    std::vector<char> lit;           // desired lit set (index id - 1), includes the hunt set
    std::vector<char> hunt;          // the hunt part of it
    std::vector<int> hunt_ids;
    std::vector<int> anchors;        // anchors lit now (<= MAX_ANCHORS)
    int version = 0;                 // increments when `lit` changes
    bool want_finish = false;        // the planner thinks mapping is over
    int pages = 0, page = 0;
    int remaining = 0;
    std::string why;                 // last phase change reason (debug)

private:
    int n_ = 0, max_lit_ = 600;
    std::vector<int> code_, order_;
    Rng rng_{1};
    double t_start_ = 0, t_page_ = -1e9, t_anchor_ = -1e9;
    std::vector<int> rank_;          // fixed random order (ties)
    std::vector<int> pool_;          // anchor candidates, farthest-point order (more than needed)
    std::vector<double> last_lit_;   // when each LED was last lit
    double t_pass_ = 0;
    int passes_without_ = 0, half_ = 0;
    std::vector<int> halves_[2];
    int pass_start_done_ = 0;
    bool need_pages_ = true;
    bool reloc_ = false;             // lit set = the relocalisation set (pose lost)
    double t_reloc_ = -1e9;
    std::vector<std::array<uint8_t, CODE_DATA>> words_;
    int max_hunt_ = 40;
    std::vector<double> last_hunt_;  // when each LED was last in the hunt set
    double t_hunt_ = -1e9;
    bool hunting_ = false;
    std::vector<int> page_ids_;      // the current page (kept while the hunt set changes)
    std::vector<int> choose_hunt(const PlannerIn &in, double now);
    std::vector<int> view_anchors(const PlannerIn &in, const std::vector<int> &avoid_codes) const;
    void compose(const PlannerIn &in, double now, bool new_page, const std::vector<int> &page_pool);

    void choose_anchors(const PlannerIn &in);
    // As many well-placed mapped LEDs as the code allows, spread over the tree: when the pose is
    // lost, their codes are what brings it back.
    std::vector<int> reloc_set(const PlannerIn &in) const;
    // The next page from `pool` (least recently lit first) + anchors; sets `anchors`.
    std::vector<int> next_page(const std::vector<int> &pool, double now);
    void set_lit(const std::vector<int> &ids, const std::vector<int> &hunt_ids = {});
};

}  // namespace live
