// The advisor: what the app should say (live::Phrase), evaluated every 500 ms, rate limited:
// never the same phrase within 10 s, never more than one phrase per 4 s (Done / Ready excepted).
#pragma once
#include <vector>

#include "common.hpp"

namespace live {

struct AdvisorIn {
    double now = 0;
    Phase phase = Phase::Idle;
    bool map_ready = false;
    double lost_s = 0;              // time since the last valid pose (0 = valid now)
    double gyro_min_1s = 0;         // lowest gyro rate over the last second, deg/s
    double cam_speed = -1;          // m/s over the last second (-1 = unknown scale)
    double covered_deg = 0, covered_stall_s = 0;
    double arc_deg = 360;           // the walk mode's arc
    int walk_mode = 0;
    bool at_arc_end = false;        // the camera is at an end of the covered arc
    bool baseline_stall = false;    // the camera has not moved for 5 s
    int seen_unmapped = 0;
    int total = 0, done = 0;
    // Stubborn phase guidance from the expected positions of the remaining LEDs.
    bool guide = false;
    double guide_az_diff = 0;       // |azimuth of the remaining - camera azimuth|, degrees
    int guide_vertical = 0;         // +1 above the view, -1 below, 0 inside
    bool guide_closer = false;
    bool finished = false;
    int interp = 0;
    // Hunt (hard mode): a target region of missing LEDs.
    bool hunt_active = false;
    bool hunt_new_target = false;   // the target just changed
    double hunt_target_age = 0;     // s at the current target
    int found_10s = 0;              // LEDs placed in the last 10 s while hunting
};

class Advisor {
public:
    void start(double now);
    void tick(const AdvisorIn &in);
    std::vector<Phrase> out;        // to be taken by the engine
    Phrase last = Phrase::None;

private:
    double last_any_ = -1e9;
    double last_said_[int(Phrase::COUNT)] = {};
    bool half_ = false, almost_ = false, done_ = false;
    bool say(Phrase p, double now, bool force = false);
    bool say_every(Phrase p, double now, double min_s);   // say() and not within min_s of the last time
    int below_above_ = 0;
};

}  // namespace live
