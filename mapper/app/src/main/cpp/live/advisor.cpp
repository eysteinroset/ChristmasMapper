#include "advisor.hpp"

namespace live {

void Advisor::start(double now) {
    for (double &t : last_said_) t = -1e9;
    last_any_ = -1e9;
    half_ = almost_ = done_ = false;
    say(Phrase::Ready, now, true);
    say(Phrase::WalkLeft, now, true);
}

bool Advisor::say(Phrase p, double now, bool force) {
    const int k = int(p);
    if (!force) {
        if (now - last_said_[k] < 10.0) return false;
        if (now - last_any_ < 4.0) return false;
    }
    last_said_[k] = now;
    last_any_ = now;
    out.push_back(p);
    last = p;
    return true;
}

bool Advisor::say_every(Phrase p, double now, double min_s) {
    if (now - last_said_[int(p)] < min_s) return false;
    return say(p, now);
}

void Advisor::tick(const AdvisorIn &in) {
    const double now = in.now;
    if (in.finished) {
        if (!done_) {
            done_ = true;
            say(in.interp > 0 ? Phrase::DoneMissing : Phrase::Done, now, true);
        }
        return;
    }
    if (in.phase == Phase::Idle || in.phase == Phase::Finished) return;
    // Lost.
    if (in.map_ready && in.lost_s > 8.0) {
        say(Phrase::LostMap, now);
        return;
    }
    if (in.map_ready && in.lost_s > 2.0) {
        say(Phrase::PointAtLights, now);
        return;
    }
    // Too fast.
    if (in.gyro_min_1s > 45.0 || in.cam_speed > 0.35) {
        say(Phrase::Slower, now);
        return;
    }
    // Milestones.
    if (in.total > 0) {
        double f = double(in.done) / in.total;
        if (!half_ && f >= 0.5) {
            if (say(Phrase::Half, now)) half_ = true;
            return;
        }
        if (!almost_ && (f >= 0.9 || in.phase == Phase::Stubborn) && f < 1.0) {
            if (say(Phrase::AlmostDone, now)) almost_ = true;
            return;
        }
    }
    // The end of a half / quarter walk.
    if (in.walk_mode != 0 && in.at_arc_end && in.covered_stall_s >= 6.0 && in.covered_deg >= in.arc_deg - 30) {
        say(Phrase::TurnBack, now);
        return;
    }
    if (in.phase == Phase::Stubborn && in.hunt_active) {
        // The hunt: where to go, then how to film it; cheer when something turns up.
        if (in.hunt_new_target) {
            if (say_every(Phrase::HuntHere, now, 20.0)) return;
        }
        if (in.found_10s >= 3) {
            if (say_every(Phrase::FoundSome, now, 20.0)) return;
        }
        if (in.hunt_target_age > 20.0) {
            const Phrase p = below_above_ % 2 == 0 ? Phrase::FilmFromBelow : Phrase::FilmFromAbove;
            if (say_every(p, now, 25.0)) {
                below_above_++;
                return;
            }
        }
        return;
    }
    if (in.phase == Phase::Stubborn && in.guide) {
        if (in.guide_az_diff > 100) { say(Phrase::OtherSide, now); return; }
        if (in.guide_vertical > 0) { say(Phrase::FilmTop, now); return; }
        if (in.guide_vertical < 0) { say(Phrase::FilmBottom, now); return; }
        if (in.guide_closer) { say(Phrase::Closer, now); return; }
    }
    if (in.baseline_stall && in.seen_unmapped > 10 && in.map_ready) {
        say(Phrase::KeepGoing, now);
        return;
    }
}

}  // namespace live
