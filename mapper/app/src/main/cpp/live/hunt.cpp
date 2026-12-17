// The hunt (hard mode, 2026-11): where the unmapped LEDs must be (their wire regions), which of them
// the camera can see now (the hunt set's candidates), the anchors in view, and the advisor's target.
// Runs on the worker under Impl::m, every 500 ms (task_plan).
#include "engine_impl.hpp"

namespace live {

namespace {
inline bool is_done(const Landmark &l) { return l.status == LedStatus::Mapped || l.status == LedStatus::Approx; }
}  // namespace

double Engine::Impl::metres_per_map() const {
    if (tf.valid && tf.scale_known) return tf.s;
    if (gap_map > 0 && cfg.led_spacing_m > 0) return cfg.led_spacing_m / gap_map;
    return tf.valid ? tf.s : 1.0;
}

void Engine::Impl::compute_balls_locked() {
    // Wire regions of the not-done LEDs: within (id steps x spacing) of the placed ones on its wire
    balls.assign(size_t(N), Ball());
    for (int id = 1; id <= N; id++) {
        const Landmark &l = lms[size_t(id - 1)];
        if (is_done(l)) continue;
        Ball &b = balls[size_t(id - 1)];
        if (l.status == LedStatus::Glimpse && l.has_pos) {
            b = {l.X, gap_map, true};
            continue;
        }
        auto placed = [&](int j) {
            return j >= 1 && j <= N && strands.same_column(id, j) && is_done(lms[size_t(j - 1)]) && lms[size_t(j - 1)].has_pos;
        };
        int up = 0, dn = 0;
        for (int d = 1; d < 40 && !up; d++) {
            if (!strands.same_column(id, id - d)) break;
            if (placed(id - d)) up = id - d;
        }
        for (int d = 1; d < 40 && !dn; d++) {
            if (!strands.same_column(id, id + d)) break;
            if (placed(id + d)) dn = id + d;
        }
        if (up && dn) {
            const Vec3 &A = lms[size_t(up - 1)].X, &B = lms[size_t(dn - 1)].X;
            const double ra = (id - up) * gap_map, rb = (dn - id) * gap_map;
            b.c = A + (ra / (ra + rb)) * (B - A);
            b.r = std::min(ra, rb);
            b.ok = true;
        } else if (up || dn) {
            const int a = up ? up : dn;
            b.c = lms[size_t(a - 1)].X;
            b.r = std::abs(id - a) * gap_map;
            b.ok = true;
        }
    }

}

// Finish: a hunt-identified LED that never got two good views is placed on its viewing ray, at the
// point nearest its wire region (Glimpse). Without a wire region it stays unplaced.
void Engine::Impl::place_on_rays_locked() {
    if (gap_map <= 0) return;
    compute_balls_locked();
    int n = 0;
    for (int id = 1; id <= N; id++) {
        Landmark &l = lms[size_t(id - 1)];
        if (is_done(l) || l.status == LedStatus::Glimpse || !l.has_ray) continue;
        const Ball &b = balls[size_t(id - 1)];
        if (!b.ok) continue;
        const double s = std::max(0.2 / metres_per_map(), (b.c - l.ray_C).dot(l.ray_d));
        const Vec3 X = l.ray_C + s * l.ray_d;
        if ((X - b.c).norm() > b.r + gap_map) continue;   // the ray misses its wire: do not trust it
        l.X = X;
        l.has_pos = true;
        l.status = LedStatus::Glimpse;
        l.sigma = float(std::max(gap_map, (X - b.c).norm()));
        l.version++;
        n++;
    }
    if (n) log("finish: %d hunt-identified LEDs placed on their rays (glimpse)", n);
}

void Engine::Impl::hunt_geometry_locked(double now, PlannerIn &in) {
    regions_out.clear();
    region_ids.clear();
    in.in_view.assign(size_t(N), 0);
    in.hunt_cands.clear();
    close_now = false;
    new_target = false;
    if (!map_ready || !tf.valid || gap_map <= 0) {
        hunt_out = HuntTarget();
        return;
    }
    const double mpm = metres_per_map();
    const double arc = cfg.walk_mode == 1 ? 180 : cfg.walk_mode == 2 ? 90 : 360;
    in.after_laps = walked_deg >= LAPS * arc;

    // ---- the camera
    const bool cam_ok = last_valid_frame >= 0 && now - t_last_valid <= 0.5;
    // For what the camera (probably) sees: the last pose for up to 10 s (dead reckoned if possible),
    // so a lost pose can be found again with the LEDs that were in view.
    const bool view_ok = last_valid_frame >= 0 && now - t_last_valid <= 10.0;
    const Pose &vp = (!pose_valid && dead_reckoned) ? dr_pose : pose;
    Vec3 C = pose.centre();
    if (cam_ok) {
        double dmin = INF;
        for (const Landmark &l : lms)
            if (is_done(l) && l.has_pos) dmin = std::min(dmin, (l.X - C).squaredNorm());
        cam_dist_out = float(std::sqrt(dmin) * mpm);
        const Vec3 Ct = tf.to_tree(C);
        cam_axis_out = float(std::hypot(Ct.x(), Ct.y()) * mpm / tf.s);
        const Vec3 axis_t = tf.Q * Vec3(pose.R.row(2).transpose());   // optical axis, tree frame
        cam_pitch_out = float(std::asin(clampd(axis_t.z(), -1, 1)) / DEG);
        close_now = cam_dist_out < CLOSE_M;
    } else if (view_ok) {
        close_now = cam_dist_out < CLOSE_M;   // as last known
    }
    if (view_ok) {
        // Done LEDs in view (anchors in view); a wider margin while the pose is uncertain.
        const double mg = cam_ok ? 0.05 : 0.3;
        for (int i = 0; i < N; i++) {
            const Landmark &l = lms[size_t(i)];
            if (!is_done(l) || !l.has_pos) continue;
            Vec2 p;
            if (!K.project(vp.to_cam(l.X), p)) continue;
            in.in_view[size_t(i)] = p.x() > -mg * K.W && p.y() > -mg * K.H && p.x() < (1 + mg) * K.W && p.y() < (1 + mg) * K.H;
        }
    }

    compute_balls_locked();

    // ---- regions: greedy clusters of the ball centres (REGION_M), only reasonably placed balls
    const double R = REGION_M / mpm;
    std::vector<int> pend;
    for (int id = 1; id <= N; id++)
        if (balls[size_t(id - 1)].ok && balls[size_t(id - 1)].r <= 6 * gap_map) pend.push_back(id);
    std::vector<char> taken(size_t(N) + 1, 0);
    std::vector<Vec3> rc;
    for (int seed : pend) {
        if (taken[size_t(seed)]) continue;
        Vec3 c = balls[size_t(seed - 1)].c;
        std::vector<int> mem;
        for (int pass = 0; pass < 2; pass++) {
            mem.clear();
            Vec3 sum = Vec3::Zero();
            for (int id : pend)
                if (!taken[size_t(id)] && (balls[size_t(id - 1)].c - c).norm() <= R) {
                    mem.push_back(id);
                    sum += balls[size_t(id - 1)].c;
                }
            if (mem.empty()) break;
            c = sum / double(mem.size());
        }
        if (mem.empty()) {
            taken[size_t(seed)] = 1;
            continue;
        }
        for (int id : mem) taken[size_t(id)] = 1;
        rc.push_back(c);
        region_ids.push_back(mem);
    }

    // ---- the target: the biggest region (not one given up on recently); stick to it while it pays
    target_cooldown.erase(std::remove_if(target_cooldown.begin(), target_cooldown.end(),
                                         [&](const std::pair<Vec3, double> &c) { return c.second < now; }),
                          target_cooldown.end());
    int done_now = 0;
    for (const Landmark &l : lms) done_now += is_done(l);
    const bool hunting = planner.phase == Phase::Stubborn;
    int best = -1;
    for (size_t r = 0; r < rc.size(); r++) {
        bool cool = false;
        for (auto &c : target_cooldown) cool = cool || (c.first - rc[r]).norm() < R;
        if (cool) continue;
        if (best < 0 || region_ids[r].size() > region_ids[size_t(best)].size()) best = int(r);
    }
    int cur = -1;
    if (have_target)
        for (size_t r = 0; r < rc.size(); r++)
            if ((rc[r] - target_c).norm() < R && (cur < 0 || region_ids[r].size() > region_ids[size_t(cur)].size())) cur = int(r);
    if (have_target && done_now > target_found) {
        target_found = done_now;
        t_target_progress = now;
    }
    if (have_target && (cur < 0 || now - t_target_progress > TARGET_GIVEUP_S || now - t_target > TARGET_MAX_S)) {
        if (cur >= 0) target_cooldown.push_back({target_c, now + 90});
        have_target = false;
        cur = -1;
    }
    if (hunting && best >= 0 &&
        (!have_target || (cur >= 0 && region_ids[size_t(best)].size() > 2 * region_ids[size_t(cur)].size()))) {
        cur = best;
        have_target = true;
        target_c = rc[size_t(best)];
        t_target = t_target_progress = now;
        target_found = done_now;
        new_target = true;
    }
    if (cur >= 0) target_c = rc[size_t(cur)];
    if (!hunting) have_target = false;

    // ---- output: regions and the target (tree frame)
    for (size_t r = 0; r < rc.size(); r++) {
        Region g;
        const Vec3 p = tf.to_tree(rc[r]);
        g.x = float(p.x());
        g.y = float(p.y());
        g.z = float(p.z());
        double rad = 0;
        int seen = 0, hunted = 0;
        for (int id : region_ids[r]) {
            const Ball &b = balls[size_t(id - 1)];
            rad = std::max(rad, (b.c - rc[r]).norm() + 0.5 * b.r);
            const LedStatus st = lms[size_t(id - 1)].status;
            seen += st == LedStatus::Seen || st == LedStatus::Glimpse;
            hunted += hunt[size_t(id - 1)] != 0;
        }
        g.radius = float(rad * tf.s);
        g.count = int(region_ids[r].size());
        g.state = hunted ? 2 : seen ? 1 : 0;
        regions_out.push_back(g);
    }
    hunt_out = HuntTarget();
    if (have_target && cur >= 0) {
        const Vec3 p = tf.to_tree(target_c);
        hunt_out.active = true;
        hunt_out.x = float(p.x());
        hunt_out.y = float(p.y());
        hunt_out.z = float(p.z());
        hunt_out.radius = regions_out[size_t(cur)].radius;
        hunt_out.n_leds = regions_out[size_t(cur)].count;
        // Stand VIEW_M out from the region, horizontally away from the trunk, and look back at it.
        Vec3 out(p.x(), p.y(), 0);
        if (out.norm() < 1e-9) out = Vec3::UnitX();
        out.normalize();
        const double d = VIEW_M * tf.s / mpm;   // tree units
        for (int k = 0; k < 3; k++) {
            hunt_out.view[k] = float(p[k] + d * out[k]);
            hunt_out.look[k] = float(-out[k]);
        }
    }

    // ---- hunt candidates: unmapped LEDs whose region is in view (target region first)
    const bool want = cfg.max_hunt > 0 && (hunting || close_now);
    if (!want) return;
    std::vector<std::pair<double, int>> cand;
    std::vector<char> in_target(size_t(N) + 1, 0);
    if (cur >= 0)
        for (int id : region_ids[size_t(cur)]) in_target[size_t(id)] = 1;
    if (view_ok) {
        for (int id = 1; id <= N; id++) {
            const Ball &b = balls[size_t(id - 1)];
            if (!b.ok || is_done(lms[size_t(id - 1)])) continue;
            const Vec3 Y = vp.to_cam(b.c);
            if (Y.z() <= 0.05 / mpm || Y.norm() * mpm > HUNT_RANGE_M) continue;
            Vec2 p;
            if (!K.project(Y, p)) continue;
            if (p.x() < -0.1 * K.W || p.y() < -0.1 * K.H || p.x() > 1.1 * K.W || p.y() > 1.1 * K.H) continue;
            const double dc = std::hypot(p.x() - K.W / 2, p.y() - K.H / 2) / K.W;
            cand.push_back({(in_target[size_t(id)] ? 0.0 : 10.0) + dc, id});
        }
    } else if (hunting && cur >= 0) {
        for (int id : region_ids[size_t(cur)]) cand.push_back({0.0, id});
    }
    std::sort(cand.begin(), cand.end());
    for (auto &c : cand) in.hunt_cands.push_back(c.second);
    in.hunt = !in.hunt_cands.empty();
    in.close = close_now;
}

}  // namespace live
