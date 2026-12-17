// The live engine: construction, threads, commands, snapshot (see engine_impl.hpp).
#include <cstdarg>
#include <cstdlib>

#include "engine_impl.hpp"
#ifdef __ANDROID__
#include <android/log.h>
#endif

namespace live {

EngineOptions &engine_options() {
    static EngineOptions o;
    return o;
}

namespace {
std::mutex reg_m;
std::vector<std::pair<const Engine *, Engine::Impl *>> &registry() {
    static std::vector<std::pair<const Engine *, Engine::Impl *>> r;
    return r;
}
}  // namespace

void *engine_internals(const Engine &e) {
    std::lock_guard<std::mutex> g(reg_m);
    for (auto &p : registry())
        if (p.first == &e) return p.second;
    return nullptr;
}

// ---- sensors

bool SensorBuf::rotation_at(double t, Mat3 &Rwd) const {
    if (q.empty()) return false;
    auto it = std::lower_bound(q.begin(), q.end(), t,
                               [](const std::pair<double, Eigen::Quaterniond> &a, double v) { return a.first < v; });
    if (it == q.end()) {
        const auto &b = q.back();
        if (t - b.first > 0.1) return false;
        Rwd = b.second.toRotationMatrix();
        return true;
    }
    if (it == q.begin()) {
        if (it->first - t > 0.1) return false;
        Rwd = it->second.toRotationMatrix();
        return true;
    }
    const auto &a = *(it - 1), &b = *it;
    double span = b.first - a.first;
    if (span > 0.2) {
        Rwd = (t - a.first < b.first - t ? a.second : b.second).toRotationMatrix();
        return true;
    }
    double u = span > 1e-9 ? (t - a.first) / span : 0;
    Rwd = a.second.slerp(u, b.second).toRotationMatrix();
    return true;
}

bool SensorBuf::gyro_between(double t0, double t1, Vec3 &rot) const {
    rot.setZero();
    if (w.size() < 2 || t1 <= t0 || w.back().first < t1 - 0.05 || w.front().first > t0) return false;
    // Piecewise-constant rate from each sample to the next.
    for (size_t i = 0; i + 1 < w.size(); i++) {
        double a = std::max(t0, w[i].first), b = std::min(t1, w[i + 1].first);
        if (b > a) rot += w[i].second * (b - a);
    }
    if (w.back().first < t1) rot += w.back().second * (t1 - std::max(t0, w.back().first));
    return true;
}

// ---- construction

Engine::Impl::Impl(const Config &c) : cfg(c) {
    opt = engine_options();
    N = std::max(0, cfg.n_leds);
    codes = cfg.codes;
    codes.resize(N);
    code_index = cfg.code_index;
    if (int(code_index.size()) != N) {
        code_index.resize(N);
        for (int i = 0; i < N; i++) code_index[i] = i;
    }
    strands.configure(cfg);
    K.W = cfg.width;
    K.H = cfg.height;
    K.f = cfg.focal_px;
    K.k1 = 0;
    clock.configure(cfg.code_hz > 0 ? cfg.code_hz : 10, cfg.height);
    lit.assign(N, 0);
    hunt.assign(N, 0);
    hunt_level = std::max(1, std::min(255, cfg.hunt_level));
    litc.build(lit, codes);
    lms.resize(N);
    led_track.assign(N + 1, -1);
    planner.configure(N, cfg.max_lit, code_index, 2026);
    planner.set_words(codes, cfg.max_hunt);
    if (!opt.synchronous) worker = std::thread([this] { worker_loop(); });
}

Engine::Impl::~Impl() {
    {
        std::lock_guard<std::mutex> g(m);
        stop = true;
    }
    cv.notify_all();
    if (worker.joinable()) worker.join();
}

void Engine::Impl::log(const char *fmt, ...) const {
    va_list ap;
#ifdef __ANDROID__
    // On the phone the engine's log goes to logcat (tag "live"), so a run in the field can be read
    // afterwards with adb; opt.verbose only concerns the PC tools.
    va_start(ap, fmt);
    __android_log_vprint(ANDROID_LOG_INFO, "live", fmt, ap);
    va_end(ap);
    return;
#endif
    if (!opt.verbose) return;
    FILE *f = opt.log ? opt.log : stderr;
    va_start(ap, fmt);
    fprintf(f, "[%7.2f] ", t_last - (t_first < 0 ? t_last : t_first));
    vfprintf(f, fmt, ap);
    fputc('\n', f);
    va_end(ap);
}

void Engine::Impl::worker_loop() {
    while (true) {
        double now;
        {
            std::unique_lock<std::mutex> lk(m);
            cv.wait_for(lk, std::chrono::milliseconds(20));
            if (stop) return;
            if (!started || finished) continue;
            now = t_last;
        }
        worker_tick(now);
    }
}

void Engine::Impl::worker_tick(double now) {
    std::lock_guard<std::mutex> tk(task_m);
    {
        std::lock_guard<std::mutex> g(m);
        if (finished || !started) return;
    }
    task_timing(now);
    if (now >= next_colour) {
        task_colour(now);
        next_colour = now + 5.0;
    }
    if (now >= next_boot) {
        bool ready;
        {
            std::lock_guard<std::mutex> g(m);
            ready = map_ready;
        }
        if (!ready) task_bootstrap(now);
        next_boot = now + 0.5;
    }
    bool ready;
    {
        std::lock_guard<std::mutex> g(m);
        ready = map_ready;
    }
    if (ready && now >= next_local) {
        task_local_ba(now);
        next_local = now + 1.0;
    }
    if (ready && now >= next_global) {
        task_global_ba(now, false);
        next_global = now + 30.0;
    }
    if (now >= next_plan) {
        task_plan(now);
        next_plan = now + 0.5;
    }
}

// ---- commands

void Engine::Impl::set_lit(const std::vector<char> &nl, const std::vector<char> &nh, double t) {
    if (nl == lit && nh == hunt) return;
    lit = nl;
    hunt = nh;
    {
        // The normal decoder's candidates: lit LEDs that show the normal code (sync + word).
        std::vector<char> normal(lit);
        for (int i = 0; i < N; i++)
            if (hunt[i]) normal[i] = 0;
        litc.build(normal, codes);
        litc_hunt.build(hunt, codes);
        lith.add(t, normal);
    }
    lit_changes.push_back(t);
    if (lit_changes.size() > 8) lit_changes.erase(lit_changes.begin());
}

void Engine::Impl::on_command_done(double t, const std::string &cmd, const std::string &) {
    if (cmd.empty()) return;
    t_any = std::max(t_any, t);
    if (cmd[0] == 'M') {
        std::vector<uint8_t> bits, hbits;
        if (!decode_lit_hunt(cmd, bits, hbits)) return;
        std::vector<char> nl(N, 0), nh(N, 0);
        for (int i = 0; i < N; i++) {
            nh[i] = lit_has(hbits, i + 1);
            nl[i] = lit_has(bits, i + 1) || nh[i];
        }
        set_lit(nl, nh, t);
        auto it = std::find(pending_m.begin(), pending_m.end(), cmd);
        if (it != pending_m.end()) pending_m.erase(pending_m.begin(), it + 1);
    } else if (cmd[0] == 'K') {
        if (t_k_first < 0) t_k_first = t;
        clock.code_started(t);
        k_acked = true;
    } else if (cmd[0] == 'V') {
        last_level = std::max(1, atoi(cmd.c_str() + 1));
        level_seen = true;
    } else if (cmd[0] == 'W') {
        hunt_level = std::max(1, atoi(cmd.c_str() + 1));
    }
}

void Engine::Impl::on_command_failed(const std::string &cmd) {
    if (cmd.empty()) return;
    if (cmd[0] == 'M') {
        auto it = std::find(pending_m.begin(), pending_m.end(), cmd);
        if (it == pending_m.end()) return;
        pending_m.erase(it);
        planner_version_sent = -1;   // re-send the planner's current set
        t_last_m = -1e9;
    } else if (cmd[0] == 'K' || cmd[0] == 'V' || cmd[0] == 'W') {
        cmds.push_back(cmd);
    }
}

void Engine::Impl::issue_commands(double now) {
    if (planner.version == planner_version_sent) return;
    if (now - t_last_m < 0.5) return;   // <= 2 "M" per second
    std::vector<uint8_t> bits((N + 7) / 8, 0), hbits((N + 7) / 8, 0);
    bool any_h = false;
    for (int i = 0; i < N; i++) {
        if (planner.hunt[i]) {
            lit_set(hbits, i + 1, true);
            any_h = true;
        } else if (planner.lit[i]) {
            lit_set(bits, i + 1, true);
        }
    }
    if (any_h && !w_sent) {
        cmds.push_back("W" + std::to_string(std::max(1, std::min(255, cfg.hunt_level))));
        w_sent = true;
    }
    std::string c = encode_lit_hunt(bits, hbits);
    cmds.push_back(c);
    pending_m.push_back(c);
    if (pending_m.size() > 8) pending_m.erase(pending_m.begin());
    planner_version_sent = planner.version;
    t_last_m = now;
}

// ---- snapshot

TrackStatus Engine::Impl::track_status(const Track &tr) const {
    if (tr.n_ob >= 6 && tr.wsum < 0.25 * tr.n_ob) return TrackStatus::Noise;
    if (tr.is_static && !tr.led && !tr.assoc) return TrackStatus::Static;
    if (tr.led) {
        const Landmark &l = lms[tr.led - 1];
        return (l.status == LedStatus::Mapped || l.status == LedStatus::Approx) ? TrackStatus::Mapped
                                                                                : TrackStatus::Identified;
    }
    if (tr.assoc) return TrackStatus::Mapped;
    if (tr.merged) return TrackStatus::Merged;
    if (tr.ev_last_abs != LLONG_MIN) return TrackStatus::Decoding;
    return TrackStatus::New;
}

// A ring on the camera image: only what we know is ours (identified, associated by the pose, a merged
// pair) or what already blinks like our code.
bool Engine::Impl::track_ours(const Track &tr, TrackStatus st) const {
    switch (st) {
        case TrackStatus::Identified:
        case TrackStatus::Mapped:
        case TrackStatus::Merged: return true;
        case TrackStatus::Decoding: return tr.blinks;
        default: return false;
    }
}

std::string Engine::Impl::status_line() const {
    char buf[400];
    int nl = 0;
    for (char c : lit) nl += c;
    snprintf(buf, sizeof buf,
             "t %.0fs | timing %s %.2f ro %.0fms drift %.0fppm | tracks %d | kf %d | pose %s %d/%d %.1fpx | "
             "f %.0f k1 %.3f | BA %d/%d | lit %d | id %d split %d | gated %d/%zu | %s",
             t_last - t_start, clock.model.valid ? "ok" : "--", clock.model.score, clock.model.readout * 1000,
             clock.drift_ppm(), int(tracker.active.size()), int(kfs.size()), pose_valid ? "ok" : "--", pose_inliers,
             pose_corr, pose_err, K.f, K.k1, ba_local_runs, ba_global_runs, nl, n_ident, n_split, gated,
             kept_spots.size() + size_t(gated), planner.why.c_str());
    return buf;
}

Snapshot Engine::Impl::snapshot() const {
    Snapshot s;
    s.phase = finished ? Phase::Finished : planner.phase;
    s.total = N;
    s.leds.resize(N);
    for (int i = 0; i < N; i++) {
        const Landmark &l = lms[i];
        LedState &o = s.leds[i];
        o.status = l.status;
        if (l.has_pos && tf.valid) {
            Vec3 p = tf.to_tree(l.X);
            o.x = float(p.x());
            o.y = float(p.y());
            o.z = float(p.z());
            o.sigma = float(l.sigma * tf.s);
        }
        o.views = uint16_t(std::min<size_t>(65535, l.views.size()));
        o.lit = lit[i] != 0;
        o.hunt = hunt[i] != 0;
        s.hunt_lit += o.hunt;
        switch (l.status) {
            case LedStatus::Mapped: s.mapped++; break;
            case LedStatus::Approx: s.approx++; break;
            case LedStatus::Interp: s.interp++; break;
            case LedStatus::Seen: s.seen++; break;
            case LedStatus::Glimpse: s.glimpse++; break;
            default: break;
        }
        s.lit += o.lit;
    }
    s.tracks = int(tracker.active.size());
    s.tracks2d.reserve(tracker.active.size());
    for (int k : tracker.active) {
        const Track &tr = tracker.tracks[k];
        if (tr.miss) continue;
        TrackStatus st = track_status(tr);
        s.merged += st == TrackStatus::Merged;
        const bool ours = track_ours(tr, st);
        s.tracks2d.push_back({tr.x, tr.y, tr.r, st, tr.led ? tr.led : tr.assoc, ours});
    }
    // A dead-reckoned pose (sensor rotation, centre held, <= DR_S) is shown too, flagged.
    s.pose_valid = (pose_valid || dead_reckoned) && tf.valid;
    if (s.pose_valid) tf.pose_to_tree(pose_valid ? pose : dr_pose, s.R, s.t);
    s.focal_px = K.f;
    s.k1 = K.k1;
    s.scale_known = tf.scale_known;
    if (tf.valid) {
        float zmax = 0;
        std::vector<double> rad;
        for (int i = 0; i < N; i++) {
            const LedState &o = s.leds[i];
            if (o.status != LedStatus::Mapped && o.status != LedStatus::Approx) continue;
            zmax = std::max(zmax, o.z);
            rad.push_back(std::hypot(o.x, o.y));
        }
        s.tree_height = zmax;
        s.tree_radius = float(percentile_of(rad, 0.95));
        s.trail.reserve(trail.size());
        for (const Vec3 &c : trail) {
            Vec3 p = tf.to_tree(c);
            s.trail.push_back({float(p.x()), float(p.y()), float(p.z())});
        }
    }
    s.azimuth_covered_deg = cover_deg;
    s.azimuth_now_deg = az_now;
    s.regions = regions_out;
    s.hunt = hunt_out;
    s.cam_distance = cam_dist_out;
    s.cam_axis_distance = cam_axis_out;
    s.cam_pitch_deg = cam_pitch_out;
    s.close = close_now;
    s.dead_reckoned = dead_reckoned;
    s.expected = expected;
    s.expected_led = expected_led;
    s.expected_state = expected_state;
    s.fps = float(fps_ema);
    s.ms_per_frame = float(ms_ema);
    s.status = status_line();
    return s;
}

// ---- public API

Engine::Engine(const Config &cfg) : impl_(new Impl(cfg)) {
    std::lock_guard<std::mutex> g(reg_m);
    registry().push_back({this, impl_.get()});
}

Engine::~Engine() {
    std::lock_guard<std::mutex> g(reg_m);
    auto &r = registry();
    for (size_t i = 0; i < r.size(); i++)
        if (r[i].first == this) {
            r.erase(r.begin() + long(i));
            break;
        }
}

void Engine::set_colour_model(const ColourModel &m) {
    std::lock_guard<std::mutex> g(impl_->m);
    if (m.valid) impl_->colour.set(m);
}

void Engine::frame(double t, double exposure_s, const Spot *spots, int n) {
    impl_->frame(t, exposure_s, spots, n);
    if (impl_->opt.synchronous) impl_->worker_tick(t);
    else impl_->cv.notify_one();
}

void Engine::gyro(double t, float wx, float wy, float wz) {
    std::lock_guard<std::mutex> g(impl_->sm);
    auto &q = impl_->sensors.g;
    q.push_back({t, std::sqrt(double(wx) * wx + double(wy) * wy + double(wz) * wz) / DEG});
    while (q.size() > 2 && q.front().first < t - 3.0) q.pop_front();
    auto &w = impl_->sensors.w;
    if (w.empty() || t > w.back().first) w.push_back({t, Vec3(wx, wy, wz)});
    while (w.size() > 2 && w.front().first < t - 3.0) w.pop_front();
}

void Engine::rotation(double t, float qw, float qx, float qy, float qz) {
    std::lock_guard<std::mutex> g(impl_->sm);
    auto &q = impl_->sensors.q;
    Eigen::Quaterniond v(qw, qx, qy, qz);
    if (v.norm() < 1e-6) return;
    v.normalize();
    if (!q.empty() && t <= q.back().first) return;   // out of order
    // Keep the hemisphere continuous for slerp.
    if (!q.empty() && q.back().second.dot(v) < 0) v.coeffs() *= -1;
    q.push_back({t, v});
    while (q.size() > 2 && q.front().first < t - 3.0) q.pop_front();
}

void Engine::command_done(double t, const std::string &cmd, const std::string &reply) {
    std::lock_guard<std::mutex> g(impl_->m);
    impl_->on_command_done(t, cmd, reply);
}

void Engine::command_failed(const std::string &cmd) {
    std::lock_guard<std::mutex> g(impl_->m);
    impl_->on_command_failed(cmd);
}

void Engine::Impl::start_timers(double now, bool say) {
    t_start = now;
    if (t_first < 0) t_first = now;
    planner.start(now);
    PlannerIn in;
    in.now = now;
    in.leds.resize(N);
    planner.tick(in);
    issue_commands(now);
    if (say) {
        advisor.start(now);
        for (Phrase p : advisor.out) phrases.push_back(p);
        advisor.out.clear();
    }
    next_colour = now + 5;
    next_boot = now + 1;
    next_local = now + 1;
    next_global = now + 1e9;   // set when the map exists
    next_plan = now + 0.5;
}

void Engine::start() {
    Impl &s = *impl_;
    std::lock_guard<std::mutex> g(s.m);
    if (s.started) return;
    s.started = true;
    s.cmds.push_back("V" + std::to_string(s.level_seen ? s.last_level : 2));
    double now = std::max(s.t_last, s.t_any);
    {
        std::lock_guard<std::mutex> sg(s.sm);
        if (!s.sensors.q.empty()) now = std::max(now, s.sensors.q.back().first);
        if (!s.sensors.g.empty()) now = std::max(now, s.sensors.g.back().first);
    }
    if (now > 0) {
        s.start_timers(now, true);
    } else {
        // No timestamp yet: the first page goes out now, the clocks start with the first frame.
        s.start_timers(0, true);
        s.start_timers_pending = true;
    }
    char k[16];
    snprintf(k, sizeof k, "K%g", s.cfg.code_hz > 0 ? s.cfg.code_hz : 10.0);
    s.cmds.push_back(k);
}

void Engine::finish() {
    Impl &s = *impl_;
    std::lock_guard<std::mutex> tk(s.task_m);
    bool ready;
    {
        std::lock_guard<std::mutex> g(s.m);
        if (s.finished) return;
        ready = s.map_ready;
    }
    if (ready) s.task_global_ba(s.t_last, true);
    std::lock_guard<std::mutex> g(s.m);
    s.finish_locked_parts();
}

Snapshot Engine::snapshot() const {
    std::lock_guard<std::mutex> g(impl_->m);
    return impl_->snapshot();
}

std::vector<std::string> Engine::take_commands() {
    std::lock_guard<std::mutex> g(impl_->m);
    std::vector<std::string> out;
    out.swap(impl_->cmds);
    return out;
}

std::vector<Phrase> Engine::take_phrases() {
    std::lock_guard<std::mutex> g(impl_->m);
    std::vector<Phrase> out;
    out.swap(impl_->phrases);
    return out;
}

std::string Engine::export_json() const {
    std::lock_guard<std::mutex> g(impl_->m);
    return impl_->export_json();
}

}  // namespace live
