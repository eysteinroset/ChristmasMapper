// The camera-thread side of the engine: tracking, evidence, decoding, pose, keyframes and the
// triangulation of newly identified LEDs. Everything here runs under Impl::m.
#include <chrono>

#include "engine_impl.hpp"

namespace live {

namespace {
inline bool is_done(const Landmark &l) { return l.status == LedStatus::Mapped || l.status == LedStatus::Approx; }
inline int rank(LedStatus s) {
    return s == LedStatus::Mapped ? 3 : s == LedStatus::Approx ? 2 : s == LedStatus::Seen ? 1 : 0;
}
}  // namespace

void Engine::Impl::frame(double t, double exposure, const Spot *spots_in, int n_in) {
    auto wall0 = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> g(m);
    if (finished) return;
    if (t_first < 0) t_first = t;
    double dt = frame_idx >= 0 ? t - t_last : 0;
    if (frame_idx >= 0 && dt <= 0) return;   // out of order
    frame_idx++;
    const int fi = frame_idx;
    t_last = t;
    t_any = std::max(t_any, t);
    if (start_timers_pending) {
        // start() came before any timestamp: restart the planner's and advisor's clocks now (the
        // first page was already sent; re-sending the same set is a no-op for the planner).
        start_timers_pending = false;
        t_last_m = -1e9;
        start_timers(t, false);
    }
    if (dt > 0 && dt < 1) fps_ema = fps_ema > 0 ? 0.95 * fps_ema + 0.05 / dt : 1 / dt;

    // Sensor rotation at the middle of the exposure; the gyro integrated since the last frame.
    Mat3 S = Mat3::Identity();
    bool hasS = false, hasG = false;
    Vec3 grot = Vec3::Zero();
    const double tmid = t + exposure / 2 + clock.model.readout / 2;
    {
        std::lock_guard<std::mutex> sg(sm);
        Mat3 Rwd;
        if (sensors.rotation_at(tmid, Rwd)) {
            S = Rwd * r_dev_cam();
            hasS = true;
        }
        if (t_mid_prev > 0 && tmid - t_mid_prev < 0.2) hasG = sensors.gyro_between(t_mid_prev, tmid, grot);
    }
    t_mid_prev = tmid;
    last_exposure = exposure;
    // The detector's threshold: the dimmest spots sit at it (a low percentile of the peaks).
    for (int i = 0; i < n_in; i++) peak_hist[std::min(63, std::max(0, int(spots_in[i].peak) / 4))]++;
    if (fi % 30 == 29) {
        long tot = 0;
        for (int c : peak_hist) tot += c;
        long acc = 0;
        for (int b = 0; b < 64; b++) {
            acc += peak_hist[b];
            if (acc >= tot / 50) {
                spot_threshold = std::max(4.0, 4.0 * b);
                break;
            }
        }
        for (int &c : peak_hist) c /= 2;
    }
    // Colour per spot; threshold-level grey specks (sensor noise, a lamp's halo) are dropped: no
    // colour, no position worth tracking, and in bursts they drown the LEDs.
    col.clear();
    kept_spots.clear();
    for (int i = 0; i < n_in; i++) {
        SpotColour c;
        colour.eval(spots_in[i].cr, spots_in[i].cb, c);
        if (spots_in[i].peak < spot_threshold + 4 && spots_in[i].r < 1.8f && c.w < 0.5f) {
            // These are the grey class: what the camera's noise looks like.
            if (started && (fi & 3) == 0) {
                gsamp.push_back({spots_in[i].cr, spots_in[i].cb});
                if (gsamp.size() > 4000) gsamp.pop_front();
            }
            continue;
        }
        col.push_back(c);
        kept_spots.push_back(spots_in[i]);
    }
    gate_spots(t, hasS, S);
    const Spot *spots = kept_spots.data();
    const int n = int(kept_spots.size());
    if (started)
        for (int i = 0; i < n; i++) clock.add(t, exposure, spots[i].y, col[i].cls);
    clock.prune(t);
    if (started && clock.model.valid) {
        const TimingModel &tm = clock.model;
        for (int i = 0; i < n; i++) {
            double yr = spots[i].y / K.H;
            double ph = tm.phase(t, yr, exposure);
            if (!tm.clean(ph, exposure)) continue;
            int s = pmod((long long)std::floor(ph), tm.period);
            if (s < CODE_SYNC) {
                auto &q = csamp[s];
                q.push_back({spots[i].cr, spots[i].cb});
                if (q.size() > 4000) q.pop_front();
            }
        }
    }
    // 2D tracks.
    // Camera (previous frame) -> camera (this frame): from the gyro (R_wd advances by exp(w dt) in
    // device axes), else from the rotation vector.
    Mat3 Rrel;
    const Mat3 *pr = nullptr;
    if (!opt.no_sensor_tracking) {
        if (hasG) {
            Rrel = r_dev_cam().transpose() * m3d::exp_so3(-grot) * r_dev_cam();
            pr = &Rrel;
        } else if (hasS && have_S_prev) {
            Rrel = S.transpose() * S_prev;
            pr = &Rrel;
        }
    }
    tracker.wide = close_now;
    tracker.update(fi, t, exposure, spots, n, col.data(), pr, K, spot_track);
    if (started && map_ready)
        for (int k : tracker.died) glimpse_flush(tracker.tracks[k]);
    have_S_prev = hasS;
    if (hasS) S_prev = S;

    FrameRec &rec = fr(fi);
    rec = FrameRec();
    rec.frame = fi;
    rec.t = t;
    rec.hasS = hasS;
    rec.S = S;

    if (started) {
        if (clock.model.valid)
            for (int k : tracker.active) add_evidence(tracker.tracks[k]);
        decode_tracks(fi);
        if (map_ready) {
            track_pose(fi, t, hasS, S, spots, n);
            if (!pose_valid) lost_total += dt;
        }
        rec.pose_valid = pose_valid && last_valid_frame == fi;
        rec.pose = pose;
        if (rec.pose_valid) glimpse_accumulate(fi, t);
        if (fi % 30 == 0) glimpses.expire(t);
        // Keyframes only from well-supported poses (close to the tree a pose may rest on a handful).
        if (rec.pose_valid && pose_inliers >= KF_MIN_INLIERS) maybe_keyframe(fi, t, hasS, S);
        triangulate_dirty(40);
        walk_bookkeeping(t);
    }
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - wall0).count();
    ms_ema = ms_ema > 0 ? 0.95 * ms_ema + 0.05 * ms : ms;
    ms_max = std::max(ms_max, ms);
    ms_sum += ms;
    frames_done++;
}

// Soft envelope gating (after the first lap): spots far outside the tree as the predicted pose sees it
// (the projected mapped LEDs, dilated by 15 % of their extent + 40 px) are the sky, the horizon and
// the neighbours' lamps (2026-11-11: 30 % of all spots). They are dropped before tracking: less load,
// no false associations. Inside the margin everything is tracked as before.
void Engine::Impl::gate_spots(double t, bool hasS, const Mat3 &S) {
    gated = 0;
    if (!map_ready || last_valid_frame < 0 || t - t_last_valid > 0.5) return;
    const double arc = cfg.walk_mode == 1 ? 180 : cfg.walk_mode == 2 ? 90 : 360;
    if (cover_deg < arc - 20) return;
    Pose pred = pose;
    if (hasS && S_last_valid_ok) pred.R = (S.transpose() * S_last_valid) * pose.R;
    pred.t = -pred.R * (pose.centre() + vel * (t - t_last_valid));
    constexpr int CELL = 40;
    const int gw = (K.W + CELL - 1) / CELL, gh = (K.H + CELL - 1) / CELL;
    gate_mask.assign(size_t(gw) * gh, 0);
    double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    int np = 0;
    for (int i = 0; i < N; i++) {
        const Landmark &l = lms[i];
        if (!l.has_pos || !(l.status == LedStatus::Mapped || l.status == LedStatus::Approx)) continue;
        Vec2 p;
        if (!K.project(pred.to_cam(l.X), p)) continue;
        x0 = std::min(x0, p.x());
        y0 = std::min(y0, p.y());
        x1 = std::max(x1, p.x());
        y1 = std::max(y1, p.y());
        if (p.x() < 0 || p.y() < 0 || p.x() >= K.W || p.y() >= K.H) continue;
        gate_mask[size_t(int(p.y()) / CELL) * gw + int(p.x()) / CELL] = 1;
        np++;
    }
    if (np < 30) return;
    const double margin = GATE_REL * std::max(x1 - x0, y1 - y0) + GATE_PX;
    const int r = int(std::ceil(margin / CELL));
    // Dilate (separable box: rows, then columns).
    std::vector<uint8_t> tmp(gate_mask.size(), 0);
    for (int y = 0; y < gh; y++) {
        int last = -1000000;
        for (int x = 0; x < gw; x++) if (gate_mask[size_t(y) * gw + x]) last = x;
        // two sweeps for a symmetric box
        for (int x = 0, l = -1000000; x < gw; x++) {
            if (gate_mask[size_t(y) * gw + x]) l = x;
            if (x - l <= r) tmp[size_t(y) * gw + x] = 1;
        }
        for (int x = gw - 1, l = 1000000; x >= 0; x--) {
            if (gate_mask[size_t(y) * gw + x]) l = x;
            if (l - x <= r) tmp[size_t(y) * gw + x] = 1;
        }
        (void)last;
    }
    std::fill(gate_mask.begin(), gate_mask.end(), 0);
    for (int x = 0; x < gw; x++) {
        for (int y = 0, l = -1000000; y < gh; y++) {
            if (tmp[size_t(y) * gw + x]) l = y;
            if (y - l <= r) gate_mask[size_t(y) * gw + x] = 1;
        }
        for (int y = gh - 1, l = 1000000; y >= 0; y--) {
            if (tmp[size_t(y) * gw + x]) l = y;
            if (l - y <= r) gate_mask[size_t(y) * gw + x] = 1;
        }
    }
    size_t w = 0;
    for (size_t i = 0; i < kept_spots.size(); i++) {
        const Spot &sp = kept_spots[i];
        int cx = std::min(gw - 1, std::max(0, int(sp.x) / CELL)), cy = std::min(gh - 1, std::max(0, int(sp.y) / CELL));
        if (!gate_mask[size_t(cy) * gw + cx]) {
            gated++;
            continue;
        }
        kept_spots[w] = sp;
        col[w] = col[i];
        w++;
    }
    kept_spots.resize(w);
    col.resize(w);
    gate_active = true;
}

// A point source's blob grows slowly with its peak: r = sigma * sqrt(2 ln(peak / threshold)), the
// optics' sigma (real curtain recordings: median 2.5 px, 90 % below 4.3 px); light scattered by the
// foliage is wider and dimmer. Saturated blobs bloom: no information (0).
uint8_t Engine::Impl::blob_sigma10(float r, float peak) const {
    if (peak >= 240) return 0;
    double lr = std::log(std::max(1.05, double(peak) / spot_threshold));
    double sigma = r / std::sqrt(2 * std::max(lr, 0.2));
    return uint8_t(clampd(sigma * 10, 1, 255));
}

bool Engine::Impl::in_lit_guard(double ts) const {
    for (double c : lit_changes)
        if (std::abs(ts - c) < 0.12) return true;
    return false;
}

void Engine::Impl::add_evidence(Track &tr) {
    const TimingModel &tm = clock.model;
    for (int k = std::max(tr.ob_first(), tr.valid_from); k < tr.n_ob; k++) {
        const Track::Ob &o = tr.ob(k);
        if (o.frame <= tr.ev_frame) continue;
        tr.ev_frame = o.frame;
        double yr = o.y / K.H;
        double ts = o.t + tm.readout * yr + o.e / 2;
        if (ts < tm.t0) continue;   // before the code started
        double ph = (ts - tm.t0) / tm.slot;
        if (!tm.clean(ph, o.e)) continue;
        if (in_lit_guard(ts)) continue;
        Decoder::add(tr, (long long)std::floor(ph), o.l, o.w, o.off);
    }
}

// ---- decoding and identities

void Engine::Impl::decode_tracks(int fi) {
    if (!clock.model.valid) return;
    for (int k : tracker.active) {
        Track &tr = tracker.tracks[k];
        if (tr.spot < 0) continue;
        if (tr.ev_last_abs == LLONG_MIN || tr.ev_last_abs == tr.attempt_abs) continue;
        tr.attempt_abs = tr.ev_last_abs;
        // An identified LED that is not lit any more (it left the lit set; its spot fades within
        // ~0.1 s) cannot be judged against candidates that exclude it: no split on that evidence.
        // (2026-11-11: right after the bootstrap the bootstrap LEDs went dark, their tracks "split"
        // to other codes and took the bootstrap's observations with them.)
        if (tr.led && !lit[tr.led - 1]) continue;
        // A hunt LED shows no sync and word[abs % 12]: the normal decoder cannot judge it; its own
        // per-slot check catches a track that jumped to another spot (two misses in the last four).
        if (tr.led && hunt[tr.led - 1]) {
            hunt_check(tr);
            if (Decoder::suspect(tr)) {
                split(k);
                n_split++;
            }
            continue;
        }
        DecodeOut d;
        bool ok = Decoder::decode(tr, litc, d, scratch);
        tr.cand = d.best;
        classify(tr, d, fi);
        if (!ok && !tr.led && !tr.assoc && !litc_hunt.ids.empty()) {
            int hb = 0;
            float hm = 0;
            if (hunt_decode(tr, hb, hm)) {
                n_hunt_ident++;
                identify(k, hb, hm);
                continue;
            }
        }
        if (tr.led) {
            Decoder::check(tr, codes[tr.led - 1]);
            if (ok && d.best != tr.led) {
                split(k);
                n_split++;
                continue;
            }
            if (ok) tr.margin = d.margin;
            continue;
        }
        if (tr.assoc) {
            Decoder::check(tr, codes[tr.assoc - 1]);
            if ((ok && d.best != tr.assoc) || Decoder::suspect(tr)) {
                strike(tr.assoc);
                tr.assoc = 0;
                tr.check_bits = 0;
            }
        }
        if (ok) {
            identify(k, d.best, d.margin);
        } else if (!tr.merged && Decoder::merged(d, fi - tr.first_frame)) {
            tr.merged = true;
            n_merged++;
            log("track %d merged: near LED %d, best %d/%d margin %.1f mixed %.2f, %d frames", k, tr.assoc, d.best,
                d.second, d.margin, d.mixed, fi - tr.first_frame);
        }
    }
}

// Ours or a steady light? Our LEDs show R, G, B in the three sync slots; a lamp, the evening sky or
// a reflection of the street light keeps one colour. Real data (2026-11-11): decoded tracks score
// sync_mean -0.16..0 (p10..p90), the steady coloured lights far below log(0.2).
void Engine::Impl::classify(Track &tr, const DecodeOut &d, int fi) {
    tr.sync_mean = d.sync_mean;
    tr.sync_w = d.sync_w;
    if (d.sync_w >= BLINK_W) {
        tr.blinks = d.sync_mean > BLINK_MIN;
        if (tr.blinks) tr.is_static = false;
        else if (d.sync_w >= STATIC_W && d.sync_mean < STATIC_MAX && fi - tr.first_frame >= 45) tr.is_static = true;
    }
}

void Engine::Impl::hunt_check(Track &tr) {
    if (tr.ev_last_abs == LLONG_MIN) return;
    const long long koff = k_offset();
    const auto &code = codes[size_t(tr.led - 1)];
    long long next = tr.checked_abs;
    for (long long a = std::max(tr.checked_abs + 1, tr.ev_last_abs - Track::EVN + 1); a < tr.ev_last_abs; a++) {
        const SlotEv &e = tr.ev[size_t(pmod(a, Track::EVN))];
        next = a;
        if (e.abs != a || e.w < 0.6f) continue;
        const float inv = 1.0f / std::max(1.0f, e.w);
        float v[3], mx = -1e9f;
        for (int c = 0; c < 3; c++) {
            v[c] = e.l[c] * inv;
            mx = std::max(mx, v[c]);
        }
        const bool miss = mx - v[code[size_t(pmod(a + koff, CODE_DATA))]] > 1.5f;
        tr.check_bits = ((tr.check_bits << 1) | (miss ? 1 : 0)) & 0xFF;
        tr.checks++;
    }
    if (next > tr.checked_abs) tr.checked_abs = next;
}

bool Engine::Impl::hunt_decode(const Track &tr, int &best, float &margin) {
    const TimingModel &tm = clock.model;
    if (!tm.valid || lit_changes.empty()) return false;
    // Only the evidence since the last lit-set change (the hunt set was what it is now).
    const long long since = (long long)std::ceil((lit_changes.back() + 0.15 - tm.t0) / tm.slot);
    const long long koff = k_offset();
    struct E {
        int pos;
        float e[3];
    };
    E ev[Track::EVN];
    int n = 0;
    bool pos_seen[CODE_DATA] = {};
    for (const SlotEv &e : tr.ev) {
        if (e.abs == LLONG_MIN || e.abs < since || e.w < 0.5f) continue;
        E &q = ev[n++];
        q.pos = pmod(e.abs + koff, CODE_DATA);
        const float inv = 1.0f / std::max(1.0f, e.w);
        for (int c = 0; c < 3; c++) q.e[c] = e.l[c] * inv;
        pos_seen[q.pos] = true;
    }
    int npos = 0;
    for (bool b : pos_seen) npos += b;
    // Our LEDs change colour; a lamp or the evening sky does not (every word has all three colours):
    // at least two colours, each the clear winner in >= 2 slots.
    {
        int per[3] = {0, 0, 0};
        for (int j = 0; j < n; j++) {
            int c = 0;
            for (int q = 1; q < 3; q++)
                if (ev[j].e[q] > ev[j].e[c]) c = q;
            float second = -1e9f;
            for (int q = 0; q < 3; q++)
                if (q != c) second = std::max(second, ev[j].e[q]);
            if (ev[j].e[c] - second > 1.0f) per[c]++;
        }
        int kinds = (per[0] >= 2) + (per[1] >= 2) + (per[2] >= 2);
        if (kinds < 2) return false;
    }
    if (tr.is_static) return false;
    if (npos < HUNT_MIN_POS) return false;
    float b1 = -1e30f, b2 = -1e30f;
    int i1 = -1;
    for (size_t k = 0; k < litc_hunt.ids.size(); k++) {
        const auto &w = litc_hunt.codes[k];
        float s = 0;
        for (int j = 0; j < n; j++) s += ev[j].e[w[size_t(ev[j].pos)]];
        if (s > b1) {
            b2 = b1;
            b1 = s;
            i1 = int(k);
        } else if (s > b2) {
            b2 = s;
        }
    }
    if (i1 < 0) return false;
    // The normal lit LEDs compete too (sync + word, abs % 15): a fresh track of an anchor must not
    // pass for a hunt LED.
    for (size_t k = 0; k < litc.ids.size(); k++) {
        const auto &w = litc.codes[k];
        float s = 0;
        for (const SlotEv &e : tr.ev) {
            if (e.abs == LLONG_MIN || e.abs < since || e.w < 0.5f) continue;
            const int pos = pmod(e.abs, CODE_PERIOD);
            const int c = pos < CODE_SYNC ? pos : w[size_t(pos - CODE_SYNC)];
            s += e.l[c] / std::max(1.0f, e.w);
        }
        if (s > b2) b2 = s;
        if (s >= b1) return false;
    }
    margin = b1 - b2;
    if (margin < HUNT_MARGIN || b1 / n < HUNT_FIT) return false;
    best = litc_hunt.ids[size_t(i1)];
    return true;
}

void Engine::Impl::identify(int ti, int led, float margin) {
    Track &tr = tracker.tracks[ti];
    int other = led_track[led];
    if (other >= 0 && other != ti) {
        Track &o = tracker.tracks[other];
        if (o.alive && o.led == led && tr.last_frame - o.last_frame <= 3) {
            n_conflict++;
            // Real recordings (2026-11-11): 93 % of these are a second, dimmer spot of the same LED
            // ~9 px away (needles, split glow). The established track keeps the identity and its
            // observations; the newcomer stays anonymous.
            if (o.margin >= margin || std::hypot(tr.x - o.x, tr.y - o.y) < DUP_PX) return;
            unidentify(other, true);
        }
    }
    if (tr.assoc && tr.assoc != led) strike(tr.assoc);
    tr.assoc = 0;
    tr.led = led;
    tr.margin = margin;
    tr.merged = false;
    tr.check_bits = 0;
    tr.checks = 0;
    tr.checked_abs = tr.ev_last_abs - 1;
    led_track[led] = ti;
    n_ident++;
    Landmark &l = lms[led - 1];
    if (l.status == LedStatus::Unknown) l.status = LedStatus::Seen;
    if (map_ready && last_valid_frame >= 0 && t_last - t_last_valid < 0.3) {
        const Vec2 xn = K.normalized(tr.x, tr.y);
        l.ray_C = pose.centre();
        l.ray_d = (pose.R.transpose() * Vec3(xn.x(), xn.y(), 1.0)).normalized();
        l.has_ray = true;
    }
    attach_track(tr, led);
}

void Engine::Impl::unidentify(int ti, bool remove_obs) {
    Track &tr = tracker.tracks[ti];
    int led = tr.led;
    if (!led) return;
    if (remove_obs) remove_track_obs(tr.id, led, 0);
    if (led_track[led] == ti) led_track[led] = -1;
    tr.led = 0;
    tr.margin = 0;
}

void Engine::Impl::split(int ti) {
    Track &tr = tracker.tracks[ti];
    int old = tr.led;
    // The window that made the new winner covers up to two cycles: drop what this track gave the
    // old LED in that time, and start the track afresh.
    remove_track_obs(tr.id, old, frame_idx - 2 * CODE_PERIOD * 3);
    if (led_track[old] == ti) led_track[old] = -1;
    tr.id = tracker.next_id++;
    tr.led = 0;
    tr.margin = 0;
    tr.cand = 0;
    tr.merged = false;
    tr.assoc = 0;
    tr.check_bits = 0;
    tr.checks = 0;
    for (SlotEv &e : tr.ev) e = SlotEv();
    tr.ev_last_abs = LLONG_MIN;
    tr.attempt_abs = LLONG_MIN;
    tr.checked_abs = LLONG_MIN;
    tr.valid_from = tr.n_ob;
    tr.first_frame = frame_idx;
    tr.sync_mean = tr.sync_w = 0;
    tr.blinks = tr.is_static = false;
}

void Engine::Impl::attach_track(const Track &tr, int led) {
    for (int k = std::max(tr.ob_first(), tr.valid_from); k < tr.n_ob; k++) {
        const Track::Ob &o = tr.ob(k);
        const FrameRec &f = fring[o.frame % FRING];
        if (f.frame != o.frame || f.kf < 0) continue;
        add_obs(f.kf, led, o.x, o.y, tr.id, 0, blob_sigma10(o.r, o.peak));
    }
}

bool Engine::Impl::add_obs(int kf, int led, float x, float y, int track, uint8_t src, uint8_t sig10) {
    auto &v = kfs[kf].obs;
    auto it = std::lower_bound(v.begin(), v.end(), led, [](const KeyObs &a, int b) { return a.led < b; });
    if (it != v.end() && it->led == led) {
        if (it->src == 1 && src == 0) {
            *it = {led, x, y, track, src, sig10};
            mark_dirty(led);
            return true;
        }
        return false;
    }
    v.insert(it, {led, x, y, track, src, sig10});
    lms[led - 1].views.push_back(kf);
    mark_dirty(led);
    return true;
}

void Engine::Impl::remove_track_obs(int track_id, int led, int from_frame) {
    Landmark &l = lms[led - 1];
    size_t w = 0;
    bool changed = false;
    for (size_t i = 0; i < l.views.size(); i++) {
        int kf = l.views[i];
        Keyframe &K = kfs[kf];
        bool drop = false;
        if (K.frame >= from_frame) {
            auto it = std::lower_bound(K.obs.begin(), K.obs.end(), led,
                                       [](const KeyObs &a, int b) { return a.led < b; });
            if (it != K.obs.end() && it->led == led && it->track == track_id) {
                K.obs.erase(it);
                drop = true;
            }
        }
        if (drop) changed = true;
        else l.views[w++] = kf;
    }
    l.views.resize(w);
    if (changed) {
        l.tri_views = 0;
        mark_dirty(led);
    }
}

void Engine::Impl::unplace(int led, const char *why) {
    Landmark &l = lms[led - 1];
    l.status = LedStatus::Seen;
    l.has_pos = false;
    l.tri_views = 0;
    l.strikes = 0;
    l.version++;
    l.sigma = l.err = l.angle = 0;
    log("LED %d unplaced: %s (%zu views)", led, why, l.views.size());
}

void Engine::Impl::strike(int led) {
    Landmark &l = lms[led - 1];
    if (++l.strikes >= 3) demote(led);
}

void Engine::Impl::demote(int led) {
    Landmark &l = lms[led - 1];
    n_demote++;
    // Drop the views that came from projection (they followed the wrong position).
    size_t w = 0;
    for (size_t i = 0; i < l.views.size(); i++) {
        Keyframe &K = kfs[l.views[i]];
        auto it = std::lower_bound(K.obs.begin(), K.obs.end(), led, [](const KeyObs &a, int b) { return a.led < b; });
        if (it != K.obs.end() && it->led == led && it->src == 1) {
            K.obs.erase(it);
            continue;
        }
        l.views[w++] = l.views[i];
    }
    l.views.resize(w);
    l.status = LedStatus::Seen;
    l.has_pos = false;
    l.strikes = 0;
    l.tri_views = 0;
    l.version++;
    mark_dirty(led);
    log("demoted LED %d (%zu views left)", led, l.views.size());
}

// ---- pose

// Does spot j (row y, this frame) show the colour LED `id` shows now? 1 yes, 0 no, -1 cannot tell
// (no clock, a slot edge, or not clearly coloured).
int Engine::Impl::spot_symbol(double t, float y, int id, int j) const {
    const TimingModel &tm = clock.model;
    if (!tm.valid || j < 0 || j >= int(col.size()) || col[size_t(j)].cls < 0) return -1;
    const double ph = tm.phase(t, y / K.H, last_exposure);
    if (!tm.clean(ph, last_exposure)) return -1;
    const long long a = (long long)std::floor(ph);
    int want;
    if (hunt[size_t(id - 1)]) want = codes[size_t(id - 1)][size_t(pmod(a + k_offset(), CODE_DATA))];
    else {
        const int pos = pmod(a, CODE_PERIOD);
        want = pos < CODE_SYNC ? pos : codes[size_t(id - 1)][size_t(pos - CODE_SYNC)];
    }
    return col[size_t(j)].cls == want ? 1 : 0;
}

// The translation for a known rotation from colour-verified track/LED pairs (2-point RANSAC).
bool Engine::Impl::acquire_pose(double t, const Mat3 &R, const Spot *spots, int n, std::vector<PoseCorr> &out) {
    (void)t;
    (void)n;
    const TimingModel &tm = clock.model;
    if (!tm.valid) return false;
    // Lit mapped LEDs (their code is known).
    std::vector<int> lit_done;
    for (int id : litc.ids)
        if (lms[size_t(id - 1)].has_pos &&
            (lms[size_t(id - 1)].status == LedStatus::Mapped || lms[size_t(id - 1)].status == LedStatus::Approx))
            lit_done.push_back(id);
    if (lit_done.size() < 4) return false;
    struct Pair {
        int k, led;
        Vec3 u;   // bearing, camera frame
    };
    std::vector<Pair> pairs;
    for (int k : tracker.active) {
        const Track &tr = tracker.tracks[size_t(k)];
        if (tr.spot < 0) continue;
        // The track's last slots with a clear colour.
        long long ab[8];
        int cl[8], m = 0;
        for (const SlotEv &e : tr.ev) {
            if (e.abs == LLONG_MIN || e.abs < tr.ev_last_abs - 7 || e.w < 0.5f || m >= 8) continue;
            int c = 0;
            for (int q = 1; q < 3; q++)
                if (e.l[q] > e.l[c]) c = q;
            ab[m] = e.abs;
            cl[m++] = c;
        }
        if (m < ACQ_SLOTS) continue;
        int found = 0;
        std::vector<int> cands;
        for (int id : lit_done) {
            bool good = true;
            for (int q = 0; q < m && good; q++) {
                const int pos = pmod(ab[q], CODE_PERIOD);
                const int want = pos < CODE_SYNC ? pos : codes[size_t(id - 1)][size_t(pos - CODE_SYNC)];
                good = cl[q] == want;
            }
            if (good) {
                cands.push_back(id);
                if (++found > 4) break;
            }
        }
        if (found == 0 || found > 4) continue;
        const Vec2 xn = K.normalized(tr.x, tr.y);
        const Vec3 u = Vec3(xn.x(), xn.y(), 1.0).normalized();
        for (int id : cands) pairs.push_back({k, id, u});
    }
    if (pairs.size() < size_t(ACQ_MIN)) return false;
    auto skew = [](const Vec3 &v) {
        Mat3 m;
        m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
        return m;
    };
    int best_n = 0;
    Vec3 best_t = Vec3::Zero();
    const int np = int(pairs.size());
    for (int it = 0; it < 300; it++) {
        const int a = rng.below(np), b = rng.below(np);
        if (pairs[size_t(a)].k == pairs[size_t(b)].k || pairs[size_t(a)].led == pairs[size_t(b)].led) continue;
        Mat3 A = Mat3::Zero();
        Vec3 rhs = Vec3::Zero();
        for (int q : {a, b}) {
            const Mat3 S = skew(pairs[size_t(q)].u);
            const Vec3 RX = R * lms[size_t(pairs[size_t(q)].led - 1)].X;
            A += S.transpose() * S;
            rhs += -S.transpose() * S * RX;
        }
        const Vec3 tt = A.ldlt().solve(rhs);
        if (!tt.allFinite()) continue;
        int cnt = 0;
        std::vector<char> seen_k(tracker.tracks.size(), 0);
        for (const Pair &p : pairs) {
            if (seen_k[size_t(p.k)]) continue;
            const Vec3 Y = R * lms[size_t(p.led - 1)].X + tt;
            Vec2 px;
            if (Y.z() <= 0 || !K.project(Y, px)) continue;
            const Track &tr = tracker.tracks[size_t(p.k)];
            if (std::hypot(px.x() - tr.x, px.y() - tr.y) < ACQ_PX) {
                cnt++;
                seen_k[size_t(p.k)] = 1;
            }
        }
        if (cnt > best_n) {
            best_n = cnt;
            best_t = tt;
        }
    }
    if (best_n < ACQ_MIN) return false;
    out.clear();
    std::vector<char> seen_k(tracker.tracks.size(), 0), seen_l(size_t(N) + 1, 0);
    for (const Pair &p : pairs) {
        if (seen_k[size_t(p.k)] || seen_l[size_t(p.led)]) continue;
        const Vec3 Y = R * lms[size_t(p.led - 1)].X + best_t;
        Vec2 px;
        const Track &tr = tracker.tracks[size_t(p.k)];
        if (Y.z() <= 0 || !K.project(Y, px) || std::hypot(px.x() - tr.x, px.y() - tr.y) >= ACQ_PX) continue;
        seen_k[size_t(p.k)] = seen_l[size_t(p.led)] = 1;
        out.push_back({lms[size_t(p.led - 1)].X, Vec2(tr.x, tr.y), K.normalized(tr.x, tr.y), p.led, p.k, true});
    }
    (void)spots;
    acq_t = best_t;
    return int(out.size()) >= ACQ_MIN;
}

void Engine::Impl::track_pose(int fi, double t, bool hasS, const Mat3 &S, const Spot *spots, int n) {
    Pose pred;
    bool have_pred = false;
    double gate = 6.0;
    const double since = t - t_last_valid;
    dead_reckoned = false;
    if (last_valid_frame >= 0 && since <= DR_S) {
        // Rotation from the sensor; the centre keeps the last velocity for a moment, then stays put.
        pred = pose;
        if (hasS && S_last_valid_ok) pred.R = (S.transpose() * S_last_valid) * pose.R;
        Vec3 C = pose.centre() + vel * std::min(since, 0.3);
        pred.t = -pred.R * C;
        have_pred = true;
        gate = fi - last_valid_frame <= 1 ? 6.0 : since <= 0.3 ? 10.0 : 25.0;
    }
    const bool verify = have_pred && since > 0.3;   // dead reckoning: projection matches must show the right colour
    corr.clear();
    spot_pts.resize(n);
    for (int i = 0; i < n; i++) spot_pts[i] = {spots[i].x, spots[i].y};
    std::vector<char> used(n, 0), in_corr(N + 1, 0);
    for (int k : tracker.active) {
        Track &tr = tracker.tracks[k];
        tr.pose_led = 0;
        if (tr.spot < 0 || !tr.led) continue;
        const Landmark &l = lms[tr.led - 1];
        if (!is_done(l) || Decoder::suspect(tr) || in_corr[tr.led]) continue;
        corr.push_back({l.X, Vec2(tr.x, tr.y), K.normalized(tr.x, tr.y), tr.led, k, true});
        used[tr.spot] = 1;
        in_corr[tr.led] = 1;
    }
    if (have_pred && n) {
        spot_grid.build(spot_pts);
        for (int id : litc.ids) {
            const Landmark &l = lms[id - 1];
            if (!is_done(l) || in_corr[id]) continue;
            Vec2 p;
            if (!K.project(pred.to_cam(l.X), p)) continue;
            if (p.x() < -10 || p.y() < -10 || p.x() > K.W + 10 || p.y() > K.H + 10) continue;
            double d1, d2;
            int j1, j2;
            spot_grid.nearest2(p.x(), p.y(), gate * 3, d1, j1, d2, j2);
            if (j1 < 0 || d1 >= gate || d2 <= 1.8 * d1 + 1.5 || used[j1]) continue;
            int k = spot_track[j1];
            const Track &tr = tracker.tracks[k];
            if (tr.led && tr.led != id) continue;
            const int sym = spot_symbol(t, spots[j1].y, id, j1);
            if (sym == 0 || (verify && sym < 0)) continue;   // wrong colour now / unverifiable while dead reckoning
            corr.push_back({l.X, Vec2(spots[j1].x, spots[j1].y), K.normalized(spots[j1].x, spots[j1].y), id, k, false});
            used[j1] = 1;
            in_corr[id] = 1;
        }
    }
    std::vector<Mat3> seeds;
    if (hasS) {
        if (S_last_valid_ok && last_valid_frame >= 0) seeds.push_back((S.transpose() * S_last_valid) * pose.R);
        int c = 0;
        for (int k = int(kfs.size()) - 1; k >= 0 && c < 3; k--)
            if (kfs[k].hasS) {
                seeds.push_back((S.transpose() * kfs[k].S) * kfs[k].pose.R);
                c++;
            }
    }
    PoseOut po;
    bool ok = estimate_pose(K, corr, have_pred ? &pred : nullptr, seeds, rng, po, 6);
    int code_in = 0;
    if (ok)
        for (size_t i = 0; i < corr.size(); i++) code_in += po.inlier[i] && corr[i].by_code;
    if (ok && !have_pred && code_in < 6) ok = false;
    if (!ok && map_ready && hasS && S_last_valid_ok && last_valid_frame >= 0 && since <= ACQ_S) {
        // Pose by verification: the rotation from the sensor, the translation from colour-verified
        // matches of the lit mapped LEDs (each track's last slots show that LED's code).
        Mat3 Rp = (S.transpose() * S_last_valid) * pose.R;
        if (acquire_pose(t, Rp, spots, n, corr)) {
            Pose seed;
            seed.R = Rp;
            seed.t = acq_t;
            ok = estimate_pose(K, corr, &seed, seeds, rng, po, ACQ_MIN) && po.inliers >= DR_MIN_INLIERS;
            if (ok) n_acquired++;
        }
    }
    // Dead reckoning (no pose for > 0.3 s) is only left with a well-supported pose.
    if (ok && verify && po.inliers < DR_MIN_INLIERS) ok = false;
    pose_corr = int(corr.size());
    if (!ok) {
        pose_valid = false;
        pose_inliers = 0;
        if (have_pred) {
            dead_reckoned = true;
            dr_pose = pred;
        }
        return;
    }
    Vec3 C = po.pose.centre();
    if (last_valid_frame >= 0 && t - t_last_valid < 0.3 && t > t_last_valid) {
        Vec3 v = (C - pose.centre()) / (t - t_last_valid);
        vel = 0.7 * vel + 0.3 * v;
    } else {
        vel.setZero();
    }
    pose = po.pose;
    pose_valid = true;
    last_valid_frame = fi;
    t_last_valid = t;
    S_last_valid = S;
    S_last_valid_ok = hasS;
    pose_inliers = po.inliers;
    pose_err = po.med_err;
    for (size_t i = 0; i < corr.size(); i++) {
        Track &tr = tracker.tracks[corr[i].track];
        if (po.inlier[i]) {
            tr.pose_led = corr[i].led;
            if (!corr[i].by_code) {
                if (tr.assoc != corr[i].led) {
                    tr.assoc = corr[i].led;
                    tr.check_bits = 0;
                    tr.checked_abs = tr.ev_last_abs;
                }
                tr.assoc_frames++;
            }
        } else if (!corr[i].by_code && tr.assoc == corr[i].led) {
            tr.assoc = 0;
        }
    }
}

// ---- keyframes and triangulation

void Engine::Impl::maybe_keyframe(int fi, double t, bool hasS, const Mat3 &S) {
    const int stride = kfs.size() < 1000 ? 6 : kfs.size() < 1400 ? 12 : 30;
    if (fi - last_kf_frame < stride) return;
    std::vector<KeyObs> obs;
    int fresh = 0;
    for (int k : tracker.active) {
        const Track &tr = tracker.tracks[k];
        if (tr.spot < 0) continue;
        const uint8_t g = blob_sigma10(tr.r, tr.ob(tr.n_ob - 1).peak);
        if (tr.led && hunt[size_t(tr.led - 1)] && spot_symbol(t, tr.y, tr.led, tr.spot) != 1) continue;   // hunt: verified frames only
        if (tr.led && !Decoder::suspect(tr)) obs.push_back({tr.led, tr.x, tr.y, tr.id, 0, g});
        else if (!tr.led && tr.pose_led) obs.push_back({tr.pose_led, tr.x, tr.y, tr.id, 1, g});
        else continue;
        fresh += !is_done(lms[obs.back().led - 1]);
    }
    if (obs.size() < (close_now ? 6u : 10u)) return;
    if (kfs.size() >= 1500 && fresh < 3) return;
    std::sort(obs.begin(), obs.end(), [](const KeyObs &a, const KeyObs &b) {
        return a.led != b.led ? a.led < b.led : a.src < b.src;
    });
    size_t w = 0;
    for (size_t i = 0; i < obs.size(); i++)
        if (w == 0 || obs[i].led != obs[w - 1].led) obs[w++] = obs[i];
    obs.resize(w);
    Keyframe kf;
    kf.frame = fi;
    kf.t = t;
    kf.pose = pose;
    kf.hasS = hasS;
    kf.S = S;
    kf.obs = std::move(obs);
    const int idx = int(kfs.size());
    kfs.push_back(std::move(kf));
    fr(fi).kf = idx;
    last_kf_frame = fi;
    for (const KeyObs &o : kfs[idx].obs) {
        lms[o.led - 1].views.push_back(idx);
        mark_dirty(o.led);
    }
}

void Engine::Impl::mark_dirty(int led) {
    Landmark &l = lms[led - 1];
    if (l.dirty) return;
    l.dirty = true;
    dirty.push_back(led);
}

void Engine::Impl::note_done(int led, double t) {
    lms[led - 1].t_done = t;
    if (planner.phase == Phase::Stubborn) hunt_found_times.push_back(t);
    done_times.push_back(t);
    while (!done_times.empty() && done_times.front() < t - 60) done_times.pop_front();
}

void Engine::Impl::triangulate_dirty(int budget) {
    int done = 0;
    size_t w = 0;
    for (size_t k = 0; k < dirty.size(); k++) {
        int led = dirty[k];
        Landmark &l = lms[led - 1];
        if (done >= budget) {
            dirty[w++] = led;
            continue;
        }
        l.dirty = false;
        const int nv = int(l.views.size());
        if (is_done(l) && nv < 3) {
            // Observations were taken away (a split, a conflict, outliers): nothing left to stand on.
            unplace(led, "too few views left");
            continue;
        }
        if (nv < 2) continue;
        if (is_done(l) && nv < l.tri_views + std::max(3, l.tri_views / 2)) continue;
        if (!is_done(l) && l.has_pos && nv < l.tri_views + 1) continue;
        triangulate_one(led);
        done++;
    }
    dirty.resize(w);
}

bool Engine::Impl::triangulate_one(int led) {
    Landmark &l = lms[led - 1];
    std::vector<Pose> cams;
    std::vector<Vec2> xy;
    std::vector<uint8_t> sig10;
    cams.reserve(l.views.size());
    xy.reserve(l.views.size());
    for (int kf : l.views) {
        const Keyframe &K_ = kfs[kf];
        auto it = std::lower_bound(K_.obs.begin(), K_.obs.end(), led, [](const KeyObs &a, int b) { return a.led < b; });
        if (it == K_.obs.end() || it->led != led) continue;
        cams.push_back(K_.pose);
        xy.push_back(Vec2(it->x, it->y));
        sig10.push_back(it->sig10);
    }
    l.tri_views = int(l.views.size());
    TriOut o;
    if (!triangulate_led(K, cams, xy, planner.phase == Phase::Stubborn, o)) return false;
    // Seen as diffuse blobs (median width over its views): glow, the position is where the light
    // leaves the foliage, not the LED.
    if (o.status == LedStatus::Mapped) {
        std::vector<double> w;
        for (size_t i = 0; i < sig10.size(); i++)
            if (o.inlier[i] && sig10[i]) w.push_back(sig10[i] * 0.1);
        if (w.size() >= 3) {
            std::nth_element(w.begin(), w.begin() + w.size() / 2, w.end());
            if (w[w.size() / 2] > 4.0) o.status = LedStatus::Approx;
        }
    }
    const bool was_done = is_done(l);
    const int r_old = l.has_pos ? rank(l.status) : 0, r_new = rank(o.status);
    if (r_new < r_old) return false;   // keep the better estimate
    if ((o.status == LedStatus::Mapped || o.status == LedStatus::Approx) && gap_map > 0) {
        // On top of another well-placed LED *and* off its own wire: this is that other LED's light
        // (a glow exit, a reflection, a merged blob) that decoded as this one. Two LEDs that really
        // touch (crossing wires) are fine: then the position agrees with this LED's own neighbours.
        const double close = 0.12 * gap_map;
        bool on_top = false;
        for (int j = 1; j <= N && !on_top; j++) {
            const Landmark &q = lms[j - 1];
            if (j == led || !is_done(q) || !q.has_pos || q.views.size() < 5) continue;
            on_top = (q.X - o.X).norm() < close;
        }
        if (on_top) {
            int placed = 0, support = 0;
            for (int d = -2; d <= 2; d++) {
                int j = led + d;
                if (!d || !strands.same_column(led, j)) continue;
                const Landmark &q = lms[j - 1];
                if (!is_done(q) || !q.has_pos) continue;
                placed++;
                support += (q.X - o.X).norm() <= 2.5 * gap_map * std::abs(d);
            }
            if (placed > 0 && support == 0) {
                drop_landmark_locked(led, "on top of another LED, off its own wire");
                return false;
            }
        }
    }
    l.X = o.X;
    l.has_pos = true;
    l.version++;
    l.sigma = o.sigma;
    l.err = o.med_err;
    l.angle = o.angle;
    if (o.status == LedStatus::Mapped || o.status == LedStatus::Approx) l.status = o.status;
    else if (!was_done && l.status != LedStatus::Glimpse) l.status = LedStatus::Seen;
    if (!was_done && is_done(l)) note_done(led, t_last);
    return true;
}

// ---- glimpses

void Engine::Impl::glimpse_accumulate(int fi, double t) {
    if (gap_map <= 0 || !clock.model.valid) return;
    const Vec3 C = pose.centre();
    const Mat3 Rt = pose.R.transpose();
    for (int k : tracker.active) {
        Track &tr = tracker.tracks[k];
        if (tr.spot < 0 || tr.led || tr.assoc || tr.pose_led || tr.is_static) continue;
        Vec2 xn = K.normalized(tr.x, tr.y);
        tr.g_C += C;
        tr.g_d += (Rt * Vec3(xn.x(), xn.y(), 1.0)).normalized();
        tr.g_t = t;
        tr.g_n++;
        if (tr.g_n >= 30) glimpse_flush(tr);
    }
    (void)fi;
}

void Engine::Impl::glimpse_flush(Track &tr) {
    const int n = tr.g_n;
    const Vec3 gC = tr.g_C, gd = tr.g_d;
    const double gt = tr.g_t;
    tr.g_n = 0;
    tr.g_C = tr.g_d = Vec3::Zero();
    const long long from = tr.g_flushed_abs;
    tr.g_flushed_abs = tr.ev_last_abs;
    if (n < 3 || gap_map <= 0 || tr.led || tr.n_ob <= 0) return;
    if (tr.wsum < 0.4 * tr.n_ob) return;   // greyish: no colour to pool
    std::vector<std::pair<long long, std::array<float, 4>>> ev;
    for (const SlotEv &e : tr.ev)
        if (e.abs != LLONG_MIN && e.abs > from && e.abs <= tr.ev_last_abs && e.w > 0)
            ev.push_back({e.abs, {e.l[0], e.l[1], e.l[2], e.w}});
    if (ev.empty()) return;
    GlimpseRay r;
    r.C = gC / n;
    r.d = gd.normalized();
    r.t = gt;
    // A new point only near the tree: within two spacings of a placed LED (the deep ones hang between
    // placed ones on their wires; a crossing of two rays out in the air is a coincidence).
    const double reach2 = 4.0 * gap_map * gap_map;
    auto inside = [&](const Vec3 &X) {
        for (const Landmark &l : lms)
            if (l.has_pos && (l.status == LedStatus::Mapped || l.status == LedStatus::Approx) && (l.X - X).squaredNorm() < reach2)
                return true;
        return false;
    };
    const int pi = glimpses.add(r, ev, GlimpsePool::TOL * gap_map, inside);
    if (pi < 0) return;
    GlimpsePoint &p = glimpses.pts[size_t(pi)];
    if (p.led || !p.has_x || !p.dirty) return;
    p.dirty = false;
    GlimpseDecode d;
    if (glimpses.decode(p, codes, lith, clock.model.t0, clock.model.slot, d, gscratch)) glimpse_found(p, d);
}

void Engine::Impl::glimpse_found(GlimpsePoint &p, const GlimpseDecode &d) {
    p.led = d.best;
    p.margin = d.margin;
    glimpses.n_decoded++;
    Landmark &l = lms[d.best - 1];
    if (is_done(l)) return;   // a glimpse of a placed LED (glow exit, reflection): nothing new
    // Unconfirmed, so only when it is clear-cut and consistent with its wire. On the 2026-11-11
    // recording, glimpse points decoded as LEDs that were placed anyway sat > 1 spacing from them in
    // 21 % of the cases; margin >= 12 and the wire check bring that to 6 %.
    if (d.margin < GLIMPSE_MARGIN) return;
    int placed = 0, near = 0;
    for (int dd = -2; dd <= 2; dd++) {
        const int j = d.best + dd;
        if (!dd || !strands.same_column(d.best, j)) continue;
        const Landmark &q = lms[j - 1];
        if (!is_done(q) || !q.has_pos) continue;
        placed++;
        near += (q.X - p.X).norm() <= 2.5 * std::abs(dd) * gap_map;
    }
    if (placed && !near) return;
    if (l.status == LedStatus::Glimpse) {
        l.X = p.X;
        l.version++;
        return;
    }
    l.status = LedStatus::Glimpse;
    l.X = p.X;
    l.has_pos = true;
    l.version++;
    l.sigma = float(GlimpsePool::TOL * gap_map);
    n_glimpse++;
    log("glimpse: LED %d from %zu rays, margin %.1f over %d positions (%d candidates)", d.best, p.rays.size(), d.margin,
        d.positions, d.candidates);
}

// ---- walk

void Engine::Impl::walk_bookkeeping(double t) {
    if (!pose_valid || last_valid_frame != frame_idx) return;
    Vec3 C = pose.centre();
    centres.push_back({t, C});
    while (centres.size() > 2 && centres.front().first < t - 6.0) centres.pop_front();
    if (frame_idx % 15 == 0) {
        trail.push_back(C);
        if (trail.size() > 600) trail.erase(trail.begin());
    }
    if (!tf.valid) return;
    Vec3 Ct = tf.to_tree(C);
    double a = std::atan2(Ct.y(), Ct.x()) / DEG;
    if (a < 0) a += 360;
    az_now = float(a);
    if (az_prev >= 0) {
        const double d = std::abs(std::remainder(a - az_prev, 360.0));
        if (d < 20) walked_deg += d;
    }
    az_prev = a;
    int b = int(a / 10) % 36;
    if (!az_bins[b]) {
        az_bins[b] = 1;
        t_cover_grew = t;
        int c = 0;
        for (char v : az_bins) c += v;
        cover_deg = float(10 * c);
    }
}

}  // namespace live
