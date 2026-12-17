// The worker side of the engine: timing fit, colour refit, bootstrap, bundle adjustment, tree
// frame, planner, advisor, interpolation. Each task copies its inputs under Impl::m, computes
// without the lock, and swaps the result in under the lock.
#include <map>

#include "engine_impl.hpp"

namespace live {

namespace {
inline bool is_done(const Landmark &l) { return l.status == LedStatus::Mapped || l.status == LedStatus::Approx; }
}  // namespace

// ---- timing and colour

void Engine::Impl::task_timing(double now) {
    SlotClock::Job job;
    double slot_nom;
    {
        WorkerLock g(*this);
        if (!clock.prepare(now, job)) return;
        slot_nom = clock.nominal_slot();
    }
    SlotClock::run(job, slot_nom);
    WorkerLock g(*this);
    bool was = clock.model.valid;
    if (!job.coarse && job.in.valid)
        log("timing window: readout %.1f ms (sd %.1f), edge sd %.2f ms, score %.3f, n %d", job.out.readout * 1000,
            std::sqrt(job.cov[2]) * 1000, std::sqrt(job.cov[0]) * 1000, job.out.score, job.n);
    clock.apply(job);
    if (!job.coarse && job.in.valid)
        log("  -> res %+.2f ms, model readout %.1f ms, drift %.1f ppm, steps %d", clock.last_res * 1000,
            clock.model.readout * 1000, clock.drift_ppm(), clock.steps());
    if (!was && clock.model.valid)
        log("timing locked: t0 %.4f readout %.1f ms score %.2f (%zu samples)", clock.model.t0 - t_start,
            clock.model.readout * 1000, clock.model.score, job.S.size());
    else if (!clock.model.valid && job.coarse)
        log("timing: no lock yet (score %.2f, %d sync samples)", job.out.score, job.n);
}

void Engine::Impl::task_colour(double) {
    std::array<std::vector<std::array<float, 2>>, 3> xs;
    std::vector<std::array<float, 2>> grey;
    ColourClassifier cc;
    {
        WorkerLock g(*this);
        if (!clock.model.valid) return;
        for (int c = 0; c < 3; c++) xs[c].assign(csamp[c].begin(), csamp[c].end());
        grey.assign(gsamp.begin(), gsamp.end());
        cc = colour;
    }
    int up = cc.refit(xs, grey);
    if (!up) return;
    WorkerLock g(*this);
    colour = cc;
    log("colour refit (%d): %s", up, colour.describe().c_str());
}

// ---- bootstrap: five-point start from decoded tracks, then the frames in between

void Engine::Impl::task_bootstrap(double) {
    std::vector<BootTrack> bt;
    std::vector<int> bt_track;
    std::vector<FrameRec> frames;
    int f_now;
    Intrinsics Kc;
    {
        WorkerLock g(*this);
        if (map_ready || !clock.model.valid || frame_idx < 60) return;
        f_now = frame_idx;
        Kc = K;
        for (int k : tracker.active) {
            const Track &tr = tracker.tracks[k];
            if (!tr.led || Decoder::suspect(tr)) continue;
            BootTrack b;
            b.led = tr.led;
            for (int i = std::max(tr.ob_first(), tr.valid_from); i < tr.n_ob; i++)
                b.obs.push_back({tr.ob(i).frame, Vec2(tr.ob(i).x, tr.ob(i).y)});
            if (b.obs.size() < 10) continue;
            bt.push_back(std::move(b));
            bt_track.push_back(tr.id);
        }
        if (bt.size() < 30) return;
        for (int f = std::max(0, f_now - FRING + 1); f <= f_now; f++)
            if (fr(f).frame == f) frames.push_back(fr(f));
    }
    auto frame_rec = [&](int f) -> const FrameRec * {
        for (const FrameRec &r : frames)
            if (r.frame == f) return &r;
        return nullptr;
    };
    const FrameRec *now_rec = frame_rec(f_now);
    if (!now_rec) return;
    std::vector<int> backs;
    for (double back : {2.0, 2.5, 3.0, 3.5}) {
        int best = -1;
        double bd = 1e9;
        for (const FrameRec &r : frames) {
            double d = std::abs(r.t - (now_rec->t - back));
            if (d < bd) { bd = d; best = r.frame; }
        }
        if (best >= 0 && bd < 0.2 && std::find(backs.begin(), backs.end(), best) == backs.end()) backs.push_back(best);
    }
    Rng r2(uint64_t(f_now) * 7919 + 13);
    BootOut bo;
    if (!two_view_init(Kc, bt, f_now, backs, r2, bo)) return;

    // Register every 6th frame from fa to now against the start points.
    std::map<int, Vec3> P;
    for (size_t i = 0; i < bo.leds.size(); i++) P[bo.leds[i]] = bo.X[i];
    struct Key {
        int frame;
        Pose pose;
        std::vector<KeyObs> obs;
    };
    std::vector<Key> keys;
    const FrameRec *ra = frame_rec(bo.fa);
    std::vector<int> fl;
    for (int f = bo.fa; f <= f_now; f += 6) fl.push_back(f);
    if (fl.back() != f_now) fl.push_back(f_now);
    for (int f : fl) {
        std::vector<KeyObs> obs;
        std::vector<PoseCorr> cr;
        for (size_t i = 0; i < bt.size(); i++)
            for (auto &o : bt[i].obs)
                if (o.first == f) {
                    obs.push_back({bt[i].led, float(o.second.x()), float(o.second.y()), bt_track[i], 0, 0});
                    auto it = P.find(bt[i].led);
                    if (it != P.end())
                        cr.push_back({it->second, o.second, Kc.normalized(o.second.x(), o.second.y()), bt[i].led, int(i), true});
                }
        if (obs.size() < 10) continue;
        Pose pz;
        if (f == bo.fa) pz = bo.pa;
        else if (f == bo.fb) pz = bo.pb;
        else {
            std::vector<Mat3> seeds;
            const FrameRec *rf = frame_rec(f);
            if (ra && rf && ra->hasS && rf->hasS) seeds.push_back(rf->S.transpose() * ra->S);
            seeds.push_back(Mat3::Identity());
            seeds.push_back(bo.pb.R);
            PoseOut po;
            if (!estimate_pose(Kc, cr, nullptr, seeds, r2, po, 12)) continue;
            pz = po.pose;
        }
        std::sort(obs.begin(), obs.end(), [](const KeyObs &a, const KeyObs &b) { return a.led < b.led; });
        obs.erase(std::unique(obs.begin(), obs.end(), [](const KeyObs &a, const KeyObs &b) { return a.led == b.led; }),
                  obs.end());
        keys.push_back({f, pz, std::move(obs)});
    }
    if (keys.size() < 3) return;
    // Triangulate every LED seen twice, bundle adjust, triangulate again for the statuses.
    std::map<int, std::vector<std::pair<int, Vec2>>> views;
    for (size_t k = 0; k < keys.size(); k++)
        for (const KeyObs &o : keys[k].obs) views[o.led].push_back({int(k), Vec2(o.x, o.y)});
    BAProblem p;
    p.K = Kc;
    p.max_iter = 20;
    for (const Key &k : keys) {
        p.cams.push_back(k.pose);
        p.cam_fixed.push_back(&k == &keys.front());
    }
    std::vector<int> pled;
    for (auto &kv : views) {
        if (kv.second.size() < 2) continue;
        std::vector<Pose> cams;
        std::vector<Vec2> xy;
        for (auto &v : kv.second) {
            cams.push_back(keys[v.first].pose);
            xy.push_back(v.second);
        }
        TriOut o;
        if (!triangulate_led(Kc, cams, xy, false, o)) continue;
        const int q = int(p.pts.size());
        p.pts.push_back(o.X);
        pled.push_back(kv.first);
        for (size_t i = 0; i < kv.second.size(); i++)
            if (o.inlier[i]) p.obs.push_back({kv.second[i].first, q, kv.second[i].second, 1.0f});
    }
    if (p.pts.size() < 20) return;
    // Fix the scale: the second camera's distance stays 1 (fix both start cameras' centres would
    // over-constrain; the first is fixed, LM damping keeps the rest).
    BAResult res;
    bundle_adjust(p, res);
    WorkerLock g(*this);
    if (map_ready) return;
    std::vector<int> kidx;
    for (size_t k = 0; k < keys.size(); k++) {
        Keyframe kf;
        kf.frame = keys[k].frame;
        const FrameRec *rf = frame_rec(keys[k].frame);
        kf.t = rf ? rf->t : t_last;
        kf.pose = p.cams[k];
        kf.hasS = rf && rf->hasS;
        if (kf.hasS) kf.S = rf->S;
        kf.obs = keys[k].obs;
        const int idx = int(kfs.size());
        kidx.push_back(idx);
        kfs.push_back(std::move(kf));
        FrameRec &live_rec = fr(keys[k].frame);
        if (live_rec.frame == keys[k].frame) {
            live_rec.kf = idx;
            live_rec.pose_valid = true;
            live_rec.pose = p.cams[k];
        }
        for (const KeyObs &o : kfs[idx].obs) lms[o.led - 1].views.push_back(idx);
    }
    for (size_t q = 0; q < p.pts.size(); q++) {
        Landmark &l = lms[pled[q] - 1];
        l.X = p.pts[q];
        l.has_pos = true;
        l.version++;
        if (l.status == LedStatus::Unknown) l.status = LedStatus::Seen;
    }
    for (auto &kv : views) mark_dirty(kv.first);
    for (int led : pled) lms[led - 1].tri_views = 0;
    triangulate_dirty(1 << 30);
    map_ready = true;
    const Key &last = keys.back();
    pose = kfs[kidx.back()].pose;
    pose_valid = false;
    last_valid_frame = last.frame;
    const FrameRec *rl = frame_rec(last.frame);
    t_last_valid = rl ? rl->t : t_last;
    S_last_valid_ok = rl && rl->hasS;
    if (S_last_valid_ok) S_last_valid = rl->S;
    vel.setZero();
    last_kf_frame = last.frame;
    next_global = t_last + 15.0;
    int done = 0;
    for (const Landmark &l : lms) done += is_done(l);
    log("bootstrap: frames %d..%d, %d common, parallax %.1f deg -> %zu keyframes, %zu LEDs, %d done, BA %.2f px",
        bo.fa, bo.fb, bo.inliers, bo.parallax, keys.size(), p.pts.size(), done, median_of(res.res));
}

// ---- bundle adjustment

void Engine::Impl::task_local_ba(double) {
    auto w0 = std::chrono::steady_clock::now();
    BAProblem p;
    std::vector<int> cam_kf, pt_led, pt_ver;
    {
        WorkerLock g(*this);
        const int nk = int(kfs.size());
        if (nk < 3) return;
        const int k0 = std::max(0, nk - 20);
        std::vector<int> ptidx(N + 1, -1);
        for (int k = k0; k < nk; k++)
            for (const KeyObs &o : kfs[k].obs) {
                const Landmark &l = lms[o.led - 1];
                if (!l.has_pos || ptidx[o.led] >= 0) continue;
                ptidx[o.led] = int(p.pts.size());
                p.pts.push_back(l.X);
                pt_led.push_back(o.led);
                pt_ver.push_back(l.version);
            }
        if (p.pts.empty()) return;
        std::vector<int> fixed;
        for (int k = k0 - 1; k >= 0 && k >= k0 - 300 && fixed.size() < 40; k--) {
            int c = 0;
            for (const KeyObs &o : kfs[k].obs) c += ptidx[o.led] >= 0;
            if (c >= 5) fixed.push_back(k);
        }
        auto add_cam = [&](int k, bool fx) {
            const int ci = int(p.cams.size());
            p.cams.push_back(kfs[k].pose);
            p.cam_fixed.push_back(fx);
            cam_kf.push_back(k);
            for (const KeyObs &o : kfs[k].obs)
                if (ptidx[o.led] >= 0) p.obs.push_back({ci, ptidx[o.led], Vec2(o.x, o.y), o.src ? 0.7f : 1.0f});
        };
        for (int k = k0; k < nk; k++) add_cam(k, fixed.empty() && k == k0);
        for (int k : fixed) add_cam(k, true);
        p.K = K;
        p.max_iter = 8;
        p.cg_tol = 1e-4;
        p.stop_rel = 1e-5;
    }
    BAResult r;
    bundle_adjust(p, r);
    WorkerLock g(*this);
    for (size_t c = 0; c < p.cams.size(); c++)
        if (!p.cam_fixed[c]) kfs[cam_kf[c]].pose = p.cams[c];
    for (size_t q = 0; q < p.pts.size(); q++) {
        Landmark &l = lms[pt_led[q] - 1];
        if (l.version == pt_ver[q] && l.has_pos) l.X = p.pts[q];
    }
    ba_local_runs++;
    ba_err = median_of(r.res);
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count();
    ba_local_ms_max = std::max(ba_local_ms_max, ms);
    ba_local_ms_sum += ms;
}

void Engine::Impl::task_global_ba(double, bool final_pass) {
    auto w0 = std::chrono::steady_clock::now();
    BAProblem p;
    std::vector<int> cam_kf, pt_led, pt_ver;
    std::vector<Vec3> old_pts;
    std::vector<char> pt_done;               // the point defines the gauge
    std::vector<int> others;                 // keyframes not in the BA
    std::vector<Keyframe> other_kf;
    {
        WorkerLock g(*this);
        const int nk = int(kfs.size());
        if (nk < 5) return;
        std::vector<int> sel;
        if (nk <= 500) {
            for (int k = 0; k < nk; k++) sel.push_back(k);
        } else {
            const int tail = 20, body = 480;
            for (int i = 0; i < body; i++) sel.push_back(int(double(i) * (nk - tail) / body));
            for (int k = nk - tail; k < nk; k++) sel.push_back(k);
            sel.erase(std::unique(sel.begin(), sel.end()), sel.end());
        }
        std::vector<char> insel(nk, 0);
        for (int k : sel) insel[k] = 1;
        std::vector<int> cnt(N + 1, 0);
        for (int k : sel)
            for (const KeyObs &o : kfs[k].obs) cnt[o.led]++;
        std::vector<int> ptidx(N + 1, -1);
        for (int id = 1; id <= N; id++) {
            const Landmark &l = lms[id - 1];
            if (!l.has_pos || cnt[id] < 2) continue;
            ptidx[id] = int(p.pts.size());
            p.pts.push_back(l.X);
            old_pts.push_back(l.X);
            pt_led.push_back(id);
            pt_ver.push_back(l.version);
            pt_done.push_back(is_done(l) && cnt[id] >= 3);
        }
        if (p.pts.size() < 10) return;
        for (int k : sel) {
            const int ci = int(p.cams.size());
            p.cams.push_back(kfs[k].pose);
            p.cam_fixed.push_back(ci == 0);
            cam_kf.push_back(k);
            for (const KeyObs &o : kfs[k].obs)
                if (ptidx[o.led] >= 0) p.obs.push_back({ci, ptidx[o.led], Vec2(o.x, o.y), o.src ? 0.7f : 1.0f});
        }
        for (int k = 0; k < nk; k++)
            if (!insel[k]) {
                others.push_back(k);
                other_kf.push_back(kfs[k]);
            }
        p.K = K;
        p.refine_intrinsics = sel.size() >= 30 && p.pts.size() >= 40;
        // The map is kept near the optimum by the local BAs: a few inexact LM steps suffice.
        p.max_iter = final_pass ? 30 : 12;
        p.max_cg = final_pass ? 150 : 60;
        p.cg_tol = final_pass ? 1e-5 : 1e-3;
        p.stop_rel = final_pass ? 1e-6 : 1e-4;
    }
    BAResult r;
    bundle_adjust(p, r);
    double gauge_s = 1;
    Mat3 gauge_R = Mat3::Identity();
    Vec3 gauge_t = Vec3::Zero();
    bool gauge_ok = false;
    // Back to the previous gauge (similarity on the points), so tracking continues seamlessly.
    {
        double s;
        Mat3 R;
        Vec3 t;
        // Only the well-observed, done points define the gauge, and trimmed: a handful of landmarks
        // that the BA moved a lot (2026-11-11 final pass: the map shrank 3.3x) must not drag it.
        std::vector<Vec3> ga, gb;
        for (size_t q = 0; q < p.pts.size(); q++)
            if (pt_done[q]) {
                ga.push_back(p.pts[q]);
                gb.push_back(old_pts[q]);
            }
        if (ga.size() < 10) {
            ga = p.pts;
            gb = old_pts;
        }
        if (umeyama_trimmed(ga, gb, s, R, t)) {
            for (Vec3 &X : p.pts) X = s * R * X + t;
            for (Pose &c : p.cams) {
                // x = Rc X + tc with X = (R^T (X' - t)) / s  =>  x' = s x = Rc R^T X' + s tc - Rc R^T t
                Mat3 Rn = c.R * R.transpose();
                Vec3 tn = s * c.t - Rn * t;
                c.R = Rn;
                c.t = tn;
            }
            gauge_s = s;
            gauge_R = R;
            gauge_t = t;
            gauge_ok = true;
        }
    }
    // A BA that wandered off in scale (seen in the hard-tree simulation: gauge 0.0001, thousands of
    // "outliers") is not used: the map keeps its points and poses, the next one tries again.
    if (!gauge_ok || gauge_s < 0.8 || gauge_s > 1.25) {
        WorkerLock g(*this);
        ba_global_runs++;
        log("global BA rejected: gauge scale %.4f (%d it)", gauge_s, r.iterations);
        return;
    }
    // Keyframes outside the BA: refine their poses against the new points.
    std::vector<int> pmap(N + 1, -1);
    for (size_t q = 0; q < pt_led.size(); q++) pmap[pt_led[q]] = int(q);
    for (Keyframe &k : other_kf) {
        // The BA's gauge change applies to them too (they were estimated against the old points);
        // those with too few points for the refine below would otherwise keep the old gauge.
        // This shift only matters when the gauge moves (the BA is aligned back to it), but a
        // keyframe with 0-4 points is then off by that much.
        if (gauge_ok && (std::abs(gauge_s - 1) > 1e-9 || !gauge_R.isIdentity(1e-12) || gauge_t.norm() > 0)) {
            k.pose.R = k.pose.R * gauge_R.transpose();
            k.pose.t = gauge_s * k.pose.t - k.pose.R * gauge_t;
        }
        std::vector<Vec3> X;
        std::vector<Vec2> x;
        for (const KeyObs &o : k.obs)
            if (pmap[o.led] >= 0) {
                X.push_back(p.pts[pmap[o.led]]);
                x.push_back(p.K.normalized(o.x, o.y));
            }
        if (X.size() >= 6) m3d::refine_pose(X, x, k.pose.R, k.pose.t, 2.0 / p.K.f);
    }
    // Gross outliers (> 10 px) over all keyframes.
    std::vector<std::pair<int, int>> bad;   // (keyframe, led)
    for (size_t o = 0; o < p.obs.size(); o++)
        if (r.res[o] > 10.0) bad.push_back({cam_kf[p.obs[o].cam], pt_led[p.obs[o].pt]});
    WorkerLock g(*this);
    K.f = p.K.f;
    K.k1 = p.K.k1;
    for (size_t c = 0; c < p.cams.size(); c++) kfs[cam_kf[c]].pose = p.cams[c];
    for (size_t i = 0; i < others.size(); i++) kfs[others[i]].pose = other_kf[i].pose;
    for (size_t q = 0; q < p.pts.size(); q++) {
        Landmark &l = lms[pt_led[q] - 1];
        if (l.version == pt_ver[q] && l.has_pos) l.X = p.pts[q];
    }
    for (auto &b : bad) {
        Keyframe &k = kfs[b.first];
        auto it = std::lower_bound(k.obs.begin(), k.obs.end(), b.second, [](const KeyObs &a, int v) { return a.led < v; });
        if (it == k.obs.end() || it->led != b.second) continue;
        k.obs.erase(it);
        Landmark &l = lms[b.second - 1];
        l.views.erase(std::remove(l.views.begin(), l.views.end(), b.first), l.views.end());
        l.tri_views = 0;
        mark_dirty(b.second);
    }
    for (auto &b : bad) {
        // Outlier removal can leave a "mapped" LED with nothing behind it: it is not mapped any more.
        Landmark &l = lms[b.second - 1];
        if (is_done(l) && l.views.size() < 3) {
            l.status = LedStatus::Seen;
            l.has_pos = false;
            l.version++;
            log("LED %d demoted: %zu views left after the global BA", b.second, l.views.size());
        }
    }
    strand_check_locked(final_pass);
    // The current pose follows the gauge (it was estimated against the old points).
    ba_global_runs++;
    ba_err = median_of(r.res);
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count();
    ba_global_ms_max = std::max(ba_global_ms_max, ms);
    log("global BA: %zu keyframes, %zu LEDs, %zu obs, %.2f px median, f %.1f k1 %.4f, %zu outliers, %d it, %d cg, %.0f ms, "
        "gauge scale %.4f",
        p.cams.size(), p.pts.size(), p.obs.size(), ba_err, K.f, K.k1, bad.size(), r.iterations, r.cg_iters, ms, gauge_s);
}

// ---- tree frame, planner, advisor

void Engine::Impl::update_tree_frame_locked() {
    TreeFrameIn in;
    for (const Keyframe &k : kfs) {
        if (k.hasS) in.ups.push_back(k.pose.R.transpose() * (k.S.transpose() * Vec3::UnitZ()));
        in.helds.push_back(-(k.pose.R.transpose() * Vec3::UnitX()));
    }
    for (int id = 1; id <= N; id++) {
        const Landmark &l = lms[id - 1];
        if (l.status == LedStatus::Mapped && l.has_pos) {
            in.ids.push_back(id);
            in.X.push_back(l.X);
        }
    }
    update_tree_frame(in, strands, cfg.led_spacing_m, tf);
}

// Expected position of an unmapped LED from its strand neighbours (map coordinates).
static bool strand_guess(const std::vector<Landmark> &lms, const Strands &st, int id, Vec3 &out, double &gap_out) {
    auto ok = [&](int j) {
        return j >= 1 && j <= st.n && st.same_column(id, j) && lms[j - 1].has_pos &&
               (lms[j - 1].status == LedStatus::Mapped || lms[j - 1].status == LedStatus::Approx);
    };
    int up = 0, dn = 0;
    for (int d = 1; d <= 40 && !up; d++)
        if (ok(id - d)) up = id - d;
        else if (!st.same_column(id, id - d)) break;
    for (int d = 1; d <= 40 && !dn; d++)
        if (ok(id + d)) dn = id + d;
        else if (!st.same_column(id, id + d)) break;
    if (up && dn) {
        double u = double(id - up) / (dn - up);
        out = (1 - u) * lms[up - 1].X + u * lms[dn - 1].X;
        gap_out = std::min(id - up, dn - id);
        return true;
    }
    int a = up ? up : dn;
    if (a) {
        // Extrapolate along the column from the two nearest mapped ones on that side.
        int dir = up ? -1 : 1, b = 0;
        for (int d = 1; d <= 40; d++) {
            int j = a + dir * d;
            if (!st.same_column(a, j)) break;
            if (ok(j)) { b = j; break; }
        }
        if (b) {
            Vec3 step = (lms[a - 1].X - lms[b - 1].X) / double(std::abs(a - b));
            out = lms[a - 1].X + step * double(std::abs(id - a));
        } else {
            out = lms[a - 1].X;
        }
        gap_out = std::abs(id - a);
        return true;
    }
    return false;
}

// Merged blobs never decode, but where they are is worth knowing ("something unmapped is here"):
// triangulated anonymously from their track's observations in frames with a valid pose.
void Engine::Impl::triangulate_blobs_locked(double now) {
    for (int k : tracker.active) {
        const Track &tr = tracker.tracks[k];
        if (!tr.merged || tr.led) continue;
        std::vector<Pose> cams;
        std::vector<Vec2> xn;
        for (int i = std::max(tr.ob_first(), tr.valid_from); i < tr.n_ob; i += 3) {
            const Track::Ob &o = tr.ob(i);
            const FrameRec &f = fring[o.frame % FRING];
            if (f.frame != o.frame || !f.pose_valid) continue;
            cams.push_back(f.pose);
            xn.push_back(K.normalized(o.x, o.y));
        }
        if (cams.size() < 4) continue;
        Vec3 X;
        if (!dlt_point(cams, xn, X)) continue;
        // Enough parallax and in front of the cameras.
        std::vector<Vec3> dirs;
        bool front = true;
        for (const Pose &c : cams) {
            front = front && c.to_cam(X).z() > 0;
            dirs.push_back((X - c.centre()).normalized());
        }
        double mind = 1;
        for (const Vec3 &d : dirs) mind = std::min(mind, d.dot(dirs.front()));
        if (!front || std::acos(clampd(mind, -1, 1)) / DEG < 1.5) continue;
        bool found = false;
        for (Blob &b : merged_pts)
            if (b.track == tr.id) {
                b.X = X;
                b.t = now;
                found = true;
            }
        if (!found) {
            merged_pts.push_back({tr.id, now, X});
            log("blob from track %d (near LED %d): %zu anonymous blobs now", tr.id, tr.assoc, merged_pts.size());
        }
    }
    // Forget blobs not seen for 30 s.
    merged_pts.erase(std::remove_if(merged_pts.begin(), merged_pts.end(),
                                    [&](const Blob &b) { return now - b.t > 30.0; }),
                     merged_pts.end());
}

void Engine::Impl::compute_expected_locked() {
    expected.clear();
    expected_led.clear();
    expected_state.clear();
    if (!tf.valid || planner.phase != Phase::Stubborn) return;
    for (const Blob &b : merged_pts) {
        Vec3 p = tf.to_tree(b.X);
        expected.push_back({float(p.x()), float(p.y()), float(p.z())});
        expected_led.push_back(0);
        expected_state.push_back(2);
    }
    for (int id = 1; id <= N; id++) {
        const Landmark &l = lms[id - 1];
        if (is_done(l)) continue;
        Vec3 X;
        double gap;
        if (l.has_pos) X = l.X;
        else if (!strand_guess(lms, strands, id, X, gap)) continue;
        Vec3 p = tf.to_tree(X);
        expected.push_back({float(p.x()), float(p.y()), float(p.z())});
        expected_led.push_back(id);
        expected_state.push_back(l.status == LedStatus::Seen ? 1 : 0);
    }
}

// ---- the wire constraint

void Engine::Impl::drop_landmark_locked(int led, const char *why) {
    Landmark &l = lms[led - 1];
    for (int kf : l.views) {
        auto &v = kfs[kf].obs;
        auto it = std::lower_bound(v.begin(), v.end(), led, [](const KeyObs &a, int b) { return a.led < b; });
        if (it != v.end() && it->led == led) v.erase(it);
    }
    l.views.clear();
    l.tri_views = 0;
    l.status = LedStatus::Seen;   // not done: the planner lights it again, a fresh track gets a fresh chance
    l.has_pos = false;
    l.version++;
    l.sigma = l.err = l.angle = 0;
    log("LED %d dropped: %s", led, why);
}

void Engine::Impl::strand_check_locked(bool final_pass) {
    // The spacing in map units: the median distance between consecutive ids of a column.
    std::vector<double> gaps;
    for (int id = 1; id < N; id++) {
        const Landmark &a = lms[id - 1], &b = lms[id];
        if (strands.same_column(id, id + 1) && is_done(a) && is_done(b) && a.has_pos && b.has_pos)
            gaps.push_back((b.X - a.X).norm());
    }
    if (gaps.size() < 30) return;
    gap_map = median_of(gaps);
    const double tol = 2.5;   // reach per id step; the wire itself allows 1.0
    std::vector<int> support(N + 1, 0), nnb(N + 1, 0);
    auto placed = [&](int j) { return j >= 1 && j <= N && is_done(lms[j - 1]) && lms[j - 1].has_pos; };
    for (int id = 1; id <= N; id++) {
        if (!placed(id)) continue;
        for (int d = -2; d <= 2; d++) {
            int j = id + d;
            if (!d || !strands.same_column(id, j) || !placed(j)) continue;
            nnb[id]++;
            if ((lms[id - 1].X - lms[j - 1].X).norm() <= tol * gap_map * std::abs(d)) support[id]++;
        }
    }
    int dropped = 0;
    for (int id = 1; id <= N; id++) {
        if (!nnb[id] || support[id]) continue;
        // The odd one out only when a neighbour agrees with someone else; otherwise nobody knows who is off.
        bool nb_ok = false;
        for (int d = -2; d <= 2 && !nb_ok; d++) {
            int j = id + d;
            nb_ok = d && strands.same_column(id, j) && placed(j) && support[j] > 0;
        }
        if (!nb_ok) continue;
        drop_landmark_locked(id, final_pass ? "off the wire (final check)" : "off the wire");
        dropped++;
    }
    if (dropped) log("strand check: %d LEDs dropped (spacing %.4f map units, %zu pairs)", dropped, gap_map, gaps.size());
}

void Engine::Impl::task_plan(double now) {
    bool auto_finish = false;
    {
        WorkerLock g(*this);
        if (finished) return;
        update_tree_frame_locked();
        PlannerIn in;
        in.now = now;
        in.map_ready = map_ready;
        const double arc = cfg.walk_mode == 1 ? 180 : cfg.walk_mode == 2 ? 90 : 360;
        in.walk_complete = cover_deg >= arc - 20;
        in.lost = map_ready && !pose_valid && now - std::max(t_last_valid, t_start) > 1.5;
        while (!done_times.empty() && done_times.front() < now - 60) done_times.pop_front();
        for (double t : done_times) in.yield_20s += t >= now - 20;
        in.leds.resize(N);
        int done = 0, seen = 0;
        for (int i = 0; i < N; i++) {
            const Landmark &l = lms[i];
            PlannerLed &o = in.leds[i];
            o.state = is_done(l) ? 2 : (l.status == LedStatus::Seen ? 1 : 0);
            o.X = l.X;
            o.anchor_loose = is_done(l) && l.views.size() >= 3;
            o.anchor_ok = l.status == LedStatus::Mapped && l.views.size() >= 8 && l.err < 2.0 && l.angle >= 10;
            done += o.state == 2;
            seen += o.state == 1;
        }
        hunt_geometry_locked(now, in);
        Phase before = planner.phase;
        const int ver = planner.version;
        planner.tick(in);
        if (planner.phase != before) log("phase %d -> %d (%s)", int(before), int(planner.phase), planner.why.c_str());
        if (planner.phase == Phase::Stubborn && before != Phase::Stubborn && !level_boosted && cfg.max_hunt <= 0) {
            // The last ones are the dim, deep ones: twice the LED level for the rest of the run. Few
            // LEDs are lit now, so the extra glow in the branches costs little; the colour model is
            // hue-based and the noise filter adapts, so brighter spots decode as before.
            level_boosted = true;
            int lv = std::min(24, std::max(2, last_level) * 2);
            cmds.push_back("V" + std::to_string(lv));
            log("stubborn phase: LED level %d -> %d", last_level, lv);
        }
        if (planner.version != ver) {
            int nl = 0;
            for (char c : planner.lit) nl += c;
            log("lit set: %d (anchors %zu, hunt %zu, page %d of %d, remaining %d%s)", nl, planner.anchors.size(),
                planner.hunt_ids.size(), planner.page, planner.pages, planner.remaining, close_now ? ", close" : "");
        }
        issue_commands(now);
        if (map_ready) triangulate_blobs_locked(now);
        compute_expected_locked();
        // Advisor.
        AdvisorIn a;
        a.now = now;
        a.phase = planner.phase;
        a.map_ready = map_ready;
        a.lost_s = (map_ready && !pose_valid) ? now - std::max(t_last_valid, t_start) : 0;
        {
            std::lock_guard<std::mutex> sg(sm);
            double mn = 1e9;
            int c = 0;
            for (auto &gq : sensors.g)
                if (gq.first >= now - 1.0) { mn = std::min(mn, gq.second); c++; }
            a.gyro_min_1s = c >= 5 ? mn : 0;
        }
        if (tf.scale_known && centres.size() >= 2) {
            const auto &b = centres.back();
            for (const auto &c : centres)
                if (c.first >= b.first - 1.0) {
                    double dtc = b.first - c.first;
                    if (dtc > 0.5) a.cam_speed = (b.second - c.second).norm() * tf.s / dtc;
                    break;
                }
        }
        a.covered_deg = cover_deg;
        a.covered_stall_s = now - t_cover_grew;
        a.arc_deg = arc;
        a.walk_mode = cfg.walk_mode;
        {
            // At an end of the covered arc: the camera's bin has an uncovered neighbour.
            int b = int(az_now / 10) % 36;
            a.at_arc_end = pose_valid && tf.valid && (!az_bins[(b + 1) % 36] || !az_bins[(b + 35) % 36]);
        }
        if (centres.size() >= 2 && centres.back().first - centres.front().first >= 5.0) {
            double mv = 0;
            for (const auto &c : centres) mv = std::max(mv, (c.second - centres.back().second).norm());
            a.baseline_stall = tf.scale_known ? mv * tf.s < 0.1 : false;
        }
        a.seen_unmapped = seen;
        a.total = N;
        a.done = done;
        if (planner.phase == Phase::Stubborn && !expected.empty() && pose_valid && tf.valid) {
            Vec3 C = tf.to_tree(pose.centre());
            std::vector<double> az, up;
            int above = 0, below = 0, inside = 0;
            double camaz = std::atan2(C.y(), C.x());
            for (auto &e : expected) {
                double ea = std::atan2(e[1], e[0]);
                double d = std::abs(std::remainder(ea - camaz, 2 * PI)) / DEG;
                az.push_back(d);
                Vec3 Xm = tf.to_map(Vec3(e[0], e[1], e[2]));
                Vec2 px;
                if (K.project(pose.to_cam(Xm), px)) {
                    if (px.x() < 0) above++;       // portrait: image x points down the tree
                    else if (px.x() > K.W) below++;
                    else inside++;
                }
            }
            a.guide = true;
            a.guide_az_diff = median_of(az);
            a.guide_vertical = above > inside && above > below ? 1 : below > inside && below > above ? -1 : 0;
            a.guide_closer = false;
        }
        a.hunt_active = hunt_out.active;
        a.hunt_new_target = new_target;
        a.hunt_target_age = have_target ? now - t_target : 0;
        while (!hunt_found_times.empty() && hunt_found_times.front() < now - 10) hunt_found_times.pop_front();
        a.found_10s = int(hunt_found_times.size());
        a.finished = false;
        advisor.tick(a);
        for (Phrase p : advisor.out) phrases.push_back(p);
        advisor.out.clear();
        auto_finish = planner.want_finish;
    }
    if (auto_finish) {
        task_global_ba(now, true);
        WorkerLock g(*this);
        finish_locked_parts();
    }
}

// ---- finish

// The LEDs never placed get an estimated position (tier "estimated") from their wire, in the tree
// frame. Strands are not straight: only the wire length is assumed (consecutive LEDs are at most one
// spacing apart). Never outward:
//  * between two placed LEDs of its column whose distance the wire allows: on the chord, bowed inward
//    (towards the trunk) by the sag a wire longer than the chord needs;
//  * a wire that cannot reach (chord > wire): the end with fewer views is not trusted -> one-sided;
//  * one-sided (the end of a column): hanging from the placed one inward and down (or up), at most
//    0.8 x the wire;
//  * a column without any placed LED: the neighbouring columns' LEDs of the same row, else the centre;
//  * everything clamped into the envelope of the mapped LEDs (radius per height, + 10 %).
void Engine::Impl::interpolate_remaining_locked() {
    if (!tf.valid) return;
    const double gap_t = gap_map > 0 ? gap_map * tf.s : (cfg.led_spacing_m > 0 ? cfg.led_spacing_m : 0.1);
    std::vector<Vec3> T(N);
    std::vector<char> placed(N, 0);
    std::vector<double> zs;
    for (int i = 0; i < N; i++) {
        const Landmark &l = lms[i];
        if ((is_done(l) || (l.status == LedStatus::Glimpse)) && l.has_pos) {
            T[i] = tf.to_tree(l.X);
            placed[i] = 1;
            if (is_done(l)) zs.push_back(T[i].z());
        }
    }
    if (zs.empty()) return;
    const double z0 = *std::min_element(zs.begin(), zs.end()), z1 = *std::max_element(zs.begin(), zs.end());
    // Envelope: the largest radius of the mapped LEDs per height band (12 bands, +-1 band), + 10 %.
    const int NB = 12;
    std::vector<double> rb(NB, 0.0);
    auto band = [&](double z) { return std::min(NB - 1, std::max(0, int((z - z0) / std::max(1e-9, z1 - z0) * NB))); };
    for (int i = 0; i < N; i++)
        if (placed[i] && is_done(lms[i])) {
            const int b = band(T[i].z());
            rb[size_t(b)] = std::max(rb[size_t(b)], std::hypot(T[i].x(), T[i].y()));
        }
    std::vector<double> rmax(NB, 0.0);
    for (int b = 0; b < NB; b++)
        for (int d = -1; d <= 1; d++)
            if (b + d >= 0 && b + d < NB) rmax[size_t(b)] = std::max(rmax[size_t(b)], rb[size_t(b + d)]);
    auto clamp_env = [&](Vec3 p) {
        p.z() = std::min(z1, std::max(z0, p.z()));
        const double r = std::hypot(p.x(), p.y()), lim = 1.10 * rmax[size_t(band(p.z()))];
        if (r > lim && r > 1e-9) {
            p.x() *= lim / r;
            p.y() *= lim / r;
        }
        return p;
    };
    auto inward = [&](const Vec3 &p) {
        Vec3 h(-p.x(), -p.y(), 0);
        return h.norm() > 1e-9 ? Vec3(h / h.norm()) : Vec3::Zero();
    };
    std::vector<Vec3> E(N);
    std::vector<char> have(N, 0);
    std::vector<float> sig(N, 0);
    for (int id = 1; id <= N; id++) {
        if (placed[id - 1]) continue;
        auto ok = [&](int j) { return j >= 1 && j <= N && strands.same_column(id, j) && placed[j - 1] && is_done(lms[j - 1]); };
        int up = 0, dn = 0;
        for (int d = 1; d < 40 && !up; d++) {
            if (!strands.same_column(id, id - d)) break;
            if (ok(id - d)) up = id - d;
        }
        for (int d = 1; d < 40 && !dn; d++) {
            if (!strands.same_column(id, id + d)) break;
            if (ok(id + d)) dn = id + d;
        }
        if (up && dn) {
            const Vec3 &A = T[up - 1], &B = T[dn - 1];
            const double L = (dn - up) * gap_t, chord = (B - A).norm();
            if (chord <= 1.05 * L) {
                const double u = double(id - up) / (dn - up);
                Vec3 P = A + u * (B - A);
                const double h = std::min(0.5 * L, std::sqrt(std::max(0.0, 3 * chord * std::max(0.0, L - chord) / 8)));
                Vec3 n = inward(P);
                if (chord > 1e-9) {
                    const Vec3 d = (B - A) / chord;
                    n -= n.dot(d) * d;
                    if (n.norm() > 1e-9) n.normalize();
                }
                P += 4 * u * (1 - u) * h * n;
                E[id - 1] = P;
                have[id - 1] = 1;
                sig[id - 1] = float(std::max(0.5 * gap_t, std::min(id - up, dn - id) * 0.5 * gap_t));
                continue;
            }
            // The wire cannot reach: trust the better-observed end only.
            if (lms[up - 1].views.size() >= lms[dn - 1].views.size()) dn = 0;
            else up = 0;
        }
        const int a = up ? up : dn;
        if (a) {
            const int steps = std::abs(id - a);
            const double vert = id > a ? -1.0 : 1.0;   // rows run down the column
            Vec3 dir = 0.7 * inward(T[a - 1]) + Vec3(0, 0, 0.7 * vert);
            if (dir.norm() > 1e-9) dir.normalize();
            E[id - 1] = T[a - 1] + dir * (0.8 * steps * gap_t);
            have[id - 1] = 1;
            sig[id - 1] = float(steps * gap_t);
        }
    }
    // Columns without any placed LED: the neighbouring columns' LEDs of the same row (3 passes).
    const int cl = std::max(1, cfg.column_len);
    for (int pass = 0; pass < 3; pass++)
        for (int id = 1; id <= N; id++) {
            if (placed[id - 1] || have[id - 1]) continue;
            Vec3 sum = Vec3::Zero();
            int c = 0;
            for (int j : {id - cl, id + cl})
                if (j >= 1 && j <= N && strands.chain_of[j] == strands.chain_of[id] && (placed[j - 1] || have[j - 1])) {
                    sum += placed[j - 1] ? T[j - 1] : E[j - 1];
                    c++;
                }
            if (c) {
                E[id - 1] = sum / c;
                have[id - 1] = 1;
                sig[id - 1] = float(3 * gap_t);
            }
        }
    Vec3 centre = Vec3::Zero();
    int nc = 0;
    for (int i = 0; i < N; i++)
        if (placed[i] && is_done(lms[i])) {
            centre += T[i];
            nc++;
        }
    if (nc) centre /= nc;
    centre.x() = centre.y() = 0;
    for (int id = 1; id <= N; id++) {
        Landmark &l = lms[id - 1];
        if (placed[id - 1]) continue;
        const Vec3 P = clamp_env(have[id - 1] ? E[id - 1] : centre);
        l.X = tf.to_map(P);
        l.sigma = float((have[id - 1] ? sig[id - 1] : 10 * gap_t) / tf.s);
        l.has_pos = nc > 0;
        l.status = LedStatus::Interp;
        l.version++;
    }
}

void Engine::Impl::finish_locked_parts() {
    if (finished) return;
    if (map_ready) {
        // Re-triangulate what the final BA touched, then place the rest.
        triangulate_dirty(1 << 30);
        strand_check_locked(true);
        update_tree_frame_locked();
        place_on_rays_locked();
        interpolate_remaining_locked();
    }
    finished = true;
    planner.force_finish();
    int interp = 0;
    for (const Landmark &l : lms) interp += l.status == LedStatus::Interp;
    AdvisorIn a;
    a.now = t_last;
    a.finished = true;
    a.interp = interp;
    advisor.tick(a);
    for (Phrase p : advisor.out) phrases.push_back(p);
    advisor.out.clear();
    log("finished: %d interpolated", interp);
}

}  // namespace live
