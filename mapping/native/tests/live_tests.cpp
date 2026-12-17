// Unit tests of the live engine's pieces (run by tests/run_tests.sh).
//   live_tests [name-filter]
#include <chrono>
#include <cmath>
#include <thread>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "decoder.hpp"
#include "engine_impl.hpp"
#include "geometry.hpp"
#include "live_common.hpp"
#include "planner.hpp"
#include "timing.hpp"
#include "ba.hpp"
#include "litmask.hpp"

using namespace live;

namespace {

int failures = 0;
#define CHECK(cond, ...)                                       \
    do {                                                       \
        if (!(cond)) {                                         \
            printf("    FAIL %s:%d: ", __FILE__, __LINE__);    \
            printf(__VA_ARGS__);                               \
            printf("\n");                                      \
            ok = false;                                        \
        }                                                      \
    } while (0)

struct Rnd {
    m3d::Rng r;
    explicit Rnd(uint64_t s) : r(s) {}
    double u() { return (r.next() + 0.5) / 4294967296.0; }
    double u(double a, double b) { return a + (b - a) * u(); }
    double n() { return std::sqrt(-2 * std::log(u())) * std::cos(2 * PI * u()); }
    int below(int k) { return r.below(k); }
};

std::string plan_path() {
    // The app's code plan (tools/gen_codes.py writes it), from the repo root or from mapping/native(/tests).
    for (const char *p : {"mapper/app/src/main/assets/codeplan.json", "../../mapper/app/src/main/assets/codeplan.json", "../../../mapper/app/src/main/assets/codeplan.json"}) {
        FILE *f = fopen(p, "rb");
        if (f) {
            fclose(f);
            return p;
        }
    }
    return "mapper/app/src/main/assets/codeplan.json";
}

// ---------------------------------------------------------------- timing

// Synthetic spots of 200 lit LEDs: true code start t0, ESP32 drift, a 0..12 ms update spread along
// the chain, rolling shutter, 10 % wrong colours, 30 % grey spots.
bool test_timing() {
    bool ok = true;
    for (int variant = 0; variant < 3; variant++) {
        Rnd R(100 + variant);
        const double H = 1440, readout = variant == 2 ? 0.032 : 0.020, e = 0.001;
        const double drift = variant == 1 ? -35e-6 : 30e-6;
        const double T0 = 1000.0, t_k = T0 + 1.234;   // code start (phone clock)
        const double slot_true = 0.1 / (1 + drift);
        std::vector<std::array<uint8_t, CODE_DATA>> codes(200);
        std::vector<double> delay(200);
        for (int i = 0; i < 200; i++) {
            for (auto &c : codes[i]) c = uint8_t(R.below(3));
            delay[i] = 0.012 * i / 200.0;
        }
        SlotClock clock;
        clock.configure(10, H);
        clock.code_started(t_k + 0.035);
        double worst = 0, worst_late = 0;
        const double dur = 150;
        for (int f = 0; f < int(dur * 30); f++) {
            double t = T0 + f / 30.0;
            for (int k = 0; k < 150; k++) {
                int i = R.below(200);
                double y = H * R.u(0.2, 0.8);
                double te = t + readout * y / H + e / 2;
                if (te < t_k) continue;
                long long s = (long long)std::floor((te - t_k - delay[i]) / slot_true);
                int ph = pmod(s, CODE_PERIOD);
                int c = ph < CODE_SYNC ? ph : codes[i][ph - CODE_SYNC];
                double q = R.u();
                int8_t cls = q < 0.3 ? -1 : q < 0.4 ? int8_t(R.below(3)) : int8_t(c);
                clock.add(t, e, y, cls);
            }
            clock.prune(t);
            SlotClock::Job job;
            if (clock.prepare(t, job)) {
                SlotClock::run(job, clock.nominal_slot());
                clock.apply(job);
                if (getenv("LIVE_TEST_VERBOSE"))
                    printf("      v%d t %.1f res %+.2f win ro %.1f edge %d sd_m %.2f sd_r %.1f | model ro %.1f drift %.1f steps %d\n",
                           variant, t - T0, clock.last_res * 1000, job.out.readout * 1000, int(job.edge), std::sqrt(job.cov[0]) * 1000,
                           std::sqrt(job.cov[2]) * 1000, clock.model.readout * 1000, clock.drift_ppm(), clock.steps());
            }
            if (clock.model.valid && t > T0 + 10) {
                // Error of the model's slot boundary near now (mid row) vs the truth.
                long long k = (long long)std::llround((t - t_k) / slot_true);
                double tb = t_k + k * slot_true;
                long long km = (long long)std::llround((tb - clock.model.t0) / clock.model.slot);
                double tm = clock.model.t0 + km * clock.model.slot;
                double err = (tm - tb) - (clock.model.readout - readout) * 0.5;
                // The edge fit puts t0 on the edge itself (the switch of the first LED in the chain).
                worst = std::max(worst, std::abs(err));
                if (t > T0 + 60) worst_late = std::max(worst_late, std::abs(err));
            }
        }
        double dppm = clock.drift_ppm(), truth = (0.1 / (1 + drift) / 0.1 - 1) * 1e6;
        printf("    timing variant %d: valid %d score %.2f, readout %.1f ms (true %.0f), drift %.1f ppm (true %.1f), "
               "boundary error max %.2f ms (after 60 s %.2f ms)\n",
               variant, clock.model.valid, clock.model.score, clock.model.readout * 1000, readout * 1000, dppm, truth,
               worst * 1000, worst_late * 1000);
        CHECK(clock.model.valid, "timing not locked");
        // Variant 2's readout (32 ms) is about a frame period: the worst case for observing edges.
        CHECK(worst_late < (variant == 2 ? 0.004 : 0.003), "t0 off by %.2f ms", worst_late * 1000);
        CHECK(std::abs(dppm - truth) < 10, "drift %.1f ppm vs %.1f", dppm, truth);
        // At 30 fps and 10 slots/s the frames sit at fixed phases of the slots, which leaves the readout
        // weakly observable when it is close to a frame period; the edge timing (above) is what counts.
        if (readout <= 0.025)
            CHECK(std::abs(clock.model.readout - readout) < 0.003, "readout %.1f ms vs %.1f", clock.model.readout * 1000,
                  readout * 1000);
    }
    return ok;
}


// ---------------------------------------------------------------- decoder

// A colour model like the camera's: hue rays out of grey, long along the ray.
ColourModel test_colour_model() {
    ColourModel m;
    const double hue[3] = {-20 * DEG, -172 * DEG, 115 * DEG};
    for (int c = 0; c < 3; c++) {
        double ux = std::cos(hue[c]), uy = std::sin(hue[c]), sa = 15, sp = 4;
        ColourModel::Gauss g;
        g.mx = 128 + 60 * ux;
        g.my = 128 + 60 * uy;
        g.cxx = sa * sa * ux * ux + sp * sp * uy * uy;
        g.cyy = sa * sa * uy * uy + sp * sp * ux * ux;
        g.cxy = (sa * sa - sp * sp) * ux * uy;
        m.rgb[c] = g;
    }
    m.grey = {128, 128, 16, 0, 16};
    m.valid = true;
    return m;
}

std::array<float, 2> chroma_of(int c, double sat, Rnd &R, double noise = 3) {
    const double hue[3] = {-20 * DEG, -172 * DEG, 115 * DEG};
    double h = hue[c] + 2 * DEG * R.n();
    return {float(128 + sat * std::cos(h) + noise * R.n()), float(128 + sat * std::sin(h) + noise * R.n())};
}

// Feeds a simulated spot to a track for `secs` seconds at 30 fps; colour_at(t) gives the chroma.
// Returns the time of the first successful decode (or -1) and the last decode result.
template <class F>
double run_track(Track &tr, const LitCodes &lit, double secs, F chroma_at, DecodeOut &last, int &decoded_led,
                 const ColourClassifier &cc) {
    const double slot = 0.1, e = 0.001;
    std::vector<float> scratch;
    double t_dec = -1;
    decoded_led = 0;
    for (int f = 0; f < int(secs * 30); f++) {
        double t = 0.0123 + f / 30.0;
        double ph = (t + e / 2) / slot;
        double frac = (ph - std::floor(ph)) * slot;
        bool clean = frac > GUARD_LO + e / 2 && slot - frac > GUARD_HI + e / 2;
        long long abs = (long long)std::floor(ph);
        if (clean) {
            std::array<float, 2> c = chroma_at(t);
            SpotColour sc;
            cc.eval(c[0], c[1], sc);
            Decoder::add(tr, abs, sc.l, sc.w, sc.off);
        }
        if (tr.ev_last_abs != LLONG_MIN && tr.ev_last_abs != tr.attempt_abs) {
            tr.attempt_abs = tr.ev_last_abs;
            bool ok = Decoder::decode(tr, lit, last, scratch);
            if (ok && t_dec < 0) {
                t_dec = t;
                decoded_led = last.best;
            }
        }
    }
    return t_dec;
}

bool test_decoder() {
    bool ok = true;
    livetools::Plan plan = livetools::load_plan(plan_path());
    const Config &cfg = plan.cfg;
    // 400 lit LEDs with unique codes.
    std::vector<char> lit(cfg.n_leds, 0);
    std::vector<char> used(729, 0);
    int nl = 0;
    for (int i = 0; i < cfg.n_leds && nl < 400; i++)
        if (!used[cfg.code_index[i]]) {
            used[cfg.code_index[i]] = 1;
            lit[i] = 1;
            nl++;
        }
    LitCodes lc;
    lc.build(lit, cfg.codes);
    ColourClassifier cc;
    cc.set(test_colour_model());
    Rnd R(7);
    auto colour_of = [&](int id, double t) {
        long long k = (long long)std::floor(t / 0.1);
        int s = pmod(k, CODE_PERIOD);
        return s < CODE_SYNC ? s : int(cfg.codes[id - 1][s - CODE_SYNC]);
    };
    // 1. Clean tracks decode, correctly, within two cycles (3 s).
    int good = 0, wrong = 0, late = 0;
    double worst = 0;
    for (int trial = 0; trial < 60; trial++) {
        int id = lc.ids[R.below(int(lc.ids.size()))];
        double sat = R.u(25, 80);
        Track tr;
        DecodeOut d;
        int led;
        double td = run_track(tr, lc, 4.5, [&](double t) { return chroma_of(colour_of(id, t), sat, R); }, d, led, cc);
        if (td < 0 || td > 3.0) late++;
        else if (led != id) wrong++;
        else good++;
        if (td > 0) worst = std::max(worst, td);
    }
    printf("    clean tracks: %d decoded right, %d wrong, %d not within 3 s (slowest %.2f s)\n", good, wrong, late, worst);
    CHECK(wrong == 0, "%d wrong decodes", wrong);
    CHECK(late == 0, "%d tracks not decoded within two cycles", late);
    // 2. Merged blobs (two LEDs, equal brightness, one spot) never decode; they look merged.
    int decoded = 0, flagged = 0;
    const int pairs = 60;
    for (int trial = 0; trial < pairs; trial++) {
        int a = lc.ids[R.below(int(lc.ids.size()))], b = a;
        while (b == a) b = lc.ids[R.below(int(lc.ids.size()))];
        double sat = R.u(30, 80);
        Track tr;
        DecodeOut d;
        int led;
        auto mix = [&](double t) {
            std::array<float, 2> ca = chroma_of(colour_of(a, t), sat, R, 0), cb = chroma_of(colour_of(b, t), sat, R, 0);
            return std::array<float, 2>{float((ca[0] + cb[0]) / 2 + 3 * R.n()), float((ca[1] + cb[1]) / 2 + 3 * R.n())};
        };
        double td = run_track(tr, lc, 9.0, mix, d, led, cc);
        if (td >= 0) decoded++;
        if (getenv("LIVE_TEST_VERBOSE")) {
            int dab = 0;
            for (int j = 0; j < CODE_DATA; j++) dab += cfg.codes[a - 1][j] != cfg.codes[b - 1][j];
            printf("      pair %d/%d d=%d sat %.0f: decoded %d at %.2f s as %d (%s), final best %d second %d margin %.1f\n", a, b,
                   dab, sat, int(td >= 0), td, led, led == a ? "A" : led == b ? "B" : "other", d.best, d.second, d.margin);
        }
        if (Decoder::merged(d, 270)) flagged++;
    }
    printf("    merged blobs: %d of %d decoded, %d flagged merged\n", decoded, pairs, flagged);
    CHECK(decoded == 0, "%d merged blobs decoded", decoded);
    CHECK(flagged >= pairs * 9 / 10, "only %d of %d merged blobs flagged", flagged, pairs);
    // 3. Grey spots (noise, no chroma) give no evidence.
    {
        Track tr;
        DecodeOut d;
        int led;
        double td = run_track(tr, lc, 6.0, [&](double) { return std::array<float, 2>{float(128 + 3 * R.n()), float(128 + 3 * R.n())}; },
                              d, led, cc);
        double emax = 0;
        for (const SlotEv &e : tr.ev)
            if (e.abs != LLONG_MIN) emax = std::max(emax, double(e.w));
        printf("    grey track: decoded %d, data slots with evidence %d, max slot weight %.3f\n", td >= 0, d.slots, emax);
        CHECK(td < 0, "a grey track decoded");
        CHECK(d.slots == 0 && emax < 0.2, "grey spots gave evidence (slots %d, weight %.2f)", d.slots, emax);
    }
    return ok;
}

// ---------------------------------------------------------------- geometry

bool test_geometry() {
    bool ok = true;
    Rnd R(11);
    Intrinsics K;
    K.f = 1300;
    K.k1 = 0.02;
    std::vector<Vec3> X;
    for (int i = 0; i < 80; i++) X.push_back(Vec3(R.u(-0.8, 0.8), R.u(-0.6, 0.6), R.u(2.0, 3.5)));
    std::vector<Pose> cams;
    for (int c = 0; c < 6; c++) {
        Pose p;
        p.R = m3d::exp_so3(Vec3(R.n(), R.n(), R.n()) * 0.08);
        p.t = Vec3(R.u(-0.4, 0.4), R.u(-0.2, 0.2), R.u(-0.2, 0.2));
        cams.push_back(p);
    }
    auto px = [&](const Pose &p, const Vec3 &x) {
        Vec2 q;
        K.project(p.to_cam(x), q);
        return q;
    };
    // PnP from a rough prediction, and from seed rotations with 20 % outliers.
    double worst_r = 0, worst_t = 0;
    for (int c = 0; c < 6; c++) {
        for (int mode = 0; mode < 2; mode++) {
            std::vector<PoseCorr> corr;
            for (size_t i = 0; i < X.size(); i++) {
                Vec2 q = px(cams[c], X[i]);
                if (mode == 1 && i % 5 == 0) q = Vec2(R.u(0, 1920), R.u(0, 1440));
                corr.push_back({X[i], q, K.normalized(q.x(), q.y()), int(i) + 1, int(i), true});
            }
            Pose pred = cams[c];
            pred.R = m3d::exp_so3(Vec3(0.03, -0.02, 0.04)) * pred.R;
            pred.t += Vec3(0.05, -0.03, 0.04);
            std::vector<Mat3> seeds{m3d::exp_so3(Vec3(0.02, 0.01, -0.02)) * cams[c].R};
            PoseOut out;
            m3d::Rng rng(3 + c);
            bool okp = estimate_pose(K, corr, mode == 0 ? &pred : nullptr, seeds, rng, out);
            double er = m3d::log_so3(out.pose.R * cams[c].R.transpose()).norm();
            double et = (out.pose.t - cams[c].t).norm() / std::max(1e-9, cams[c].t.norm());
            worst_r = std::max(worst_r, er);
            worst_t = std::max(worst_t, et);
            CHECK(okp && er < 1e-3 && et < 1e-3, "pose cam %d mode %d: rot %.2e, t %.2e (ok %d, inliers %d)", c, mode, er,
                  et, int(okp), out.inliers);
        }
    }
    printf("    PnP: worst rotation error %.2e rad, translation %.2e relative\n", worst_r, worst_t);
    // Triangulation from the six views.
    double worst_x = 0;
    for (size_t i = 0; i < X.size(); i++) {
        std::vector<Vec2> xy;
        for (const Pose &p : cams) xy.push_back(px(p, X[i]));
        TriOut o;
        bool okt = triangulate_led(K, cams, xy, false, o);
        double e = (o.X - X[i]).norm() / X[i].norm();
        worst_x = std::max(worst_x, e);
        CHECK(okt && e < 1e-3, "point %zu: error %.2e (ok %d)", i, e, int(okt));
    }
    printf("    triangulation: worst relative error %.2e\n", worst_x);
    // Bundle adjustment from perturbed cameras and points (two cameras fixed: the gauge).
    {
        BAProblem p;
        p.K = K;
        for (size_t c = 0; c < cams.size(); c++) {
            Pose q = cams[c];
            if (c >= 2) {
                q.R = m3d::exp_so3(Vec3(R.n(), R.n(), R.n()) * 0.01) * q.R;
                q.t += Vec3(R.n(), R.n(), R.n()) * 0.02;
            }
            p.cams.push_back(q);
            p.cam_fixed.push_back(c < 2);
        }
        for (size_t i = 0; i < X.size(); i++) {
            p.pts.push_back(X[i] + Vec3(R.n(), R.n(), R.n()) * 0.02);
            for (size_t c = 0; c < cams.size(); c++) p.obs.push_back({int(c), int(i), px(cams[c], X[i]), 1.0f});
        }
        p.max_iter = 50;
        BAResult r;
        bundle_adjust(p, r);
        double ex = 0;
        for (size_t i = 0; i < X.size(); i++) ex = std::max(ex, (p.pts[i] - X[i]).norm() / X[i].norm());
        double med = median_of(r.res);
        printf("    bundle adjustment: %d iterations, median residual %.2e px, worst point error %.2e\n", r.iterations,
               med, ex);
        CHECK(med < 1e-3 && ex < 1e-3, "BA did not converge (median %.2e px, point %.2e)", med, ex);
    }
    // Two-view start (up to scale).
    {
        std::vector<BootTrack> bt;
        for (size_t i = 0; i < X.size(); i++) {
            BootTrack b;
            b.led = int(i) + 1;
            b.obs.push_back({0, px(cams[0], X[i])});
            b.obs.push_back({10, px(cams[3], X[i])});
            bt.push_back(b);
        }
        BootOut bo;
        m3d::Rng rng(5);
        bool okb = two_view_init(K, bt, 10, {0}, rng, bo, 30, 1.0);
        // Relative pose of camera 3 w.r.t. camera 0.
        Mat3 Rrel = cams[3].R * cams[0].R.transpose();
        Vec3 trel = cams[3].t - Rrel * cams[0].t;
        double er = okb ? m3d::log_so3(bo.pb.R * Rrel.transpose()).norm() : 1;
        double et = okb ? (bo.pb.t.normalized() - trel.normalized()).norm() : 1;
        printf("    two-view start: ok %d, %d points, rotation error %.2e, direction error %.2e\n", int(okb),
               int(bo.leds.size()), er, et);
        CHECK(okb && er < 1e-3 && et < 1e-3, "two-view start failed");
    }
    return ok;
}

// ---------------------------------------------------------------- planner

bool test_planner() {
    bool ok = true;
    livetools::Plan plan = livetools::load_plan(plan_path());
    const Config &cfg = plan.cfg;
    const int N = cfg.n_leds;
    Planner pl;
    pl.configure(N, 600, cfg.code_index, 2026);
    pl.start(0);
    Rnd R(3);
    std::vector<PlannerLed> leds(N);
    for (int i = 0; i < N; i++) leds[i].X = Vec3(R.u(-1, 1), R.u(-1, 1), R.u(0, 2));
    std::vector<double> last_lit(N, -1);
    int changes = 0, max_lit = 0;
    size_t max_anchors = 0;
    int bad_code = 0, bad_off = 0, bad_anchor = 0;
    int ver = pl.version;
    std::vector<int> pages_seen;
    for (double t = 0; t < 400; t += 0.5) {
        PlannerIn in;
        in.now = t;
        in.map_ready = t >= 5;
        in.walk_complete = t >= 200;
        in.leds = leds;
        pl.tick(in);
        if (pl.version != ver) {
            ver = pl.version;
            changes++;
            // Checks at every change of the lit set.
            std::vector<int> seen_code(729 * 3, 0);
            int n = 0;
            for (int i = 0; i < N; i++) {
                if (!pl.lit[i]) continue;
                n++;
                if (seen_code[cfg.code_index[i]]++) bad_code++;
                bool anchor = std::binary_search(pl.anchors.begin(), pl.anchors.end(), i + 1);
                if (leds[i].state == 2 && !anchor) bad_off++;
                last_lit[i] = t;
            }
            for (int a : pl.anchors)
                if (leds[a - 1].state != 2) bad_anchor++;
            max_lit = std::max(max_lit, n);
            max_anchors = std::max(max_anchors, pl.anchors.size());
            pages_seen.push_back(pl.pages);
        }
        // Mapping progress: lit LEDs get mapped now and then.
        if (t >= 5)
            for (int i = 0; i < N; i++)
                if (pl.lit[i] && leds[i].state != 2 && R.u() < 0.03) {
                    leds[i].state = 2;
                    leds[i].anchor_loose = true;
                    leds[i].anchor_ok = R.u() < 0.5;
                }
        // Rotation: while mapping, every unmapped LED is lit within pages * 4 s (+ slack).
        if (t >= 20 && t < 200 && std::fmod(t, 10.0) == 0) {
            double horizon = pl.pages * Planner::PAGE_S + 4.5;
            int stale = 0, blocked = 0;
            std::vector<char> acode(729 * 3, 0);
            for (int a2 : pl.anchors) acode[cfg.code_index[a2 - 1]] = 1;
            for (int i = 0; i < N; i++)
                if (leds[i].state != 2 && t - last_lit[i] > horizon) {
                    stale++;
                    blocked += acode[cfg.code_index[i]];
                }
            if (getenv("LIVE_TEST_VERBOSE") && stale)
                printf("      t %.0f: %d stale (%d blocked by an anchor's code), pages %d, anchors %zu\n", t, stale, blocked,
                       pl.pages, pl.anchors.size());
            CHECK(stale <= N / 100, "t %.0f: %d unmapped LEDs not lit for > %.1f s (%d pages)", t, stale, horizon, pl.pages);
        }
    }
    int done = 0;
    for (const PlannerLed &l : leds) done += l.state == 2;
    printf("    planner: %d lit-set changes, max lit %d, max anchors %zu, %d mapped, final phase %d, finish %d\n", changes,
           max_lit, max_anchors, done, int(pl.phase), int(pl.want_finish));
    CHECK(bad_code == 0, "%d code words lit twice", bad_code);
    CHECK(bad_off == 0, "%d mapped non-anchors lit", bad_off);
    CHECK(bad_anchor == 0, "%d anchors not mapped", bad_anchor);
    CHECK(max_anchors <= 120, "%zu anchors", max_anchors);
    CHECK(max_lit <= 600, "%d lit", max_lit);
    // Baseline: the code plan is the 2000-LED plan, where this run maps every
    // LED after exactly 40 lit-set changes (the old 1600-LED plan needed > 40). Rotation is what counts.
    CHECK(changes >= 30, "pages did not rotate (%d changes)", changes);
    return ok;
}

// ---------------------------------------------------------------- litmask

bool test_litmask() {
    bool ok = true;
    Rnd R(9);
    for (int n : {0, 1, 7, 8, 9, 15, 16, 17, 23, 24, 25, 399, 400, 401, 1600, 1601}) {
        for (int trial = 0; trial < 20; trial++) {
            std::vector<uint8_t> bits((n + 7) / 8, 0);
            std::vector<char> want(n + 1, 0);
            for (int id = 1; id <= n; id++)
                if (R.u() < (trial % 3 == 0 ? 0.5 : trial % 3 == 1 ? 0.05 : 0.95)) {
                    lit_set(bits, id, true);
                    want[id] = 1;
                }
            std::string cmd = encode_lit(bits);
            std::vector<uint8_t> back;
            bool okd = decode_lit(cmd, back);
            CHECK(okd && cmd[0] == 'M', "decode failed for n %d", n);
            int bad = 0;
            for (int id = 1; id <= n; id++) bad += lit_has(back, id) != (want[id] != 0);
            CHECK(bad == 0, "n %d: %d bits differ", n, bad);
            CHECK(back.size() == bits.size(), "n %d: %zu bytes back, %zu sent", n, back.size(), bits.size());
            CHECK((cmd.size() - 1) % 4 == 0, "n %d: base64 not padded (%zu)", n, cmd.size() - 1);
        }
    }
    std::vector<uint8_t> out;
    CHECK(!decode_lit("X123", out), "accepted a non-M command");
    CHECK(!decode_lit("M!!!!", out), "accepted bad base64");
    // Known vector: LEDs 1 and 9 -> bytes 0x01 0x01 -> "AQE=".
    std::vector<uint8_t> two(2, 0);
    lit_set(two, 1, true);
    lit_set(two, 9, true);
    CHECK(encode_lit(two) == "MAQE=", "encode_lit gave %s", encode_lit(two).c_str());
    return ok;
}


// ---------------------------------------------------------------- API lifecycle

bool test_api() {
    bool ok = true;
    livetools::Plan plan = livetools::load_plan(plan_path(), 400);
    for (int threaded = 0; threaded < 2; threaded++) {
        engine_options().synchronous = !threaded;
        engine_options().verbose = false;
        Config cfg = plan.cfg;
        cfg.led_spacing_m = 0.1;
        Engine e(cfg);
        // start() before any frame or timestamp.
        e.start();
        std::vector<std::string> c = e.take_commands();
        std::vector<Phrase> ph = e.take_phrases();
        CHECK(c.size() == 3 && c[0] == "V2" && c[1][0] == 'M' && c[2] == "K10", "start commands: %zu", c.size());
        CHECK(ph.size() == 2 && ph[0] == Phrase::Ready && ph[1] == Phrase::WalkLeft, "start phrases: %zu", ph.size());
        std::vector<uint8_t> bits;
        int lit = 0;
        if (c.size() >= 2 && decode_lit(c[1], bits))
            for (int id = 1; id <= cfg.n_leds; id++) lit += lit_has(bits, id);
        CHECK(lit > 100 && lit <= cfg.max_lit, "first page: %d LEDs", lit);
        // Frames arrive (no spots) with real timestamps; V and K are acknowledged, the M fails.
        for (int k = 0; k < 90; k++) {
            double t = 200000.0 + k / 30.0;
            if (k == 3) {
                e.command_done(t, c[0], "Level 2");
                e.command_failed(c[1]);
                e.command_done(t, c[2], "Code: n LEDs, 10.0 Hz, level 2");
            }
            e.frame(t, 0.001, nullptr, 0);
            if (threaded) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        std::vector<std::string> c2 = e.take_commands();
        std::vector<Phrase> ph2 = e.take_phrases();
        CHECK(c2.size() == 1 && c2[0] == c[1], "the failed M was not re-issued exactly once (%zu commands)", c2.size());
        for (Phrase p : ph2) CHECK(p != Phrase::Ready && p != Phrase::WalkLeft, "start phrase repeated");
        if (!c2.empty()) e.command_done(200003.0, c2[0], "Set: n LEDs");
        for (int k = 90; k < 120; k++) {
            e.frame(200000.0 + k / 30.0, 0.001, nullptr, 0);
            if (threaded) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        CHECK(e.take_commands().empty(), "commands without a reason");
        Snapshot s = e.snapshot();
        CHECK(s.phase == Phase::Bootstrap, "phase %d", int(s.phase));
        CHECK(s.lit == lit, "snapshot lit %d vs %d", s.lit, lit);
        CHECK(s.total == cfg.n_leds && int(s.leds.size()) == cfg.n_leds, "snapshot size");
        // finish() without a map, twice; export parses.
        e.finish();
        e.finish();
        s = e.snapshot();
        CHECK(s.phase == Phase::Finished, "phase after finish %d", int(s.phase));
        std::string j = e.export_json();
        bool parsed = true;
        try {
            m3d::Json js = m3d::Json::parse(j);
            CHECK(js.has("leds") && js.has("status") && js.has("sigma") && js.has("scale_m") && js.has("missing") &&
                      js.has("total") && js.has("median_error_px") && js.has("focal_px") && js.has("k1"),
                  "export misses keys");
        } catch (const std::exception &ex) {
            parsed = false;
        }
        CHECK(parsed, "export_json does not parse");
        // Frames after finish are ignored.
        e.frame(200010.0, 0.001, nullptr, 0);
    }
    engine_options().synchronous = false;
    return ok;
}

// ---------------------------------------------------------------- registry

struct Test {
    const char *name;
    std::function<bool()> fn;
};

}  // namespace

int main(int argc, char **argv) {
    std::vector<Test> tests = {
        {"timing", test_timing},     {"decoder", test_decoder}, {"geometry", test_geometry},
        {"planner", test_planner},   {"litmask", test_litmask}, {"api", test_api},
    };
    const char *filter = argc > 1 ? argv[1] : "";
    int run = 0, bad = 0;
    for (const Test &t : tests) {
        if (*filter && !strstr(t.name, filter)) continue;
        printf("[ RUN  ] %s\n", t.name);
        fflush(stdout);
        bool ok = t.fn();
        printf("[ %s ] %s\n", ok ? " OK " : "FAIL", t.name);
        run++;
        bad += !ok;
    }
    printf("%d tests, %d failed\n", run, bad);
    (void)failures;
    return bad ? 1 : 0;
}
