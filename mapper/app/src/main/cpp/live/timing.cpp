#include "timing.hpp"

#include <Eigen/Dense>

#include <cmath>

namespace live {

namespace {
constexpr double LOCK_SCORE = 0.55;   // hit rate needed to trust a fit (chance is 1/3)
constexpr int LOCK_N = 150;
constexpr double COARSE_S = 3.0;      // seconds of spots for the first (coarse) search
constexpr double WINDOW_S = 4.5;      // refinement window
}  // namespace

double TimingFit::score(const std::vector<TSample> &S, double t0, double slot, double readout, int period, int *nout) {
    int n = 0, hit = 0;
    const double inv = 1.0 / slot;
    for (const TSample &s : S) {
        double ph = (s.ts + readout * s.yr - t0) * inv;
        double fl = std::floor(ph);
        double frac = (ph - fl) * slot;
        if (!(frac > GUARD_LO + s.half && slot - frac > GUARD_HI + s.half)) continue;
        int k = pmod((long long)fl, period);
        if (k < CODE_SYNC) {
            n++;
            hit += k == s.cls;
        }
    }
    if (nout) *nout = n;
    return n > 50 ? double(hit) / n : 0.0;
}

// decode.cpp's coarse_scores: the score of every candidate t0 = tref + k * step at once. Each spot
// is clean and in sync slot s for one interval of k per cycle, so it adds to difference arrays.
static void coarse_scores(const std::vector<TSample> &S, double tref, double slot, double readout, int period,
                          double step, int K, std::vector<double> &out) {
    std::vector<int> dn(K + 1, 0), dh(K + 1, 0);
    const double d = step / slot, P = period;
    auto add = [&](int k0, int k1, bool hit) {
        k0 = std::max(k0, 0);
        k1 = std::min(k1, K - 1);
        if (k0 > k1) return;
        dn[k0]++;
        dn[k1 + 1]--;
        if (hit) { dh[k0]++; dh[k1 + 1]--; }
    };
    const int jmax = int(std::ceil(K * d / P)) + 1;
    for (const TSample &s : S) {
        double lo = (GUARD_LO + s.half) / slot, hi = 1 - (GUARD_HI + s.half) / slot;
        if (lo >= hi) continue;
        double u = (s.ts + readout * s.yr - tref) / slot;
        for (int q = 0; q < CODE_SYNC; q++) {
            double w = std::fmod(u - q - lo, P);
            if (w < 0) w += P;
            for (int j = -1; j <= jmax; j++) {
                double a = (w - (hi - lo) + j * P) / d, b = (w + j * P) / d;
                add(int(std::floor(a)) + 1, int(std::ceil(b)) - 1, q == s.cls);
            }
        }
    }
    out.resize(K);
    int n = 0, h = 0;
    for (int k = 0; k < K; k++) {
        n += dn[k];
        h += dh[k];
        out[k] = n > 50 ? double(h) / n : 0.0;
    }
}

bool TimingFit::coarse(const std::vector<TSample> &S, double slot, int period, double t_lo, double span, double &t0,
                       double &readout, double &best) {
    const double step = 0.002;
    const int K = std::max(1, int(std::ceil(span / step - 1e-9)));
    best = -1;
    std::vector<double> sc;
    for (int r = 0; r < 10; r++) {
        coarse_scores(S, t_lo, slot, r * 0.004, period, step, K, sc);
        int k = int(std::max_element(sc.begin(), sc.end()) - sc.begin());
        if (sc[k] > best) {
            best = sc[k];
            t0 = t_lo + k * step;
            readout = r * 0.004;
        }
    }
    return best > 0;
}

// Centre of the plateau of near-best scores around the best candidate.
static int plateau_centre(const std::vector<double> &sc, double tol, int &lo_out, int &hi_out) {
    int b = int(std::max_element(sc.begin(), sc.end()) - sc.begin());
    int lo = b, hi = b;
    while (lo > 0 && sc[lo - 1] >= sc[b] - tol) lo--;
    while (hi + 1 < int(sc.size()) && sc[hi + 1] >= sc[b] - tol) hi++;
    lo_out = lo;
    hi_out = hi;
    return (lo + hi) / 2;
}

bool TimingFit::edge_fit(const std::vector<TSample> &S, double &t0, double slot, double &readout, int period,
                         double *cov) {
    struct E {
        float d, y;   // offset from the model's edge (s), row - 0.5
        bool sw;      // shows the new colour
    };
    std::vector<E> es;
    es.reserve(S.size() / 8);
    const double win = 0.03;
    for (const TSample &s : S) {
        double ph = (s.ts + readout * s.yr - t0) / slot;
        double fl = std::floor(ph), frac = (ph - fl) * slot;
        int k = pmod((long long)fl, period);
        int old_c, new_c;
        double d;
        if (k == 1 && frac < win) { old_c = 0; new_c = 1; d = frac; }
        else if (k == 0 && frac > slot - win) { old_c = 0; new_c = 1; d = frac - slot; }
        else if (k == 2 && frac < win) { old_c = 1; new_c = 2; d = frac; }
        else if (k == 1 && frac > slot - win) { old_c = 1; new_c = 2; d = frac - slot; }
        else continue;
        // The exposure itself smears the switch over e: use its middle.
        if (s.cls == new_c) es.push_back({float(d), s.yr - 0.5f, true});
        else if (s.cls == old_c) es.push_back({float(d), s.yr - 0.5f, false});
    }
    if (es.size() < 200) return false;
    const double eps = 0.05, D = SPREAD;
    const double lp1 = std::log(1 - eps), lp0 = std::log(eps);
    auto ll = [&](double a, double b) {
        double s = 0;
        for (const E &e : es) {
            double x = (e.d + a + b * e.y) / D;
            double p = x <= 0 ? eps : x >= 1 ? 1 - eps : eps + (1 - 2 * eps) * x;
            s += e.sw ? (x <= 0 ? lp0 : x >= 1 ? lp1 : std::log(p)) : (x <= 0 ? lp1 : x >= 1 ? lp0 : std::log(1 - p));
        }
        return s;
    };
    // Offsets up to +-20 ms; the readout over its physical range (0-40 ms, absolute: searching
    // relative to the start could walk into an alias of the 3-frames-per-slot sampling).
    double ba = 0, bb = 0, best = -INF;
    const double b_lo = -readout, b_hi = 0.040 - readout;
    for (int i = -20; i <= 20; i++)
        for (double b = b_lo; b <= b_hi + 1e-9; b += 0.002) {
            double v = ll(i * 0.001, b);
            if (v > best) { best = v; ba = i * 0.001; bb = b; }
        }
    double ca = ba, cb = bb;
    for (int i = -4; i <= 4; i++)
        for (int j = -4; j <= 4; j++) {
            double a = ca + i * 0.00025, b = clampd(cb + j * 0.0005, b_lo, b_hi);
            double v = ll(a, b);
            if (v > best) { best = v; ba = a; bb = b; }
        }
    if (cov) {
        // Curvature of the log-likelihood at the optimum -> covariance of (a, b), then of
        // (mid-row edge = t0 - a - readout / 2 + ..., readout + b): var_m = var_a, cov = -cov_ab.
        const double ha = 0.0005, hb = 0.002;
        double f0 = ll(ba, bb);
        double faa = (ll(ba + ha, bb) - 2 * f0 + ll(ba - ha, bb)) / (ha * ha);
        double fbb = (ll(ba, bb + hb) - 2 * f0 + ll(ba, bb - hb)) / (hb * hb);
        double fab = (ll(ba + ha, bb + hb) - ll(ba + ha, bb - hb) - ll(ba - ha, bb + hb) + ll(ba - ha, bb - hb)) /
                     (4 * ha * hb);
        Eigen::Matrix2d H;
        H << -faa, -fab, -fab, -fbb;
        // Keep it positive definite and not over-confident (the ramp model is only a model).
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(H);
        Eigen::Vector2d ev = es.eigenvalues().cwiseMax(1.0 / (0.03 * 0.03)).cwiseMin(1.0 / (0.0003 * 0.0003));
        Eigen::Matrix2d C = es.eigenvectors() * ev.cwiseInverse().asDiagonal() * es.eigenvectors().transpose();
        cov[0] = C(0, 0);
        cov[1] = -C(0, 1);
        cov[2] = C(1, 1);
    }
    // A readout on the search bound is an alias or no information at all: say so.
    if (cov && (bb <= b_lo + 0.0005 || bb >= b_hi - 0.0005)) {
        cov[0] = 0.005 * 0.005;
        cov[1] = 0;
        cov[2] = 1.0;
    }
    // Ramp start at d = -a - b (yr - 0.5): readout' = readout + b, t0' = t0 - a + b / 2.
    t0 = t0 - ba + 0.5 * bb;
    readout = readout + bb;
    return true;
}

double TimingFit::refine(const std::vector<TSample> &S, double &t0, double slot, double &readout, int period,
                         bool plateau) {
    std::vector<double> sc;
    for (int it = 0; it < (plateau ? 2 : 0); it++) {
        const int N = 49;
        sc.resize(N);
        for (int k = 0; k < N; k++) sc[k] = score(S, t0 - 0.006 + k * 0.00025, slot, readout, period);
        int lo, hi;
        int c = plateau_centre(sc, 0.003, lo, hi);
        // A plateau at the search edge: move there and search again next time round.
        t0 = t0 - 0.006 + c * 0.00025;
        const int M = 13;
        sc.resize(M);
        double r0 = readout;
        for (int k = 0; k < M; k++) {
            double r = r0 - 0.006 + k * 0.001;
            sc[k] = (r < 0 || r > 0.034) ? -1 : score(S, t0, slot, r, period);
        }
        c = plateau_centre(sc, 0.003, lo, hi);
        readout = clampd(r0 - 0.006 + c * 0.001, 0, 0.034);
    }
    edge_fit(S, t0, slot, readout, period);
    readout = clampd(readout, 0, 0.034);
    return score(S, t0, slot, readout, period);
}

namespace {
constexpr double READOUT_PRIOR = 0.020, READOUT_SIGMA = 0.010;   // s
constexpr double DRIFT_SIGMA = 40e-6;                             // ESP32 crystal
}  // namespace

// ---- SlotClock

void SlotClock::configure(double hz, double H) {
    H_ = H;
    slot_nom_ = std::round(1000.0 / hz) / 1000.0;   // the firmware counts whole milliseconds
    model = TimingModel();
    model.slot = slot_nom_;
}

void SlotClock::code_started(double t_ack) {
    t_ack_ = t_ack;
    // A K may or may not restart a running code: without a model, search around it; with one,
    // check 3 s later whether a code started at this K explains the spots better.
    if (!model.valid) next_fit_ = t_ack + COARSE_S + 0.05;
    else verify_at_ = t_ack + COARSE_S + 0.05;
}

void SlotClock::prune(double now) {
    if (t_first_ < 0 && !samples_.empty()) t_first_ = samples_.front().ts;
    double keep = now - 6.0;
    if (!model.valid && t_ack_ > 0 && now < t_ack_ + 8.0) keep = std::min(keep, t_ack_ - 0.3);
    while (!samples_.empty() && samples_.front().ts < keep) samples_.pop_front();
}

bool SlotClock::prepare(double now, Job &job) {
    if (model.valid && verify_at_ > 0 && now >= verify_at_) {
        verify_at_ = -1;
        job = Job();
        job.now = now;
        job.in = model;
        job.coarse = true;
        job.verify = true;
        job.t_ack = t_ack_;
        for (const TSample &s : samples_)
            if (s.ts >= t_ack_ - 0.1 && s.ts <= now) job.S.push_back(s);
        return true;
    }
    if (now < next_fit_) return false;
    double start = t_ack_ > 0 ? t_ack_ : t_first_;
    if (start < 0) return false;
    job = Job();
    job.now = now;
    job.in = model;
    job.coarse = !model.valid;
    double from;
    if (job.coarse) {
        // The first 3 s after the code start; later attempts use the latest window.
        if (now < start + COARSE_S) {
            next_fit_ = start + COARSE_S + 0.05;
            return false;
        }
        from = (now - start < COARSE_S + 2.0) ? start - 0.1 : now - WINDOW_S;
        job.t_ack = (t_ack_ > 0 && now - t_ack_ < 30) ? t_ack_ : -1;
    } else {
        from = now - WINDOW_S;
    }
    job.S.reserve(samples_.size());
    for (const TSample &s : samples_)
        if (s.ts >= from && s.ts <= now) job.S.push_back(s);
    next_fit_ = now + model.slot * model.period;   // once per cycle
    return true;
}

void SlotClock::run(Job &job, double slot_nom) {
    job.out = job.in;
    const int P = job.in.period;
    if (job.S.size() < 300) {
        job.out.score = 0;
        job.n = 0;
        return;
    }
    if (job.coarse) {
        double t_lo = job.S.front().ts, t0f = 0, rf = 0, bf = -1;
        if (job.t_ack > 0) t_lo = job.t_ack - 0.25;
        if (job.verify) {
            // The current model on the same spots.
            job.in_score = TimingFit::score(job.S, job.in.t0, job.in.slot, job.in.readout, P);
        }
        if (!job.verify) TimingFit::coarse(job.S, slot_nom, P, t_lo, slot_nom * P, t0f, rf, bf);
        double t0 = t0f, r = rf;
        if (job.t_ack > 0) {
            double t0n = 0, rn = 0, bn = -1;
            TimingFit::coarse(job.S, slot_nom, P, job.t_ack - 0.25, 0.5, t0n, rn, bn);
            // Prefer the start the K reply says unless the whole cycle has a clearly better one.
            if (job.verify || bn >= bf - 0.03) { t0 = t0n; r = rn; }
        }
        double sc = TimingFit::refine(job.S, t0, slot_nom, r, P);
        job.edge = TimingFit::edge_fit(job.S, t0, slot_nom, r, P, job.cov);
        r = clampd(r, 0, 0.034);
        if (job.edge) sc = TimingFit::score(job.S, t0, slot_nom, r, P);
        int n = 0;
        TimingFit::score(job.S, t0, slot_nom, r, P, &n);
        job.out.t0 = t0;
        job.out.slot = slot_nom;
        job.out.readout = r;
        job.out.score = sc;
        job.n = n;
        job.out.valid = sc >= LOCK_SCORE && n >= LOCK_N;
    } else {
        double t0 = job.in.t0, r = job.in.readout;
        job.edge = TimingFit::edge_fit(job.S, t0, job.in.slot, r, P, job.cov);
        int n = 0;
        double sc = TimingFit::score(job.S, t0, job.in.slot, r, P, &n);
        job.out.t0 = t0;
        job.out.readout = r;
        job.out.score = sc;
        job.n = n;
    }
}

void SlotClock::apply(const Job &job) {
    fits_++;
    // Every window measures a slot edge (for the middle image row) and the readout, with their
    // covariance; a generalised least-squares line through the windows over minutes gives t0, the
    // slot length (ESP32 drift) and the readout, with priors on the drift (+-40 ppm) and the
    // readout (20 +- 10 ms) so a short stretch cannot run away.
    if (job.verify) {
        // Adopt the restarted code only if it is clearly better than the running model.
        if (!job.out.valid || job.out.score < job.in_score + 0.05) return;
        steps_++;
    }
    if (job.coarse) {
        if (!job.out.valid) return;
        model = job.out;
        bounds_.clear();
        bad_windows_ = 0;
        double tc = job.now - 1.5;
        long long k = (long long)std::llround((tc - model.t0) / model.slot);
        Boundary b{k, model.t0 + k * model.slot - 0.5 * model.readout, model.readout, {1e-6, 0, 1e-4}};
        if (job.edge) std::copy(job.cov, job.cov + 3, b.cov);
        bounds_.push_back(b);
        refit_line();
        return;
    }
    if (!model.valid) return;
    if (job.out.score < LOCK_SCORE || job.n < LOCK_N / 2) {
        if (++bad_windows_ >= 3) {
            model.valid = false;   // lost: search again
            next_fit_ = job.now;
        }
        return;
    }
    bad_windows_ = 0;
    model.score = job.out.score;
    if (!job.edge) return;
    double tc = job.now - WINDOW_S / 2;
    long long k = (long long)std::llround((tc - job.in.t0) / job.in.slot);
    const double m = job.out.t0 + k * job.in.slot - 0.5 * job.out.readout;
    // A step in the code's phase (seen on a real recording: 16 ms at once, the ESP32 or the camera
    // timestamps) shows as three windows in a row far off the model on the same side; drift only
    // moves the edges ~0.3 ms per window and is followed by the line. Start the line anew.
    const double res = m - (model.t0 + k * model.slot - 0.5 * model.readout);
    last_res = res;
    if (std::abs(res) > std::max(0.005, 4 * std::sqrt(job.cov[0]))) {
        step_run_ = (step_run_ != 0 && (step_run_ > 0) == (res > 0)) ? step_run_ + (res > 0 ? 1 : -1) : (res > 0 ? 1 : -1);
    } else if (job.cov[0] < 0.002 * 0.002) {
        step_run_ = 0;   // a precise window on the line
    }
    Boundary nb{k, m, job.out.readout, {job.cov[0], job.cov[1], job.cov[2]}};
    bounds_.push_back(nb);
    if (std::abs(step_run_) >= 3) {
        bounds_.erase(bounds_.begin(), bounds_.end() - 3);
        steps_++;
        step_run_ = 0;
    }
    if (bounds_.size() > 400) bounds_.erase(bounds_.begin());
    refit_line();
}

void SlotClock::refit_line() {
    if (bounds_.empty()) return;
    const double c = bounds_.front().m - bounds_.front().k * slot_nom_;
    // Generalised least squares over the windows: each measured (mid-row edge m, readout r) with
    // its covariance; model m = c + A + d * k * slot_nom - r / 2 ... (A, d, R) = intercept, drift,
    // readout; priors on d and R.
    auto solve = [&](const std::vector<Boundary> &B, Eigen::Vector3d &p) {
        Eigen::Matrix3d A = Eigen::Matrix3d::Zero();
        Eigen::Vector3d b = Eigen::Vector3d::Zero();
        for (const Boundary &q : B) {
            Eigen::Matrix<double, 2, 3> J;
            J << 1.0, q.k * slot_nom_, -0.5, 0.0, 0.0, 1.0;
            // Windows overlap 3x (each spot is in three) and the ramp is only a model: inflate, and
            // floor the variances (1 ms for the edge, 3 ms for the readout).
            Eigen::Matrix2d C;
            C << 3 * q.cov[0] + 0.001 * 0.001, 3 * q.cov[1], 3 * q.cov[1], 3 * q.cov[2] + 0.003 * 0.003;
            Eigen::Matrix2d W = C.inverse();
            // The window's own mid-row edge was measured with its own readout r_w: m_w = edge(0.5).
            Eigen::Vector2d z(q.m - q.k * slot_nom_ - c, q.r);
            A += J.transpose() * W * J;
            b += J.transpose() * W * z;
        }
        A(1, 1) += 1.0 / (DRIFT_SIGMA * DRIFT_SIGMA);
        A(2, 2) += 1.0 / (READOUT_SIGMA * READOUT_SIGMA);
        b(2) += READOUT_PRIOR / (READOUT_SIGMA * READOUT_SIGMA);
        A(0, 0) += 1e-6;
        p = A.ldlt().solve(b);
    };
    Eigen::Vector3d p;
    solve(bounds_, p);
    std::vector<Boundary> keep;
    for (const Boundary &q : bounds_) {
        double res = q.m - q.k * slot_nom_ - c - (p(0) + p(1) * q.k * slot_nom_ - 0.5 * p(2));
        if (std::abs(res) < std::max(0.004, 4 * std::sqrt(q.cov[0]))) keep.push_back(q);
    }
    if (keep.size() >= 3 && keep.size() < bounds_.size()) solve(keep, p);
    const double d = clampd(p(1), -200e-6, 200e-6);
    const double r = clampd(p(2), 0, 0.034);
    model.slot = slot_nom_ * (1 + d);
    model.readout = r;
    // m = t0 + k slot - r/2 on both sides, so t0 = c + A.
    model.t0 = c + p(0);
}

}  // namespace live
