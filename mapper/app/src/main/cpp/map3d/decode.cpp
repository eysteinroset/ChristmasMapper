// Port of mapping/decode.py. Same steps, same constants; the random subsample of the
// timing search is a fixed stride subsample instead, and RANSAC uses its own seeded RNG.
#include "decode.hpp"

#include "rng.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <numeric>
#include <stdexcept>

namespace m3d {

namespace {

constexpr int SYNC = 3;
constexpr double GUARD_LO = 0.014;
constexpr double GUARD_HI = 0.004;
constexpr double EPS = 0.04;
constexpr double MIN_MARGIN = 8.0;
constexpr int MIN_SLOTS = 8;
constexpr int CHUNK_SLOTS = 30;
constexpr double INF = std::numeric_limits<double>::infinity();

inline int pmod(long long a, int p) {
    long long m = a % p;
    return int(m < 0 ? m + p : m);
}

inline long long floordiv(long long a, long long b) {
    long long q = a / b;
    return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q;
}

struct Spots {
    int n = 0;
    std::vector<int> frame;
    std::vector<double> t, exp, x, y, cr, cb;
    std::vector<int> start;   // spots of frame k: [start[k], start[k + 1])
};

Spots make_spots(const Recording &r) {
    Spots s;
    s.n = int(r.spots.size());
    s.frame.resize(s.n);
    s.t.resize(s.n);
    s.exp.resize(s.n);
    s.x.resize(s.n);
    s.y.resize(s.n);
    s.cr.resize(s.n);
    s.cb.resize(s.n);
    s.start.resize(r.frames.size() + 1);
    for (size_t k = 0; k < r.frames.size(); k++) {
        const Frame &f = r.frames[k];
        s.start[k] = f.first;
        for (int i = f.first; i < f.first + f.n; i++) {
            s.frame[i] = int(k);
            s.t[i] = f.t;
            s.exp[i] = f.exp;
            s.x[i] = r.spots[i][0];
            s.y[i] = r.spots[i][1];
            s.cr[i] = r.spots[i][3];
            s.cb[i] = r.spots[i][4];
        }
    }
    s.start[r.frames.size()] = s.n;
    return s;
}

struct Timing {
    double t0, slot, readout;
    int period;
    double phase(double t, double y, double e, double H) const {
        return (t + readout * y / H + e / 2 - t0) / slot;
    }
    bool clean(double ph, double e) const {
        double frac = (ph - std::floor(ph)) * slot;
        return frac > GUARD_LO + e / 2 && slot - frac > GUARD_HI + e / 2;
    }
};

// ---- timing

struct Sample {
    std::vector<double> ts, yr, half;   // t + e/2, y/H, e/2
    std::vector<int> cls;
};

double score(const Sample &S, double t0, double slot, double readout, int period) {
    int n = 0, hit = 0;
    const double inv = 1.0 / slot;
    const size_t m = S.ts.size();
    for (size_t i = 0; i < m; i++) {
        double ph = (S.ts[i] + readout * S.yr[i] - t0) * inv;
        double fl = std::floor(ph);
        double frac = (ph - fl) * slot;
        if (!(frac > GUARD_LO + S.half[i] && slot - frac > GUARD_HI + S.half[i])) continue;
        int s = pmod((long long)fl, period);
        if (s < SYNC) {
            n++;
            hit += s == S.cls[i];
        }
    }
    return (n > 50 ? double(hit) / n : 0.0) - 1.0 / 3;
}

int heuristic_class(double cr, double cb) {
    double red = (cr - 128) - (cb - 128) / 2;
    double green = (128 - cr) + (128 - cb);
    double blue = (cb - 128) - (cr - 128) / 2;
    return red >= green ? (red >= blue ? 0 : 2) : (green >= blue ? 1 : 2);
}

// Coarse search over the cycle start for one readout time: the score of every candidate
// t0 = tref + k * step at once. Each spot is clean and in sync slot s for one interval of k
// per cycle, so it adds to difference arrays instead of being tested K times.
void coarse_scores(const Sample &S, double tref, double slot, double readout, int period, double step, int K,
                   std::vector<double> &out) {
    std::vector<int> dn(K + 1, 0), dh(K + 1, 0);
    const double d = step / slot, P = period;
    auto add = [&](int k0, int k1, bool hit) {   // inclusive range, clamped
        k0 = std::max(k0, 0);
        k1 = std::min(k1, K - 1);
        if (k0 > k1) return;
        dn[k0]++;
        dn[k1 + 1]--;
        if (hit) { dh[k0]++; dh[k1 + 1]--; }
    };
    const int jmax = int(std::ceil(K * d / P)) + 1;
    for (size_t i = 0; i < S.ts.size(); i++) {
        double lo = (GUARD_LO + S.half[i]) / slot, hi = 1 - (GUARD_HI + S.half[i]) / slot;
        if (lo >= hi) continue;
        double u = (S.ts[i] + readout * S.yr[i] - tref) / slot;   // phase at k = 0
        for (int s = 0; s < SYNC; s++) {
            // phase - k d - s - m P in (lo, hi)  <=>  k d in (w - (hi - lo), w) + j P
            double w = std::fmod(u - s - lo, P);
            if (w < 0) w += P;
            for (int j = -1; j <= jmax; j++) {
                double a = (w - (hi - lo) + j * P) / d, b = (w + j * P) / d;
                add(int(std::floor(a)) + 1, int(std::ceil(b)) - 1, s == S.cls[i]);
            }
        }
    }
    out.resize(K);
    int n = 0, h = 0;
    for (int k = 0; k < K; k++) {
        n += dn[k];
        h += dh[k];
        out[k] = (n > 50 ? double(h) / n : 0.0) - 1.0 / 3;
    }
}

// cls: colour class per spot, or empty for the heuristic. start: refine only.
// All spots are used (decode.py uses a random subsample of 40000 to save time).
Timing fit_timing(const Spots &sp, double hz, double H, int period, const std::vector<int> &cls,
                  const Timing *start, double &final_score) {
    const double slot_ms = std::round(1000.0 / hz) / 1000.0;
    const int m = sp.n;
    Sample S;
    S.ts.resize(m);
    S.yr.resize(m);
    S.half.resize(m);
    S.cls.resize(m);
    double tref = INF;
    for (int i = 0; i < m; i++) {
        S.ts[i] = sp.t[i] + sp.exp[i] / 2;
        S.yr[i] = sp.y[i] / H;
        S.half[i] = sp.exp[i] / 2;
        S.cls[i] = cls.empty() ? heuristic_class(sp.cr[i], sp.cb[i]) : cls[i];
        tref = std::min(tref, sp.t[i]);
    }
    double t0, readout, slot;
    if (!start) {
        const int K = int(std::ceil(period * slot_ms / 0.002 - 1e-9));
        double best = -1;
        t0 = tref;
        readout = 0;
        std::vector<double> sc;
        for (int r = 0; r < 10; r++) {
            coarse_scores(S, tref, slot_ms, r * 0.004, period, 0.002, K, sc);
            int k = int(std::max_element(sc.begin(), sc.end()) - sc.begin());
            if (sc[k] > best) { best = sc[k]; t0 = tref + k * 0.002; readout = r * 0.004; }
        }
        slot = slot_ms;
    } else {
        t0 = start->t0;
        readout = start->readout;
        slot = start->slot;
    }
    for (int it = 0; it < 2; it++) {
        double bt = t0, bs = -INF;
        for (int k = 0; k < 13; k++) {
            double c = t0 - 0.003 + k * 0.0005;
            double s = score(S, c, slot, readout, period);
            if (s > bs) { bs = s; bt = c; }
        }
        t0 = bt;
        double br = readout;
        bs = -INF;
        for (int k = 0; k < 9; k++) {
            double r = std::max(0.0, readout - 0.004 + k * 0.001);
            double s = score(S, t0, slot, r, period);
            if (s > bs) { bs = s; br = r; }
        }
        readout = br;
        double best_s = -1, best_d = 0, best_t0 = t0;
        for (int k = 0; k < 41; k++) {
            double d = -100e-6 + k * 5e-6;
            double sl = slot_ms * (1 + d);
            double t0d = t0 + std::floor((tref - t0) / slot) * (slot - sl);
            double s = score(S, t0d, sl, readout, period);
            if (s > best_s) { best_s = s; best_d = d; best_t0 = t0d; }
        }
        slot = slot_ms * (1 + best_d);
        t0 = best_t0;
    }
    final_score = score(S, t0, slot, readout, period) + 1.0 / 3;
    return Timing{t0, slot, readout, period};
}

// ---- colours

struct Gauss {
    double mu[2];
    double ia, ib, ic;   // inverse covariance [[ia, ib], [ib, ic]]
    double logdet;
};

double median(std::vector<double> v) {
    size_t n = v.size(), h = n / 2;
    std::nth_element(v.begin(), v.begin() + h, v.end());
    double hi = v[h];
    if (n % 2) return hi;
    double lo = *std::max_element(v.begin(), v.begin() + h);
    return (lo + hi) / 2;
}

Gauss make_gauss(double mx, double my, double cxx, double cxy, double cyy) {
    Gauss g;
    g.mu[0] = mx;
    g.mu[1] = my;
    double det = cxx * cyy - cxy * cxy;
    g.ia = cyy / det;
    g.ib = -cxy / det;
    g.ic = cxx / det;
    g.logdet = std::log(det);
    return g;
}

// Covariance (ddof 1) + identity, around the mean of the selected points.
Gauss fit(const std::vector<double> &X, const std::vector<double> &Y, const std::vector<char> &keep,
          bool median_centre) {
    double mx = 0, my = 0;
    int n = 0;
    for (size_t i = 0; i < X.size(); i++)
        if (keep[i]) { mx += X[i]; my += Y[i]; n++; }
    if (n < 3) throw std::runtime_error("too few spots to learn the colours");
    mx /= n;
    my /= n;
    double cxx = 0, cxy = 0, cyy = 0;
    for (size_t i = 0; i < X.size(); i++)
        if (keep[i]) {
            double dx = X[i] - mx, dy = Y[i] - my;
            cxx += dx * dx;
            cxy += dx * dy;
            cyy += dy * dy;
        }
    cxx = cxx / (n - 1) + 1;
    cxy = cxy / (n - 1);
    cyy = cyy / (n - 1) + 1;
    if (median_centre) {
        mx = median(X);
        my = median(Y);
    }
    return make_gauss(mx, my, cxx, cxy, cyy);
}

inline double mahal(const Gauss &g, double x, double y) {
    double dx = x - g.mu[0], dy = y - g.mu[1];
    return dx * (g.ia * dx + g.ib * dy) + dy * (g.ib * dx + g.ic * dy);
}

std::array<Gauss, 3> colour_model(const Spots &sp, const Timing &tim, double H) {
    std::array<std::vector<double>, 3> X, Y;
    for (int i = 0; i < sp.n; i++) {
        double ph = tim.phase(sp.t[i], sp.y[i], sp.exp[i], H);
        if (!tim.clean(ph, sp.exp[i])) continue;
        int s = pmod((long long)std::floor(ph), tim.period);
        if (s < 3) {
            X[s].push_back(sp.cr[i]);
            Y[s].push_back(sp.cb[i]);
        }
    }
    std::array<Gauss, 3> models;
    for (int c = 0; c < 3; c++) {
        std::vector<char> all(X[c].size(), 1);
        Gauss g = fit(X[c], Y[c], all, true);
        for (int it = 0; it < 3; it++) {
            std::vector<char> keep(X[c].size());
            for (size_t i = 0; i < keep.size(); i++) keep[i] = mahal(g, X[c][i], Y[c][i]) < 9;
            g = fit(X[c], Y[c], keep, false);
        }
        models[c] = g;
    }
    return models;
}

std::vector<std::array<float, 3>> log_probs(const Spots &sp, const std::array<Gauss, 3> &models) {
    std::vector<std::array<float, 3>> L(sp.n);
    for (int i = 0; i < sp.n; i++) {
        double ll[3];
        for (int c = 0; c < 3; c++) ll[c] = -0.5 * mahal(models[c], sp.cr[i], sp.cb[i]) - 0.5 * models[c].logdet;
        double mx = std::max(ll[0], std::max(ll[1], ll[2]));
        double p[3], sum = 0;
        for (int c = 0; c < 3; c++) sum += p[c] = std::exp(ll[c] - mx);
        for (int c = 0; c < 3; c++) L[i][c] = float(std::log(EPS + (1 - 3 * EPS) * p[c] / sum));
    }
    return L;
}

inline int argmax3(const std::array<float, 3> &v) {
    return v[0] >= v[1] ? (v[0] >= v[2] ? 0 : 2) : (v[1] >= v[2] ? 1 : 2);
}

// ---- tracking

struct P2 {
    double x, y;
};

// Uniform grid over the image for fixed-radius and nearest-neighbour queries.
struct Index {
    double CELL = 24.0;
    const std::vector<P2> *pts = nullptr;
    double x0 = 0, y0 = 0;
    int nx = 0, ny = 0;
    std::vector<int> head, items;   // CSR: points of cell c are items[head[c] .. head[c + 1])

    void build(const std::vector<P2> &p) {
        pts = &p;
        double x1 = -INF, y1 = -INF;
        x0 = y0 = INF;
        for (const P2 &q : p) {
            x0 = std::min(x0, q.x); y0 = std::min(y0, q.y);
            x1 = std::max(x1, q.x); y1 = std::max(y1, q.y);
        }
        if (p.empty()) x0 = y0 = x1 = y1 = 0;
        nx = int((x1 - x0) / CELL) + 1;
        ny = int((y1 - y0) / CELL) + 1;
        head.assign(nx * ny + 1, 0);
        items.resize(p.size());
        std::vector<int> cell(p.size());
        for (size_t i = 0; i < p.size(); i++) {
            cell[i] = cx(p[i].x) + nx * cy(p[i].y);
            head[cell[i] + 1]++;
        }
        for (int c = 0; c < nx * ny; c++) head[c + 1] += head[c];
        std::vector<int> fill(head.begin(), head.end() - 1);
        for (size_t i = 0; i < p.size(); i++) items[fill[cell[i]]++] = int(i);
    }
    int cx(double x) const { return std::min(nx - 1, std::max(0, int((x - x0) / CELL))); }
    int cy(double y) const { return std::min(ny - 1, std::max(0, int((y - y0) / CELL))); }

    // Calls f(index) for every point in the cells within r of (x, y) (a superset).
    template <class F>
    void around(double x, double y, double r, F f) const {
        int a0 = int(std::floor((x - r - x0) / CELL)), a1 = int(std::floor((x + r - x0) / CELL));
        int b0 = int(std::floor((y - r - y0) / CELL)), b1 = int(std::floor((y + r - y0) / CELL));
        a0 = std::max(a0, 0); b0 = std::max(b0, 0);
        a1 = std::min(a1, nx - 1); b1 = std::min(b1, ny - 1);
        for (int b = b0; b <= b1; b++)
            for (int c = b * nx + a0, e = b * nx + a1; c <= e; c++)
                for (int k = head[c]; k < head[c + 1]; k++) f(items[k]);
    }

    // Two nearest points strictly closer than bound (index -1 / distance inf if none).
    void nearest2(double qx, double qy, double bound, double &d1, int &i1, double &d2, int &i2) const {
        d1 = d2 = INF;
        i1 = i2 = -1;
        const auto &P = *pts;
        auto consider = [&](int j) {
            double d = std::hypot(P[j].x - qx, P[j].y - qy);
            if (d >= bound) return;
            if (d < d1) { d2 = d1; i2 = i1; d1 = d; i1 = j; }
            else if (d < d2) { d2 = d; i2 = j; }
        };
        if (bound < INF) {
            around(qx, qy, bound, consider);
            return;
        }
        // Unbounded: rings of cells around the query until the ring is farther than d2.
        int ca = int(std::floor((qx - x0) / CELL)), cb = int(std::floor((qy - y0) / CELL));
        for (int ring = 0;; ring++) {
            bool any = false;
            for (int b = cb - ring; b <= cb + ring; b++) {
                if (b < 0 || b >= ny) continue;
                bool edge = b == cb - ring || b == cb + ring;
                for (int a = ca - ring; a <= ca + ring; a += edge ? 1 : 2 * ring) {
                    if (a >= 0 && a < nx) {
                        any = true;
                        int c = b * nx + a;
                        for (int k = head[c]; k < head[c + 1]; k++) consider(items[k]);
                    }
                    if (ring == 0) break;
                }
            }
            // Everything within ring * CELL of the query has been seen.
            if (d2 <= ring * CELL) return;
            if (!any && (ca - ring < 0 && cb - ring < 0 && ca + ring >= nx && cb + ring >= ny)) return;
        }
    }
};

bool global_shift(const std::vector<P2> &P, const std::vector<P2> &Q, const Index &qi, P2 &out,
                  std::vector<int> &h) {
    const double radius = 90.0, bin = 4.0;
    const int nb = int(2 * radius / bin) + 1;   // 46
    const double w = 2 * radius / nb;
    // Two passes over all displacements within radius: vote, then average around the winner.
    h.assign(nb * nb, 0);
    int nd = 0;
    for (const P2 &p : P)
        qi.around(p.x, p.y, radius, [&](int j) {
            double dx = Q[j].x - p.x, dy = Q[j].y - p.y;
            if (dx * dx + dy * dy > radius * radius) return;
            int a = std::min(nb - 1, std::max(0, int(std::floor((dx + radius) / w))));
            int b = std::min(nb - 1, std::max(0, int(std::floor((dy + radius) / w))));
            h[a * nb + b]++;
            nd++;
        });
    if (nd < 6) return false;
    int bi = 0, bj = 0, best = -1;
    for (int i = 0; i < nb; i++)
        for (int j = 0; j < nb; j++) {
            int s = 0;
            for (int a = std::max(0, i - 1); a <= std::min(nb - 1, i + 1); a++)
                for (int b = std::max(0, j - 1); b <= std::min(nb - 1, j + 1); b++) s += h[a * nb + b];
            if (s > best) { best = s; bi = i; bj = j; }
        }
    if (best < 5) return false;
    P2 c{-radius + (bi + 0.5) * w, -radius + (bj + 0.5) * w};
    double sx = 0, sy = 0;
    int n = 0;
    for (const P2 &p : P)
        qi.around(p.x + c.x, p.y + c.y, 2 * bin, [&](int j) {
            double dx = Q[j].x - p.x, dy = Q[j].y - p.y;
            if (dx * dx + dy * dy <= radius * radius && std::hypot(dx - c.x, dy - c.y) < 2 * bin) {
                sx += dx; sy += dy; n++;
            }
        });
    out = n ? P2{sx / n, sy / n} : c;
    return true;
}

// Least-squares similarity (x' = a x - b y + tx, y' = b x + a y + ty) on the selected pairs.
bool fit_similarity(const std::vector<P2> &A, const std::vector<P2> &B, const int *idx, int n, double M[6]) {
    double max = 0, may = 0, mbx = 0, mby = 0;
    for (int k = 0; k < n; k++) {
        max += A[idx[k]].x; may += A[idx[k]].y;
        mbx += B[idx[k]].x; mby += B[idx[k]].y;
    }
    max /= n; may /= n; mbx /= n; mby /= n;
    double ss = 0, sa = 0, sb = 0;
    for (int k = 0; k < n; k++) {
        double ax = A[idx[k]].x - max, ay = A[idx[k]].y - may;
        double bx = B[idx[k]].x - mbx, by = B[idx[k]].y - mby;
        ss += ax * ax + ay * ay;
        sa += ax * bx + ay * by;
        sb += ax * by - ay * bx;
    }
    if (ss < 1e-9) return false;
    double a = sa / ss, b = sb / ss;
    M[0] = a; M[1] = -b; M[2] = mbx - (a * max - b * may);
    M[3] = b; M[4] = a;  M[5] = mby - (b * max + a * may);
    return true;
}

// cv2.estimateAffinePartial2D(method=RANSAC, ransacReprojThreshold=3): 2-point samples,
// adaptive iteration count (confidence 0.99, max 2000), then least squares on the inliers.
bool similarity_ransac(const std::vector<P2> &A, const std::vector<P2> &B, Rng &rng, double M[6],
                       int &inliers) {
    const int n = int(A.size());
    const double th2 = 9.0;
    int best = 0;
    std::vector<int> best_in, cur;
    int niters = 2000;
    for (int it = 0; it < niters; it++) {
        int s[2] = {rng.below(n), rng.below(n)};
        if (s[0] == s[1]) continue;
        double m[6];
        if (!fit_similarity(A, B, s, 2, m)) continue;
        cur.clear();
        for (int i = 0; i < n; i++) {
            double px = m[0] * A[i].x + m[1] * A[i].y + m[2] - B[i].x;
            double py = m[3] * A[i].x + m[4] * A[i].y + m[5] - B[i].y;
            if (px * px + py * py <= th2) cur.push_back(i);
        }
        if (int(cur.size()) > best) {
            best = int(cur.size());
            best_in = cur;
            double ep = double(n - best) / n;
            double denom = std::log(1 - std::pow(1 - ep, 2));
            double num = std::log(1 - 0.99);
            if (denom < 0 && -num < 2000 * -denom) niters = std::min(niters, int(std::lround(num / denom)));
        }
    }
    if (best < 2) return false;
    inliers = best;
    return fit_similarity(A, B, best_in.data(), best, M);
}

std::vector<int> track(const Spots &sp, int n_frames, Rng &rng) {
    const double gate = 6.0;
    const int max_miss = 3;
    std::vector<int> tid(sp.n, -1);
    std::vector<P2> pos, res;
    std::vector<int> ids, miss;
    P2 glob{0, 0};
    int next_id = 0;
    std::vector<P2> Q, pred;
    std::vector<int> hist;
    Index qindex, pindex, qwide;
    qwide.CELL = 90.0;
    for (int k = 0; k < n_frames; k++) {
        int a = sp.start[k], b = sp.start[k + 1];
        Q.resize(b - a);
        for (int i = a; i < b; i++) Q[i - a] = {sp.x[i], sp.y[i]};
        std::vector<int> assigned(Q.size(), -1);
        P2 moved = glob;
        const int T = int(pos.size());
        if (T && !Q.empty()) {
            qindex.build(Q);
            qwide.build(Q);
            pred.resize(T);
            for (int t = 0; t < T; t++) pred[t] = {pos[t].x + glob.x + res[t].x, pos[t].y + glob.y + res[t].y};
            P2 shift;
            if (global_shift(pred, Q, qwide, shift, hist)) {
                for (auto &p : pred) { p.x += shift.x; p.y += shift.y; }
                moved = {glob.x + shift.x, glob.y + shift.y};
            }
            std::vector<P2> src, dst;
            for (int t = 0; t < T; t++) {
                double d1, d2;
                int j1, j2;
                qindex.nearest2(pred[t].x, pred[t].y, 12, d1, j1, d2, j2);
                if (j1 >= 0) { src.push_back(pred[t]); dst.push_back(Q[j1]); }
            }
            if (src.size() >= 6) {
                // OpenCV works in float32: round the inputs like it does.
                for (auto &p : src) { p.x = float(p.x); p.y = float(p.y); }
                for (auto &p : dst) { p.x = float(p.x); p.y = float(p.y); }
                double M[6];
                int inl = 0;
                if (similarity_ransac(src, dst, rng, M, inl) && inl >= 6)
                    for (auto &p : pred) p = {M[0] * p.x + M[1] * p.y + M[2], M[3] * p.x + M[4] * p.y + M[5]};
            }
            pindex.build(pred);
            std::vector<int> hit_t, hit_q;
            std::vector<char> qtaken(Q.size(), 0);
            std::vector<std::pair<int, int>> pairs;   // (q, t)
            for (int t = 0; t < T; t++) {
                double d1, d2;
                int j1, j2;
                qindex.nearest2(pred[t].x, pred[t].y, gate * 3, d1, j1, d2, j2);
                if (!(d1 < gate && d2 > 1.8 * d1 + 1.5)) continue;
                double e1, e2;
                int b1, b2;
                pindex.nearest2(Q[j1].x, Q[j1].y, INF, e1, b1, e2, b2);
                if (b1 != t || (T > 1 && e2 < 1.8 * e1 + 1.5)) continue;
                pairs.push_back({j1, t});
            }
            // One track per spot (np.unique keeps the first track in order).
            std::stable_sort(pairs.begin(), pairs.end(),
                             [](const std::pair<int, int> &x, const std::pair<int, int> &y) { return x.first < y.first; });
            for (auto &pr : pairs) {
                if (qtaken[pr.first]) continue;
                qtaken[pr.first] = 1;
                hit_q.push_back(pr.first);
                hit_t.push_back(pr.second);
            }
            const int H = int(hit_t.size());
            for (int h = 0; h < H; h++) {
                assigned[hit_q[h]] = hit_t[h];
                tid[a + hit_q[h]] = ids[hit_t[h]];
            }
            std::vector<double> fx, fy;
            for (int h = 0; h < H; h++)
                if (miss[hit_t[h]] == 0) {
                    fx.push_back(Q[hit_q[h]].x - pos[hit_t[h]].x);
                    fy.push_back(Q[hit_q[h]].y - pos[hit_t[h]].y);
                }
            if (fx.size() >= 5) moved = {median(fx), median(fy)};
            for (int h = 0; h < H; h++) {
                int t = hit_t[h];
                if (miss[t] == 0) {
                    double ox = (Q[hit_q[h]].x - pos[t].x) / (miss[t] + 1) - moved.x;
                    double oy = (Q[hit_q[h]].y - pos[t].y) / (miss[t] + 1) - moved.y;
                    res[t] = {0.5 * res[t].x + 0.5 * ox, 0.5 * res[t].y + 0.5 * oy};
                } else {
                    res[t] = {0, 0};
                }
            }
            for (auto &r : res) {
                r.x = std::min(8.0, std::max(-8.0, r.x));
                r.y = std::min(8.0, std::max(-8.0, r.y));
            }
            for (int t = 0; t < T; t++) pos[t] = {pos[t].x + moved.x + res[t].x, pos[t].y + moved.y + res[t].y};
            for (int h = 0; h < H; h++) pos[hit_t[h]] = Q[hit_q[h]];
            for (int t = 0; t < T; t++) miss[t]++;
            for (int h = 0; h < H; h++) miss[hit_t[h]] = 0;
        } else if (T) {
            for (int t = 0; t < T; t++) {
                pos[t] = {pos[t].x + glob.x + res[t].x, pos[t].y + glob.y + res[t].y};
                miss[t]++;
            }
        }
        glob = moved;
        for (size_t q = 0; q < Q.size(); q++) {
            if (assigned[q] >= 0) continue;
            tid[a + q] = next_id;
            pos.push_back(Q[q]);
            res.push_back({0, 0});
            ids.push_back(next_id++);
            miss.push_back(0);
        }
        size_t w = 0;
        for (size_t t = 0; t < pos.size(); t++) {
            if (miss[t] > max_miss) continue;
            pos[w] = pos[t]; res[w] = res[t]; ids[w] = ids[t]; miss[w] = miss[t];
            w++;
        }
        pos.resize(w); res.resize(w); ids.resize(w); miss.resize(w);
    }
    return tid;
}

}  // namespace

Plan Plan::from_json(const Json &j) {
    Plan p;
    for (const Json &w : j["codes"].arr) {
        std::array<unsigned char, 12> c{};
        for (int k = 0; k < 12 && k < int(w.str.size()); k++)
            c[k] = w.str[k] == 'R' ? 0 : w.str[k] == 'G' ? 1 : 2;
        p.codes.push_back(c);
    }
    for (const Json &a : j["anchors"].arr) p.anchors.push_back(int(a.num));
    for (const Json &b : j["batches"].arr) {
        std::vector<int> v;
        for (const Json &i : b.arr) v.push_back(int(i.num));
        p.batches.push_back(v);
    }
    return p;
}

std::string DecodeInfo::line() const {
    char buf[256];
    snprintf(buf, sizeof buf,
             "%d frames, %.0f spots/frame, sync %.2f, colours %.0f%%, readout %.0f ms, drift %.0f ppm; "
             "tracks %d, chunks %d/%d decoded, %d of %d LEDs",
             frames, spots_per_frame, sync_score, colour_accuracy * 100, readout_ms, drift_ppm, tracks, chunks_ok,
             chunks, leds, candidates);
    return buf;
}

std::vector<Obs> decode(const Recording &r, const Plan &plan, DecodeInfo &info) {
    const Json &hdr = r.header;
    const double H = hdr["height"].number();
    const double hz = hdr["hz"].number(10);
    const int period = SYNC + 12;
    const std::string rnd = hdr["round"].text();
    std::vector<int> cand;
    if (hdr["set"].type == Json::Arr && !hdr["set"].arr.empty()) {
        for (const Json &i : hdr["set"].arr) cand.push_back(int(i.num));
    } else if (rnd.size() == 1 && rnd[0] >= '1' && rnd[0] - '0' <= int(plan.batches.size())) {
        cand = plan.anchors;
        const auto &b = plan.batches[rnd[0] - '1'];
        cand.insert(cand.end(), b.begin(), b.end());
    } else {
        for (size_t i = 1; i <= plan.codes.size(); i++) cand.push_back(int(i));
    }
    std::sort(cand.begin(), cand.end());
    cand.erase(std::unique(cand.begin(), cand.end()), cand.end());

    Spots sp = make_spots(r);
    if (sp.n < 100) throw std::runtime_error(r.name + ": almost no spots");
    double sync_score;
    Timing tim = fit_timing(sp, hz, H, period, {}, nullptr, sync_score);
    auto models = colour_model(sp, tim, H);
    auto L = log_probs(sp, models);
    // Second pass: the learned colours are better than the rough guess, so refit the timing.
    std::vector<int> cls(sp.n);
    for (int i = 0; i < sp.n; i++) cls[i] = argmax3(L[i]);
    tim = fit_timing(sp, hz, H, period, cls, &tim, sync_score);
    models = colour_model(sp, tim, H);
    L = log_probs(sp, models);

    std::vector<long long> absslot(sp.n);
    std::vector<int> slot(sp.n);
    std::vector<char> clean(sp.n);
    long long acc_ok = 0, acc_n = 0;
    for (int i = 0; i < sp.n; i++) {
        double ph = tim.phase(sp.t[i], sp.y[i], sp.exp[i], H);
        clean[i] = tim.clean(ph, sp.exp[i]);
        absslot[i] = (long long)std::floor(ph);
        slot[i] = pmod(absslot[i], period);
        if (clean[i] && slot[i] < SYNC) {
            acc_n++;
            acc_ok += argmax3(L[i]) == slot[i];
        }
    }

    Rng rng(12345);
    std::vector<int> tid = track(sp, int(r.frames.size()), rng);

    // Spots per track, in frame order.
    int ntr = 0;
    for (int t : tid) ntr = std::max(ntr, t + 1);
    std::vector<int> cnt(ntr + 1, 0);
    for (int t : tid)
        if (t >= 0) cnt[t + 1]++;
    for (int t = 0; t < ntr; t++) cnt[t + 1] += cnt[t];
    std::vector<int> members(cnt[ntr]);
    {
        std::vector<int> fill(cnt.begin(), cnt.end() - 1);
        for (int i = 0; i < sp.n; i++)
            if (tid[i] >= 0) members[fill[tid[i]]++] = i;
    }

    std::vector<Obs> obs;
    const int nc = int(cand.size());
    std::vector<double> sc(nc);
    int n_tracks = 0, n_chunks = 0, n_ok = 0;
    std::vector<long long> chunk;
    std::map<long long, int> uslot;
    for (int t = 0; t < ntr; t++) {
        const int *grp = members.data() + cnt[t];
        const int len = cnt[t + 1] - cnt[t];
        if (len < 10) continue;
        n_tracks++;
        const long long a0 = absslot[grp[0]];
        chunk.resize(len);
        long long cmax = std::numeric_limits<long long>::min(), cmin = std::numeric_limits<long long>::max();
        for (int k = 0; k < len; k++) {
            chunk[k] = floordiv(absslot[grp[k]] - a0, CHUNK_SLOTS);
            cmax = std::max(cmax, chunk[k]);
            cmin = std::min(cmin, chunk[k]);
        }
        // A short tail joins the chunk before it.
        if (cmax > 0) {
            int last = 0;
            for (int k = 0; k < len; k++) last += chunk[k] == cmax;
            if (last < double(len) / (cmax + 1) / 2)
                for (int k = 0; k < len; k++)
                    if (chunk[k] == cmax) chunk[k]--;
        }
        for (long long c = cmin; c <= cmax; c++) {
            // Clean data slots: average the colour evidence of frames in the same slot.
            uslot.clear();
            struct Acc {
                double l[3] = {0, 0, 0};
                int n = 0, dslot = 0;
            };
            std::vector<Acc> accs;
            bool any = false, any_sync = false;
            double sync_sum = 0;
            int sync_n = 0;
            for (int k = 0; k < len; k++) {
                if (chunk[k] != c) continue;
                int i = grp[k];
                if (!clean[i]) continue;
                if (slot[i] >= SYNC) {
                    any = true;
                    auto it = uslot.find(absslot[i]);
                    int u;
                    if (it == uslot.end()) {
                        u = int(accs.size());
                        uslot[absslot[i]] = u;
                        accs.emplace_back();
                        accs[u].dslot = slot[i] - SYNC;
                    } else {
                        u = it->second;
                    }
                    for (int q = 0; q < 3; q++) accs[u].l[q] += L[i][q];
                    accs[u].n++;
                } else {
                    any_sync = true;
                    sync_sum += L[i][slot[i]];
                    sync_n++;
                }
            }
            if (!any) continue;
            n_chunks++;
            int seen = 0;
            {
                bool ds[12] = {false};
                for (auto &a : accs) ds[a.dslot] = true;
                for (bool d : ds) seen += d;
            }
            if (seen < MIN_SLOTS) continue;
            std::vector<std::array<double, 3>> per(accs.size());
            for (size_t u = 0; u < accs.size(); u++)
                for (int q = 0; q < 3; q++) per[u][q] = accs[u].l[q] / accs[u].n;
            int best = -1, second = -1;
            for (int ci = 0; ci < nc; ci++) {
                const auto &code = plan.codes[cand[ci] - 1];
                double s = 0;
                for (size_t u = 0; u < accs.size(); u++) s += per[u][code[accs[u].dslot]];
                sc[ci] = s;
                if (best < 0 || s > sc[best]) { second = best; best = ci; }
                else if (second < 0 || s > sc[second]) second = ci;
            }
            double margin = second >= 0 ? sc[best] - sc[second] : INF;
            bool sync_ok = !any_sync || sync_sum / sync_n > std::log(0.3);
            if (margin < MIN_MARGIN || !sync_ok) continue;
            n_ok++;
            const int led = cand[best];
            for (int k = 0; k < len; k++)
                if (chunk[k] == c) {
                    int i = grp[k];
                    obs.push_back({sp.frame[i], led, float(sp.x[i]), float(sp.y[i]), float(margin)});
                }
        }
    }
    // One LED twice in a frame: keep the higher margin.
    std::sort(obs.begin(), obs.end(), [](const Obs &a, const Obs &b) {
        if (a.frame != b.frame) return a.frame < b.frame;
        if (a.led != b.led) return a.led < b.led;
        return a.margin > b.margin;
    });
    size_t w = 0;
    for (size_t i = 0; i < obs.size(); i++)
        if (w == 0 || obs[i].frame != obs[w - 1].frame || obs[i].led != obs[w - 1].led) obs[w++] = obs[i];
    obs.resize(w);

    std::vector<char> seen(plan.codes.size() + 1, 0);
    int leds = 0;
    for (const Obs &o : obs)
        if (!seen[o.led]) { seen[o.led] = 1; leds++; }
    info.frames = int(r.frames.size());
    info.spots_per_frame = double(sp.n) / std::max<size_t>(1, r.frames.size());
    info.sync_score = sync_score;
    info.colour_accuracy = acc_n ? double(acc_ok) / acc_n : 0;
    info.readout_ms = tim.readout * 1000;
    info.drift_ppm = (tim.slot / (std::round(1000.0 / hz) / 1000.0) - 1) * 1e6;
    info.tracks = n_tracks;
    info.chunks = n_chunks;
    info.chunks_ok = n_ok;
    info.leds = leds;
    info.candidates = nc;
    return obs;
}

}  // namespace m3d
