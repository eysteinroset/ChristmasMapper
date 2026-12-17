#include "glimpse.hpp"

#include <algorithm>
#include <cmath>

#include "decoder.hpp"

namespace live {

void LitHistory::add(double when, const std::vector<char> &lit_normal) {
    if (!t.empty() && when < t.back()) when = t.back();
    t.push_back(when);
    sets.push_back(lit_normal);
}

const std::vector<char> *LitHistory::at(double when) const {
    auto it = std::upper_bound(t.begin(), t.end(), when);
    if (it == t.begin()) return nullptr;
    return &sets[size_t(it - t.begin()) - 1];
}

bool LitHistory::near_change(double when, double guard) const {
    auto it = std::lower_bound(t.begin(), t.end(), when - guard);
    return it != t.end() && *it <= when + guard;
}

namespace {

// Closest approach of two rays: distance and the midpoint; false if (nearly) parallel or behind.
bool ray_meet(const GlimpseRay &a, const GlimpseRay &b, double &dist, Vec3 &mid) {
    const Vec3 w0 = a.C - b.C;
    const double bb = a.d.dot(b.d), d = a.d.dot(w0), e = b.d.dot(w0);
    const double den = 1 - bb * bb;
    if (den < 1e-8) return false;
    const double s = (bb * e - d) / den, u = (e - bb * d) / den;
    if (s <= 0 || u <= 0) return false;
    const Vec3 p1 = a.C + s * a.d, p2 = b.C + u * b.d;
    dist = (p1 - p2).norm();
    mid = 0.5 * (p1 + p2);
    return true;
}

double ray_point(const GlimpseRay &r, const Vec3 &X, bool &front) {
    const Vec3 v = X - r.C;
    const double s = v.dot(r.d);
    front = s > 0;
    return (v - s * r.d).norm();
}

// Least-squares point closest to all rays.
Vec3 rays_point(const std::vector<GlimpseRay> &rays) {
    Mat3 A = Mat3::Zero();
    Vec3 b = Vec3::Zero();
    for (const GlimpseRay &r : rays) {
        const Mat3 P = Mat3::Identity() - r.d * r.d.transpose();
        A += P;
        b += P * r.C;
    }
    return A.ldlt().solve(b);
}

}  // namespace

int GlimpsePool::add(const GlimpseRay &r, const std::vector<std::pair<long long, std::array<float, 4>>> &ev,
                     double tol, const std::function<bool(const Vec3 &)> &inside) {
    n_rays++;
    int best = -1;
    double bd = tol;
    // A placed point the ray passes through.
    for (size_t i = 0; i < pts.size(); i++) {
        const GlimpsePoint &p = pts[i];
        if (!p.has_x) continue;
        bool front;
        double d = ray_point(r, p.X, front);
        if (front && d < bd) {
            bd = d;
            best = int(i);
        }
    }
    Vec3 mid = Vec3::Zero();
    if (best < 0) {
        // A lone ray it crosses (from another direction).
        const double cmin = std::cos(MIN_ANGLE_DEG * DEG);
        for (size_t i = 0; i < pts.size(); i++) {
            const GlimpsePoint &p = pts[i];
            if (p.has_x || p.rays.empty()) continue;
            const GlimpseRay &q = p.rays.front();
            if (std::abs(q.d.dot(r.d)) > cmin) continue;
            double d;
            Vec3 m;
            if (ray_meet(q, r, d, m) && d < bd && inside(m)) {
                bd = d;
                best = int(i);
                mid = m;
            }
        }
    }
    if (best < 0) {
        if (int(pts.size()) >= MAX_POINTS) {
            // Forget the stalest lone ray.
            int old = -1;
            for (size_t i = 0; i < pts.size(); i++)
                if (!pts[i].has_x && (old < 0 || pts[i].t_last < pts[size_t(old)].t_last)) old = int(i);
            if (old < 0) return -1;
            pts.erase(pts.begin() + old);
        }
        pts.emplace_back();
        best = int(pts.size()) - 1;
    }
    GlimpsePoint &p = pts[size_t(best)];
    p.rays.push_back(r);
    if (!p.has_x && p.rays.size() >= 2) {
        p.has_x = true;
        p.X = mid;
    } else if (p.has_x && p.rays.size() >= 3) {
        // Nearly parallel rays make the least-squares point run away: keep it near where it was.
        Vec3 X = rays_point(p.rays);
        if (X.allFinite() && (X - p.X).norm() < 3 * tol) p.X = X;
    }
    for (const auto &e : ev) {
        auto &a = p.ev[e.first];
        for (int k = 0; k < 4; k++) a[k] += e.second[k];
    }
    p.t_last = std::max(p.t_last, r.t);
    p.dirty = true;
    return best;
}

void GlimpsePool::expire(double now) {
    pts.erase(std::remove_if(pts.begin(), pts.end(),
                             [&](const GlimpsePoint &p) {
                                 if (p.led) return false;
                                 return now - p.t_last > (p.has_x ? POINT_TTL : RAY_TTL);
                             }),
              pts.end());
}

bool GlimpsePool::decode(const GlimpsePoint &p, const std::vector<std::array<uint8_t, CODE_DATA>> &codes,
                         const LitHistory &lh, double t0, double slot, GlimpseDecode &out,
                         std::vector<float> &scratch) const {
    out = GlimpseDecode();
    // Evidence per data position (abs % 15 >= 3), and the lit set of every slot with evidence.
    struct Slot {
        int pos;                       // 0..11
        float e[3];                    // mean log P per colour
        const std::vector<char> *lit;
    };
    std::vector<Slot> sl;
    bool seen_pos[CODE_DATA] = {};
    double slw = 0, sw = 0;
    for (const auto &kv : p.ev) {
        const float w = kv.second[3];
        if (w < 0.5f) continue;
        const int s = pmod(kv.first, CODE_PERIOD);
        if (s < CODE_SYNC) {
            slw += kv.second[s];
            sw += w;
            continue;
        }
        const double ts = t0 + (double(kv.first) + 0.5) * slot;
        if (lh.near_change(ts, 0.15)) continue;
        Slot q;
        q.pos = s - CODE_SYNC;
        for (int c = 0; c < 3; c++) q.e[c] = kv.second[c] / std::max(1.0f, w);
        q.lit = lh.at(ts);
        if (!q.lit) continue;
        sl.push_back(q);
        seen_pos[q.pos] = true;
    }
    for (bool b : seen_pos) out.positions += b;
    out.sync_w = float(sw);
    out.sync_mean = sw > 0 ? float(slw / sw) : 0;
    if (out.positions < Decoder::MIN_SLOTS) return false;
    if (sw >= 1.0 && out.sync_mean <= Decoder::SYNC_MIN) return false;
    const int N = int(codes.size());
    scratch.assign(size_t(N), -1e30f);
    int b1 = -1, b2 = -1;
    const int need = int(std::ceil(COVER * double(sl.size())));
    for (int i = 0; i < N; i++) {
        int lit = 0;
        for (const Slot &q : sl) lit += (*q.lit)[size_t(i)] != 0;
        if (lit < need) continue;
        out.candidates++;
        float s = 0;
        for (const Slot &q : sl)
            s += (*q.lit)[size_t(i)] ? q.e[codes[size_t(i)][size_t(q.pos)]] : std::min(q.e[0], std::min(q.e[1], q.e[2]));
        scratch[size_t(i)] = s;
        if (b1 < 0 || s > scratch[size_t(b1)]) {
            b2 = b1;
            b1 = i;
        } else if (b2 < 0 || s > scratch[size_t(b2)]) {
            b2 = i;
        }
    }
    if (b1 < 0) return false;
    out.best = b1 + 1;
    out.second = b2 >= 0 ? b2 + 1 : 0;
    out.margin = b2 >= 0 ? scratch[size_t(b1)] - scratch[size_t(b2)] : 1e9f;
    return out.margin >= Decoder::MIN_MARGIN;
}

}  // namespace live
