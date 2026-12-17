#include "tracker.hpp"

#include <algorithm>
#include <cmath>

namespace live {

namespace {

// The global image shift: vote over all displacements within the radius (decode.cpp).
bool global_shift(const std::vector<P2> &P, const std::vector<P2> &Q, const GridIndex &qi, double radius, P2 &out,
                  std::vector<int> &h) {
    const double bin = 4.0;
    const int nb = int(2 * radius / bin) + 1;
    const double w = 2 * radius / nb;
    h.assign(size_t(nb) * nb, 0);
    int nd = 0;
    for (const P2 &p : P)
        qi.around(p.x, p.y, radius, [&](int j) {
            double dx = Q[j].x - p.x, dy = Q[j].y - p.y;
            if (dx * dx + dy * dy > radius * radius) return;
            int a = std::min(nb - 1, std::max(0, int(std::floor((dx + radius) / w))));
            int b = std::min(nb - 1, std::max(0, int(std::floor((dy + radius) / w))));
            h[size_t(a) * nb + b]++;
            nd++;
        });
    if (nd < 6) return false;
    int bi = 0, bj = 0, best = -1;
    for (int i = 0; i < nb; i++)
        for (int j = 0; j < nb; j++) {
            int s = 0;
            for (int a = std::max(0, i - 1); a <= std::min(nb - 1, i + 1); a++)
                for (int b = std::max(0, j - 1); b <= std::min(nb - 1, j + 1); b++) s += h[size_t(a) * nb + b];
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
                sx += dx;
                sy += dy;
                n++;
            }
        });
    out = n ? P2{sx / n, sy / n} : c;
    return true;
}

bool fit_similarity(const std::vector<P2> &A, const std::vector<P2> &B, const int *idx, int n, double M[6]) {
    double max = 0, may = 0, mbx = 0, mby = 0;
    for (int k = 0; k < n; k++) {
        max += A[idx[k]].x;
        may += A[idx[k]].y;
        mbx += B[idx[k]].x;
        mby += B[idx[k]].y;
    }
    max /= n;
    may /= n;
    mbx /= n;
    mby /= n;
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
    M[0] = a;
    M[1] = -b;
    M[2] = mbx - (a * max - b * may);
    M[3] = b;
    M[4] = a;
    M[5] = mby - (b * max + a * may);
    return true;
}

// 2-point RANSAC for the similarity (threshold 3 px), then least squares on the inliers.
bool similarity_ransac(const std::vector<P2> &A, const std::vector<P2> &B, Rng &rng, double M[6], int &inliers,
                       std::vector<int> &best_in, std::vector<int> &cur) {
    const int n = int(A.size());
    const double th2 = 9.0;
    int best = 0;
    best_in.clear();
    int niters = 500;
    for (int it = 0; it < niters; it++) {
        int s[2] = {rng.below(n), rng.below(n)};
        if (s[0] == s[1]) continue;
        double m[6];
        if (!fit_similarity(A, B, s, 2, m)) continue;
        // A similarity far from identity is not a frame-to-frame motion.
        if (std::abs(m[0] - 1) > 0.1 || std::abs(m[3]) > 0.1) continue;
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
            if (denom < 0 && -num < niters * -denom) niters = std::min(niters, int(std::lround(num / denom)) + 1);
        }
    }
    if (best < 2) return false;
    inliers = best;
    return fit_similarity(A, B, best_in.data(), best, M);
}

inline P2 rotate_px(const Intrinsics &K, const Mat3 &R, double x, double y) {
    Vec2 n = K.normalized(x, y);
    Vec3 d = R * Vec3(n.x(), n.y(), 1.0);
    if (d.z() < 1e-6) return {x, y};
    Vec2 p = K.distort(d.x() / d.z(), d.y() / d.z());
    return {p.x(), p.y()};
}

}  // namespace

void Tracker::clear() {
    tracks.clear();
    active.clear();
    free_.clear();
    grave_.clear();
    glob_ = {0, 0};
}

int Tracker::new_track(int frame, const Spot &s) {
    int k;
    if (!free_.empty()) {
        k = free_.back();
        free_.pop_back();
    } else {
        k = int(tracks.size());
        tracks.emplace_back();
    }
    Track &t = tracks[k];
    t.id = next_id++;
    t.alive = true;
    t.x = s.x;
    t.y = s.y;
    t.r = s.r;
    t.vx = t.vy = 0;
    t.miss = 0;
    t.hits = 0;
    t.first_frame = t.last_frame = frame;
    t.spot = -1;
    t.n_ob = 0;
    t.valid_from = 0;
    t.wsum = 0;
    for (SlotEv &e : t.ev) e = SlotEv();
    t.ev_frame = -1;
    t.ev_last_abs = LLONG_MIN;
    t.attempt_abs = LLONG_MIN;
    t.led = 0;
    t.margin = 0;
    t.id_abs = 0;
    t.cand = 0;
    t.checks = t.check_bits = 0;
    t.checked_abs = LLONG_MIN;
    t.merged = false;
    t.assoc = 0;
    t.assoc_frames = 0;
    t.pose_led = 0;
    t.sync_mean = t.sync_w = 0;
    t.blinks = t.is_static = false;
    t.g_n = 0;
    t.g_C = t.g_d = Vec3::Zero();
    t.g_t = 0;
    t.g_flushed_abs = LLONG_MIN;
    t.status = TrackStatus::New;
    active.push_back(k);
    return k;
}

void Tracker::update(int frame, double t, double exposure, const Spot *spots, int n, const SpotColour *col,
                     const Mat3 *Rrel, const Intrinsics &K, std::vector<int> &spot_track) {
    stats = TrackerStats();
    died.clear();
    spot_track.assign(n, -1);
    Q_.resize(n);
    for (int i = 0; i < n; i++) Q_[i] = {spots[i].x, spots[i].y};
    const int T = int(active.size());
    P2 moved = glob_;
    qwide_.CELL = 90.0;
    if (T && n) {
        qindex_.build(Q_);
        qwide_.build(Q_);
        pred_.resize(T);
        // Prediction = last position + last frame's common image motion (constant velocity, as
        // decode.cpp) + how much more the sensor says the camera turned this frame than the last one
        // + the track's own residual velocity. (Rotation alone predicts nothing useful when the user
        // circles the tree and keeps it centred: the translation cancels most of it, see NOTES.md.)
        for (int k = 0; k < T; k++) {
            const Track &tr = tracks[active[k]];
            P2 d{0, 0};
            if (Rrel && have_prev_rot_) {
                P2 a = rotate_px(K, *Rrel, tr.x, tr.y), b = rotate_px(K, prev_rot_, tr.x, tr.y);
                d = {a.x - b.x, a.y - b.y};
            }
            pred_[k] = {tr.x + glob_.x + d.x + tr.vx, tr.y + glob_.y + d.y + tr.vy};
        }
        P2 shift{0, 0};
        bool shifted = global_shift(pred_, Q_, qwide_, 90.0, shift, hist_);
        if (shifted)
            for (auto &p : pred_) { p.x += shift.x; p.y += shift.y; }
        stats.shift = std::hypot(shift.x, shift.y);
        src_.clear();
        dst_.clear();
        for (int k = 0; k < T; k++) {
            double d1, d2;
            int j1, j2;
            qindex_.nearest2(pred_[k].x, pred_[k].y, 12, d1, j1, d2, j2);
            if (j1 >= 0) {
                src_.push_back(pred_[k]);
                dst_.push_back(Q_[j1]);
            }
        }
        bool sim_ok = false;
        if (src_.size() >= 6) {
            double M[6];
            int inl = 0;
            if (similarity_ransac(src_, dst_, rng_, M, inl, idx_, tid_) && inl >= 6) {
                for (auto &p : pred_) p = {M[0] * p.x + M[1] * p.y + M[2], M[3] * p.x + M[4] * p.y + M[5]};
                stats.sim_inliers = inl;
                sim_ok = inl >= 0.3 * src_.size();
            }
        }
        double gate = (sim_ok && stats.shift < 15) ? 6.0 : 9.0;
        // Sparse spots (close to the tree: few LEDs in view, each moving fast and with its own
        // parallax): a wider gate is still unambiguous (the nearest-2 test below stays).
        if (wide && n >= 2 && n <= 400) {
            std::vector<double> nn;
            nn.reserve(size_t(n));
            for (int i = 0; i < n; i += std::max(1, n / 60)) {
                double d1, d2;
                int j1, j2;
                qindex_.nearest2(Q_[i].x, Q_[i].y, 400, d1, j1, d2, j2);
                if (j2 >= 0) nn.push_back(d2);   // the nearest is the spot itself
            }
            if (nn.size() >= 3) gate = std::max(gate, std::min(MAX_GATE, 0.3 * median_of(nn)));
        }
        stats.gate = gate;
        // Candidate spot per track: the nearest within the gate, clearly nearer than any other spot.
        // Several tracks wanting one spot are either duplicates of one LED (a track that broke
        // and its successor, both coasting there) or two LEDs merging into one blob: the spot goes
        // to the best track (seen last frame, longest), duplicates within 3 px of it are retired.
        pairs_q_.clear();
        pairs_t_.clear();
        std::vector<std::pair<int, int>> pairs;   // (spot, track)
        pairs.reserve(T);
        for (int k = 0; k < T; k++) {
            double d1, d2;
            int j1, j2;
            qindex_.nearest2(pred_[k].x, pred_[k].y, gate * 3, d1, j1, d2, j2);
            if (!(d1 < gate && d2 > 1.8 * d1 + 1.5)) continue;
            if (d1 > 9.0) {
                // Beyond the usual gate (sparse spots), a coloured LED's track does not continue on a
                // grey speck (noise next to an LED that just went behind a branch).
                const Track &tr = tracks[active[k]];
                if (tr.n_ob > 0 && tr.ob(tr.n_ob - 1).w >= 0.5f && col[j1].w < 0.5f) continue;
            }
            pairs.push_back({j1, k});
        }
        std::stable_sort(pairs.begin(), pairs.end(),
                         [](const std::pair<int, int> &a, const std::pair<int, int> &b) { return a.first < b.first; });
        dup_.clear();
        for (size_t a = 0; a < pairs.size();) {
            size_t b = a;
            while (b < pairs.size() && pairs[b].first == pairs[a].first) b++;
            int best = pairs[a].second;
            for (size_t c = a + 1; c < b; c++) {
                const Track &x = tracks[active[pairs[c].second]], &y = tracks[active[best]];
                bool better = (x.miss == 0) != (y.miss == 0) ? x.miss == 0 : x.hits > y.hits;
                if (better) best = pairs[c].second;
            }
            pairs_q_.push_back(pairs[a].first);
            pairs_t_.push_back(best);
            for (size_t c = a; c < b; c++) {
                int k = pairs[c].second;
                if (k != best && std::hypot(pred_[k].x - pred_[best].x, pred_[k].y - pred_[best].y) < 3.0)
                    dup_.push_back(k);
            }
            a = b;
        }
        const int Hn = int(pairs_t_.size());
        // The common image motion of this frame (median flow of the matched tracks), for the next.
        fx_.clear();
        fy_.clear();
        for (int h = 0; h < Hn; h++) {
            const Track &tr = tracks[active[pairs_t_[h]]];
            if (tr.miss) continue;
            fx_.push_back(Q_[pairs_q_[h]].x - tr.x);
            fy_.push_back(Q_[pairs_q_[h]].y - tr.y);
        }
        if (fx_.size() >= 5) {
            std::vector<double> a(fx_), b(fy_);
            moved = {median_of(a), median_of(b)};
        }
        // Residual velocities and positions.
        for (int h = 0; h < Hn; h++) {
            Track &tr = tracks[active[pairs_t_[h]]];
            const Spot &s = spots[pairs_q_[h]];
            if (tr.miss == 0) {
                double ox = s.x - tr.x - moved.x, oy = s.y - tr.y - moved.y;
                tr.vx = float(clampd(0.5 * tr.vx + 0.5 * ox, -8, 8));
                tr.vy = float(clampd(0.5 * tr.vy + 0.5 * oy, -8, 8));
            } else {
                tr.vx = tr.vy = 0;
            }
            spot_track[pairs_q_[h]] = active[pairs_t_[h]];
        }
        // Unmatched tracks coast on their prediction.
        for (int k = 0; k < T; k++) {
            Track &tr = tracks[active[k]];
            tr.px = float(pred_[k].x);
            tr.py = float(pred_[k].y);
        }
        stats.matched = Hn;
    } else if (T) {
        for (int k = 0; k < T; k++) {
            Track &tr = tracks[active[k]];
            tr.px = float(tr.x + glob_.x + tr.vx);
            tr.py = float(tr.y + glob_.y + tr.vy);
        }
    }
    glob_ = moved;
    have_prev_rot_ = Rrel != nullptr;
    if (Rrel) prev_rot_ = *Rrel;
    // Duplicates of a matched track are retired right away.
    for (int k : dup_) tracks[active[k]].miss = 1000;
    // Bookkeeping of the existing tracks.
    std::vector<char> hit(tracks.size(), 0);
    for (int i = 0; i < n; i++)
        if (spot_track[i] >= 0) hit[spot_track[i]] = 1;
    for (int k : active) {
        Track &tr = tracks[k];
        if (hit[k]) continue;
        tr.miss++;
        tr.spot = -1;
        tr.x = tr.px;
        tr.y = tr.py;
    }
    // Recently dead tracks move with the image; expired ones are free for reuse.
    {
        size_t w = 0;
        for (const Grave &g : grave_) {
            Track &tr = tracks[g.k];
            if (frame - g.died > grave_frames) {
                free_.push_back(g.k);
                continue;
            }
            tr.x += float(moved.x);
            tr.y += float(moved.y);
            grave_[w++] = g;
        }
        grave_.resize(w);
    }
    // Unmatched spots: continue a recently dead track that is clearly the nearest (both ways), else
    // a new track.
    if (grave_frames > 0 && !grave_.empty() && n) {
        if (!T) qindex_.build(Q_);
        std::vector<P2> gp(grave_.size());
        for (size_t g = 0; g < grave_.size(); g++) gp[g] = {tracks[grave_[g].k].x, tracks[grave_[g].k].y};
        pindex_.build(gp);
        std::vector<int> want(grave_.size(), -1);
        std::vector<char> amb(grave_.size(), 0);
        for (int i = 0; i < n; i++) {
            if (spot_track[i] >= 0) continue;
            double d1, d2;
            int j1, j2;
            pindex_.nearest2(spots[i].x, spots[i].y, 3 * RELINK_PX, d1, j1, d2, j2);
            if (j1 < 0 || d1 >= RELINK_PX || d2 <= 2 * d1 + 3) continue;
            // Also nearest from the track's side: no other unmatched spot competes.
            double e1, e2;
            int k1, k2;
            qindex_.nearest2(gp[j1].x, gp[j1].y, 3 * RELINK_PX, e1, k1, e2, k2);
            if (k1 != i) continue;
            if (k2 >= 0 && e2 <= 2 * e1 + 3) continue;
            if (want[j1] >= 0) amb[j1] = 1;
            want[j1] = i;
        }
        std::vector<char> used(grave_.size(), 0);
        for (size_t g = 0; g < grave_.size(); g++) {
            if (want[g] < 0 || amb[g]) continue;
            const int k = grave_[g].k;
            Track &tr = tracks[k];
            tr.alive = true;
            tr.miss = 0;
            tr.vx = tr.vy = 0;
            active.push_back(k);
            spot_track[want[g]] = k;
            used[g] = 1;
            relinked++;
            stats.relinked++;
        }
        size_t w = 0;
        for (size_t g = 0; g < grave_.size(); g++)
            if (!used[g]) grave_[w++] = grave_[g];
        grave_.resize(w);
    }
    // New tracks for the unmatched spots.
    for (int i = 0; i < n; i++)
        if (spot_track[i] < 0) {
            spot_track[i] = new_track(frame, spots[i]);
            stats.born++;
        }
    // Observations.
    for (int i = 0; i < n; i++) {
        Track &tr = tracks[spot_track[i]];
        tr.x = spots[i].x;
        tr.y = spots[i].y;
        tr.r = spots[i].r;
        tr.miss = 0;
        tr.hits++;
        tr.last_frame = frame;
        tr.spot = i;
        Track::Ob &o = tr.ring[tr.n_ob % Track::RING];
        o.frame = frame;
        o.x = spots[i].x;
        o.y = spots[i].y;
        o.t = t;
        o.e = float(exposure);
        o.l[0] = col[i].l[0];
        o.l[1] = col[i].l[1];
        o.l[2] = col[i].l[2];
        o.w = col[i].w;
        o.r = spots[i].r;
        o.peak = spots[i].peak;
        o.off = col[i].off;
        tr.n_ob++;
        tr.wsum += col[i].w;
    }
    // Retire lost tracks.
    size_t w = 0;
    for (size_t k = 0; k < active.size(); k++) {
        Track &tr = tracks[active[k]];
        if (tr.miss > (tr.hits >= 10 ? 2 * max_miss : max_miss) || tr.miss >= 1000) {
            tr.alive = false;
            if (tr.miss >= 1000) free_.push_back(active[k]);   // a duplicate: gone for good
            else grave_.push_back({active[k], frame});
            died.push_back(active[k]);
            stats.died++;
            continue;
        }
        active[w++] = active[k];
    }
    active.resize(w);
}

}  // namespace live
