#include "colour.hpp"

#include <cmath>
#include <cstdio>

namespace live {

void Gauss2::prepare() {
    // Keep the covariance positive definite and not absurdly thin.
    cxx = std::max(cxx, 1.0);
    cyy = std::max(cyy, 1.0);
    double lim = 0.995 * std::sqrt(cxx * cyy);
    cxy = clampd(cxy, -lim, lim);
    double det = cxx * cyy - cxy * cxy;
    ia = cyy / det;
    ib = -cxy / det;
    ic = cxx / det;
    logdet = std::log(det);
}

ColourModel default_colour_model() {
    // Learned by the batch decoder (trimmed Gaussians on clean sync slots) on the first real recordings (r1, r2):
    // the clusters are long along their hue rays (saturation grows with brightness).
    ColourModel m;
    m.rgb[0] = {170, 111, 1200, -450, 185};
    m.rgb[1] = {93, 124, 1400, -70, 33};
    m.rgb[2] = {103, 174, 780, -880, 1530};
    m.grey = {130, 124, 40, 0, 40};
    m.valid = true;
    return m;
}

ColourClassifier::ColourClassifier() { set(default_colour_model()); }

static Gauss2 from_model(const ColourModel::Gauss &m) {
    Gauss2 g;
    g.mx = m.mx;
    g.my = m.my;
    g.cxx = m.cxx;
    g.cxy = m.cxy;
    g.cyy = m.cyy;
    g.prepare();
    return g;
}

void ColourClassifier::set(const ColourModel &m) {
    for (int c = 0; c < 3; c++) g[c] = from_model(m.rgb[c]);
    g[3] = from_model(m.grey);
    derive();
}

void ColourClassifier::derive() {
    gx_ = g[3].mx;
    gy_ = g[3].my;
    sn_ = std::max(2.0, std::sqrt(0.5 * (g[3].cxx + g[3].cyy)));
    for (int c = 0; c < 3; c++) {
        double dx = g[c].mx - gx_, dy = g[c].my - gy_, r = std::hypot(dx, dy);
        if (r < 1e-6) { dx = 1; dy = 0; r = 1; }
        hue_[c] = std::atan2(dy, dx);
        // Spread across the ray, as an angle at the cluster's mean distance.
        double px = -dy / r, py = dx / r;
        double vp = px * px * g[c].cxx + 2 * px * py * g[c].cxy + py * py * g[c].cyy;
        sh_[c] = clampd(std::sqrt(std::max(vp, 1.0)) / std::max(r, 5.0), 0.03, 0.6);
    }
}

std::string ColourClassifier::describe() const {
    char b[200];
    snprintf(b, sizeof b, "grey (%.0f,%.0f) sn %.1f | R %.0f deg +-%.0f | G %.0f +-%.0f | B %.0f +-%.0f", gx_, gy_, sn_,
             hue_[0] / DEG, sh_[0] / DEG, hue_[1] / DEG, sh_[1] / DEG, hue_[2] / DEG, sh_[2] / DEG);
    return b;
}

ColourModel ColourClassifier::model() const {
    ColourModel m;
    for (int c = 0; c < 4; c++) {
        ColourModel::Gauss &o = c < 3 ? m.rgb[c] : m.grey;
        o = {g[c].mx, g[c].my, g[c].cxx, g[c].cxy, g[c].cyy};
    }
    m.valid = true;
    return m;
}

void ColourClassifier::eval(float cr, float cb, SpotColour &out) const {
    const double vx = cr - gx_, vy = cb - gy_, rho = std::hypot(vx, vy);
    // Reliability: grey noise has rho ~ Rayleigh(sn); no colour below 2 sn, full colour above 5 sn.
    out.w = float(clampd((rho - 2 * sn_) / (3 * sn_), 0, 1));
    const double th = std::atan2(vy, vx);
    double ll[3], mx = -INF, zmin = INF;
    for (int c = 0; c < 3; c++) {
        double d = std::remainder(th - hue_[c], 2 * PI);
        double s = std::sqrt(sh_[c] * sh_[c] + (sn_ / std::max(rho, 1.0)) * (sn_ / std::max(rho, 1.0)));
        ll[c] = -0.5 * (d / s) * (d / s) - std::log(s);
        mx = std::max(mx, ll[c]);
        zmin = std::min(zmin, std::abs(d) / s);
    }
    out.off = out.w > 0.5f && zmin > 3.0;
    double p[3], sc = 0;
    for (int c = 0; c < 3; c++) sc += p[c] = std::exp(ll[c] - mx);
    int best = 0;
    for (int c = 0; c < 3; c++) {
        double q = p[c] / sc;
        out.l[c] = float(std::log(EPS + (1 - 3 * EPS) * q));
        if (p[c] > p[best]) best = c;
    }
    out.cls = (out.w > 0.5f && p[best] / sc > 0.6) ? int8_t(best) : int8_t(-1);
}

static bool fit_trimmed(const std::vector<std::array<float, 2>> &X, Gauss2 start, Gauss2 &out) {
    Gauss2 cur = start;
    for (int it = 0; it < 3; it++) {
        double sx = 0, sy = 0;
        int n = 0;
        for (auto &p : X)
            if (cur.mahal(p[0], p[1]) < 9) { sx += p[0]; sy += p[1]; n++; }
        if (n < 30) return false;
        double mx = sx / n, my = sy / n, cxx = 0, cxy = 0, cyy = 0;
        for (auto &p : X)
            if (cur.mahal(p[0], p[1]) < 9) {
                double dx = p[0] - mx, dy = p[1] - my;
                cxx += dx * dx;
                cxy += dx * dy;
                cyy += dy * dy;
            }
        // Trimming a 2D Gaussian at Mahalanobis^2 < 9 keeps 98.9 % of it and shrinks the variance
        // by 0.95 per axis; undo that so repeated refits do not collapse the model step by step.
        double inflate = 1.054;
        Gauss2 g;
        g.mx = mx;
        g.my = my;
        g.cxx = cxx / (n - 1) * inflate + 1;
        g.cxy = cxy / (n - 1) * inflate;
        g.cyy = cyy / (n - 1) * inflate + 1;
        g.prepare();
        cur = g;
    }
    out = cur;
    return true;
}

int ColourClassifier::refit(const std::array<std::vector<std::array<float, 2>>, 3> &xs,
                            const std::vector<std::array<float, 2>> &grey) {
    int updated = 0;
    Gauss2 next[4] = {g[0], g[1], g[2], g[3]};
    for (int c = 0; c < 3; c++) {
        // Only spots that are coloured under the current model.
        std::vector<std::array<float, 2>> sel;
        sel.reserve(xs[c].size());
        for (auto &p : xs[c]) {
            SpotColour sc;
            eval(p[0], p[1], sc);
            if (sc.w > 0.5f) sel.push_back(p);
        }
        Gauss2 f;
        if (sel.size() < 60 || !fit_trimmed(sel, g[c], f)) continue;
        // The fit must still be closest to its own class (protects against a wrong timing).
        bool own = true;
        for (int o = 0; o < 3; o++)
            if (o != c && g[o].mahal(f.mx, f.my) < g[c].mahal(f.mx, f.my)) own = false;
        if (!own) continue;
        const double a = 0.5;
        Gauss2 b;
        b.mx = (1 - a) * g[c].mx + a * f.mx;
        b.my = (1 - a) * g[c].my + a * f.my;
        b.cxx = (1 - a) * g[c].cxx + a * f.cxx;
        b.cxy = (1 - a) * g[c].cxy + a * f.cxy;
        b.cyy = (1 - a) * g[c].cyy + a * f.cyy;
        b.prepare();
        next[c] = b;
        updated++;
    }
    if (grey.size() >= 100) {
        // The noise specks (dim, tiny, no colour). Slow and bounded: the grey level sets every
        // spot's weight, a runaway here would silence the decoder.
        Gauss2 f;
        if (fit_trimmed(grey, g[3], f)) {
            const double a = 0.2;
            Gauss2 b;
            b.mx = (1 - a) * g[3].mx + a * clampd(f.mx, g[3].mx - 3, g[3].mx + 3);
            b.my = (1 - a) * g[3].my + a * clampd(f.my, g[3].my - 3, g[3].my + 3);
            b.cxx = clampd((1 - a) * g[3].cxx + a * f.cxx, std::max(4.0, 0.8 * g[3].cxx), std::min(225.0, 1.25 * g[3].cxx));
            b.cyy = clampd((1 - a) * g[3].cyy + a * f.cyy, std::max(4.0, 0.8 * g[3].cyy), std::min(225.0, 1.25 * g[3].cyy));
            b.cxy = 0;
            b.prepare();
            next[3] = b;
        }
    }
    for (int c = 0; c < 4; c++) g[c] = next[c];
    derive();
    return updated;
}

}  // namespace live
