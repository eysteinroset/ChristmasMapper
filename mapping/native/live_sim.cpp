// live_sim: closed-loop simulation of the live 3D mapper (docs/mapper-design.md, "Simulator").
//
// A cone (2 m high, 0.8 m base radius) with the LEDs of the code plan (default: the app's
// assets/codeplan.json) draped over it as
// columns (consecutive ids 10 cm apart along the wire, spiralling down the surface), each LED at a
// depth in the foliage: direct, glow (centroid biased 2-6 cm, bigger, dimmer, greyer) or invisible
// depending on the view. A phone walks around it (rolling shutter 20 ms, 1 ms exposure, 30 fps
// with 5 % dropped frames, hand shake, game rotation vector + gyro), the ESP32 runs the code with
// a drifting clock and a 12 ms update spread along each chain, and the engine's commands take
// effect 60 ms after they are taken. Prints progress every 10 simulated seconds and the final
// metrics; exits non-zero if the acceptance bar is missed.
//
//   live_sim [--leds 1600] [--rounds 2] [--walk all|half|quarter] [--seed N] [--hard] [--easy]
//            [--threaded] [--rec out.rec] [--truth out.json] [--csv progress.csv] [--json out.json]
//            [--plan codeplan.json] [--quiet] [--verbose] [--speed X (with --threaded)] [--deep]
//
// --deep: the hard tree (modelled on a real spruce): 30 % of the LEDs 15-35 cm deep, visible only inside a narrow
// cone (8-22 degrees; some only from below or above) and there only through gaps (fragments as the
// camera moves); crooked wire (random turn per LED); 220 steady far lights / sky patches; 20 % of the
// LEDs with a dimmer reflection 6-14 px away.
#include <chrono>
#include <thread>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "engine_impl.hpp"
#include "live_common.hpp"

using namespace live;

namespace {

// ---------------------------------------------------------------- random numbers

struct R {
    m3d::Rng rng;
    explicit R(uint64_t s) : rng(s) {}
    double u() { return (rng.next() + 0.5) / 4294967296.0; }
    double u(double a, double b) { return a + (b - a) * u(); }
    double n() {
        double a = u(), b = u();
        return std::sqrt(-2 * std::log(a)) * std::cos(2 * PI * b);
    }
    double n(double s) { return s * n(); }
    int poisson(double lam) {
        double L = std::exp(-lam), p = 1;
        int k = 0;
        do {
            k++;
            p *= u();
        } while (p > L && k < 1000);
        return k - 1;
    }
};

// ---------------------------------------------------------------- settings

struct Args {
    int leds = 1600, rounds = 2;
    std::string walk = "all", plan, rec, truth, csv, json;
    uint64_t seed = 1;
    bool hard = false, easy = false, threaded = false, quiet = false, verbose = false;
    double duration = 0;
    int debug_led = 0;
    double speed = 0;      // threaded mode: data time runs at most `speed` x wall time (0 = flat out)
    double noise = 1;      // multiplier on the grey noise spots (stress: more spots per frame)
    bool hunt = false;     // --hunt: hard tree, `laps` laps at lap_speed, then follow the engine's HuntTarget
    int laps = 2;
    double lap_speed = 0.2, total = 480;
    double cone_lo = 8, cone_hi = 22;   // deep LEDs' visibility cone, half-angle (deg)
    bool deep = false;     // "hard tree" (real spruce): deep LEDs in narrow cones, crooked wire,
                           // a static horizon/sky band, reflections next to LEDs
};

struct Phys {
    double f_true = 1320, f_engine = 1300, k1 = 0.03;
    double W = 1920, H = 1440;
    double fps = 30, drop = 0.05, exposure = 0.001, readout = 0.020;
    double latency = 0.060, reply = 0.010;
    double drift = 30e-6, chain_spread = 0.012;
    double shake_deg = 0.35, jerk_rate = 0.1, jerk_deg = 1.5;
    double chroma_noise = 3.0, hue_noise = 2.0, led_hue = 3.0;
    double px_noise = 0.25, glow_px_noise = 1.2;
    double noise_frac = 0.33;       // grey noise spots per LED spot (=> 25 % of all spots)
    int false_spots = 3;
    double depth_mix[3] = {0.55, 0.30, 0.15};   // shallow (0-2 cm), medium (2-6), deep (6-15)
    bool glow = true, merges = true, noise = true;
    double fail_rate = 0.0;         // "M" commands that never get a reply
    // --deep
    bool deep = false;
    double deep_frac = 0.30;        // LEDs deep inside: visible only in a narrow cone, through gaps
    double refl_frac = 0.10;        // LEDs with a dimmer second spot 6-14 px away (needles)
    double crooked_deg = 25;        // random turn of the wire per LED (unrolled cone)
    int horizon = 220;              // static far lights / bright sky patches (no code)
    double cone_lo = 8, cone_hi = 22;
};

constexpr double TREE_H = 2.0, TREE_R = 0.8;
const double LUMA[3] = {0.85, 1.0, 0.75};   // the real recordings see about as many spots in each sync colour
const double HUE[3] = {-20, -172, 115};     // degrees, like the real camera (see NOTES.md)
const double SATK[3] = {1.0, 0.75, 1.15};

// ---------------------------------------------------------------- the tree

struct Led {
    Vec3 P, n;               // position, outward surface normal
    double depth = 0;        // into the foliage, m
    double u = 0.5;          // fixed transparency threshold
    Vec3 bias;               // glow centroid bias
    double hue[3] = {0, 0, 0};
    double gain = 1, glow_gain = 0.3;
    double sigma = 2.5, glow_sigma = 5.5;   // blob widths (px): optics vs light scattered by foliage
    double delay = 0;        // update delay after a slot edge (position along the chain)
    // --deep
    bool deep = false;
    Vec3 axis = Vec3::UnitZ();      // visible only within acos(cone_cos) of this direction
    double cone_cos = 1;
    Vec3 gk = Vec3::Zero();         // gap pattern: visible where sin(gk . view + gph) > gthr
    double gph = 0, gthr = 0;
    bool refl = false;
    double rdx = 0, rdy = 0, rgain = 0.4;
};

std::vector<Led> make_tree(const Config &cfg, const Phys &ph, R &rng, double az_lo, double az_span) {
    const double L = std::hypot(TREE_H, TREE_R), Phi = 2 * PI * TREE_R / L;
    const double s_min = 0.12, s_max = L - 0.04;
    const int n = cfg.n_leds, cl = std::max(1, cfg.column_len);
    std::vector<Led> leds(n);
    // Chains -> positions along the chain (the update delay) and spiral sense.
    std::vector<int> chain_of(n), pos_in(n);
    {
        int id = 0;
        for (size_t c = 0; c < cfg.chains.size(); c++)
            for (int k = 0; k < cfg.chains[c] && id < n; k++, id++) {
                chain_of[id] = int(c);
                pos_in[id] = k;
            }
        for (; id < n; id++) chain_of[id] = 0, pos_in[id] = id;
    }
    const double phi_lo = az_lo * Phi / (2 * PI), phi_span = az_span * Phi / (2 * PI);
    for (int c0 = 0; c0 < n; c0 += cl) {
        const int sense = (chain_of[c0] % 2) ? 1 : -1;
        double s0 = std::sqrt(rng.u() * (s_max * s_max - s_min * s_min) + s_min * s_min);
        double p0 = phi_lo + rng.u() * phi_span;
        double u = s0 * std::cos(p0), v = s0 * std::sin(p0);
        double psi = sense * rng.u(30, 70) * DEG;
        double dx = std::cos(p0 + psi), dy = std::sin(p0 + psi);
        auto draw_depth = [&]() {
            double q = rng.u();
            if (q < ph.depth_mix[0]) return rng.u(0.0, 0.02);
            if (q < ph.depth_mix[0] + ph.depth_mix[1]) return rng.u(0.02, 0.06);
            return rng.u(0.06, 0.15);
        };
        double depth = draw_depth();
        for (int r = 0; r < cl && c0 + r < n; r++) {
            Led &l = leds[c0 + r];
            double s = std::hypot(u, v), phi = std::atan2(v, u);
            double th = phi * 2 * PI / Phi;
            double rr = s * TREE_R / L, z = TREE_H - s * TREE_H / L;
            Vec3 surf(rr * std::cos(th), rr * std::sin(th), z);
            l.n = Vec3(std::cos(th) * TREE_H / L, std::sin(th) * TREE_H / L, TREE_R / L).normalized();
            l.depth = std::min(depth, 0.8 * rr);
            l.P = surf - l.depth * l.n;
            l.u = rng.u();
            Vec3 t1 = l.n.cross(Vec3::UnitZ());
            if (t1.norm() < 1e-6) t1 = Vec3::UnitX();
            t1.normalize();
            Vec3 t2 = l.n.cross(t1);
            double a = rng.u(0, 2 * PI);
            Vec3 dir = (l.n + 0.8 * (std::cos(a) * t1 + std::sin(a) * t2)).normalized();
            l.bias = rng.u(0.02, 0.06) * dir;
            for (double &h : l.hue) h = rng.n(ph.led_hue);
            l.gain = std::exp(rng.n(0.25));
            l.glow_gain = rng.u(0.2, 0.45);
            // Real curtain blobs: sigma_eff median 2.5 px, 90 % below 4.3 px.
            l.sigma = 2.5 * std::exp(rng.n(0.2));
            l.glow_sigma = rng.u(4.5, 7.0);
            l.delay = ph.chain_spread * double(pos_in[c0 + r]) / 400.0;
            // Next LED: 10 cm of wire, part of it going in or out of the foliage, the rest a
            // straight line in the unrolled cone; reflected at the top, the bottom and the ends of
            // the azimuth range.
            double next_depth = draw_depth();
            double dd = next_depth - depth;
            if (std::abs(dd) > 0.08) {
                next_depth = depth + (dd > 0 ? 0.08 : -0.08);
                dd = next_depth - depth;
            }
            depth = next_depth;
            const double step = std::sqrt(0.01 - dd * dd);
            if (ph.deep && ph.crooked_deg > 0) {
                double turn = rng.n(ph.crooked_deg * DEG), c = std::cos(turn), sn = std::sin(turn);
                double ndx = c * dx - sn * dy, ndy = sn * dx + c * dy;
                dx = ndx;
                dy = ndy;
            }
            for (int tries = 0; tries < 4; tries++) {
                double nu = u + step * dx, nv = v + step * dy;
                double ns = std::hypot(nu, nv), nphi = std::atan2(nv, nu);
                bool bad_s = ns > s_max || ns < s_min;
                double rel = std::remainder(nphi - phi_lo - phi_span / 2, 2 * PI);
                bool bad_p = az_span < 2 * PI - 1e-6 && std::abs(rel) > phi_span / 2;
                if (!bad_s && !bad_p) {
                    u = nu;
                    v = nv;
                    break;
                }
                double ru = u / s, rv = v / s;   // radial unit at the current point
                if (bad_s) {
                    double d = dx * ru + dy * rv;
                    dx -= 2 * d * ru;
                    dy -= 2 * d * rv;
                } else {
                    double tu = -rv, tv = ru;
                    double d = dx * tu + dy * tv;
                    dx -= 2 * d * tu;
                    dy -= 2 * d * tv;
                }
            }
        }
    }
    if (ph.deep) {
        for (Led &l : leds) {
            if (rng.u() < ph.deep_frac) {
                l.deep = true;
                // Deep inside: 15-35 cm towards the trunk (at most 85 % of the way).
                Vec3 surf = l.P + l.depth * l.n;
                double rr = std::hypot(surf.x(), surf.y());
                double d = std::min(rng.u(0.15, 0.35), 0.85 * rr);
                l.depth = d;
                l.P = surf - d * l.n;
                double q = rng.u();
                Vec3 out = l.n;
                if (q < 0.30) out = (l.n + Vec3(0, 0, -1.6)).normalized();        // from below, looking up
                else if (q < 0.45) out = (l.n + Vec3(0, 0, 1.2)).normalized();    // from above
                else out = (l.n + 0.5 * Vec3(rng.n(), rng.n(), rng.n())).normalized();
                l.axis = out;
                l.cone_cos = std::cos(rng.u(ph.cone_lo, ph.cone_hi) * DEG);
                l.gk = Vec3(rng.n(), rng.n(), rng.n()) * rng.u(25, 60);         // gaps every 3-8 degrees
                l.gph = rng.u(0, 2 * PI);
                l.gthr = rng.u(-0.2, 0.4);
                l.gain *= rng.u(0.3, 0.7);
            }
            if (rng.u() < ph.refl_frac) {
                l.refl = true;
                double a = rng.u(0, 2 * PI), r = rng.u(6, 14);
                l.rdx = r * std::cos(a);
                l.rdy = r * std::sin(a);
                l.rgain = rng.u(0.3, 0.5);
            }
        }
    }
    return leds;
}

// ---------------------------------------------------------------- the phone

struct Walk {
    int mode = 0;            // 0 all, 1 half, 2 quarter
    double r0 = 2.4, speed = 0.12, t_go = 3.0, az0 = 0, az_c = 0;
    double p1 = 0, p2 = 0, p3 = 0;
    double shake = 0.35 * DEG;
    std::vector<std::pair<double, Vec3>> jerks;   // (time, rotation vector)
    double yaw = 0;          // game rotation vector heading

    double azimuth(double t) const {
        double s = speed * std::max(0.0, t - t_go);
        if (mode == 0) return az0 - s / r0;
        double half = mode == 1 ? PI / 2 : PI / 4;
        double arc = 2 * half * r0;               // path length of one traverse
        double x = std::fmod(s / arc, 2.0);       // 0..2: there and back
        double tri = x < 1 ? x : 2 - x;           // 0..1
        return az_c - half + 2 * half * tri;
    }
    // --hunt: after t_keys the camera follows keyed positions / look-at points (0.1 s apart, appended
    // by the hunt walker as the run goes), linearly interpolated.
    double t_keys = 1e18;
    std::vector<std::array<double, 7>> keys;   // t, C xyz, look-at xyz

    void base(double t, Vec3 &C, Vec3 &target) const {
        double az = azimuth(t);
        double r = r0 + 0.3 * std::sin(0.21 * t + p1);
        C = Vec3(r * std::cos(az), r * std::sin(az), 1.2 + 0.2 * std::sin(0.17 * t + p2));
        target = Vec3(0.05 * std::sin(0.5 * t), 0.05 * std::cos(0.37 * t), 1.0 + 0.45 * std::sin(0.11 * t + p3));
    }
    void keyed(double t, Vec3 &C, Vec3 &target) const {
        if (keys.empty() || t <= keys.front()[0]) { base(std::min(t, t_keys), C, target); return; }
        size_t k = size_t(std::upper_bound(keys.begin(), keys.end(), t,
                                           [](double v, const std::array<double, 7> &a) { return v < a[0]; }) -
                          keys.begin());
        if (k >= keys.size()) k = keys.size() - 1;
        const auto &a = keys[k - 1], &b = keys[k];
        double u = b[0] > a[0] ? std::min(1.0, std::max(0.0, (t - a[0]) / (b[0] - a[0]))) : 1.0;
        C = Vec3(a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * (b[3] - a[3]));
        target = Vec3(a[4] + u * (b[4] - a[4]), a[5] + u * (b[5] - a[5]), a[6] + u * (b[6] - a[6]));
    }
    // Camera centre and world -> camera rotation at time t.
    void at(double t, Vec3 &C, Mat3 &Rcw) const {
        Vec3 target;
        if (t >= t_keys) keyed(t, C, target);
        else base(t, C, target);
        Vec3 z = (target - C).normalized();
        Vec3 down(0, 0, -1);
        Vec3 x = (down - down.dot(z) * z).normalized();   // portrait: image x points down
        Vec3 y = z.cross(x);
        Mat3 Rwc;
        Rwc.col(0) = x;
        Rwc.col(1) = y;
        Rwc.col(2) = z;
        double roll = 0.05 * std::sin(0.3 * t);
        Vec3 w(shake * (0.5 * std::sin(2 * PI * 2.3 * t + 1) + 0.3 * std::sin(2 * PI * 5.1 * t + 2) +
                        0.2 * std::sin(2 * PI * 8.7 * t + 3)),
               shake * (0.5 * std::sin(2 * PI * 1.9 * t + 4) + 0.3 * std::sin(2 * PI * 4.3 * t + 5) +
                        0.2 * std::sin(2 * PI * 7.9 * t + 6)),
               roll + shake * 0.5 * std::sin(2 * PI * 3.1 * t + 7));
        for (auto &j : jerks) {
            double d = t - j.first;
            if (d > -0.3 && d < 0.3) w += j.second * 0.5 * (1 + std::cos(PI * d / 0.3));
        }
        Rwc = Rwc * m3d::exp_so3(w);
        Rcw = Rwc.transpose();
    }
};

// device -> world (game rotation vector) for a camera rotation.
Eigen::Quaterniond device_quat(const Mat3 &Rcw, double yaw) {
    Mat3 Ryaw = Eigen::AngleAxisd(yaw, Vec3::UnitZ()).toRotationMatrix();
    Mat3 Rwd = Ryaw * Rcw.transpose() * r_dev_cam().transpose();
    return Eigen::Quaterniond(Rwd).normalized();
}

// ---------------------------------------------------------------- the ESP32

struct Esp {
    const Config *cfg = nullptr;
    std::vector<char> lit;
    bool code_on = false;
    double t_k = 0, drift = 0, hz = 10;
    int level = 2;
    std::vector<char> hunt;   // like the firmware: hunt LEDs show word[abs % 12], no sync, at hunt_level
    int hunt_level = 8;
    int level_of(int i) const { return !hunt.empty() && hunt[i] ? hunt_level : level; }
    // Colour of LED i at phone time t: -1 dark, 0..2.
    int colour(const std::vector<Led> &leds, int i, double t) const {
        if (!lit[i]) return -1;
        if (!code_on) return 0;   // steady red (calibration state)
        double tau = (t - leds[i].delay - t_k) * (1 + drift);
        if (tau < 0) return 0;
        long long slot = (long long)std::floor(tau * 1000.0 / std::round(1000.0 / hz));
        if (!hunt.empty() && hunt[i]) return cfg->codes[i][pmod(slot, CODE_DATA)];
        int s = pmod(slot, CODE_PERIOD);
        return s < CODE_SYNC ? s : cfg->codes[i][s - CODE_SYNC];
    }
};

struct PendingCmd {
    double t_effect, t_reply;
    std::string cmd;
    bool fail;
};

// ---------------------------------------------------------------- rendering

struct Cam {
    Vec3 C;
    Mat3 R;
};

struct SpotEx {
    Spot s;
    double w;       // brightness weight for merging
    int src = -1;   // LED index (0-based) that made it, -1 noise / lamp
};

class Renderer {
public:
    const Phys &ph;
    const std::vector<Led> &leds;
    const Esp &esp;
    R &rng;
    std::vector<Vec3> false_pts;
    std::vector<std::array<double, 3>> false_col;   // cr, cb, peak

    Renderer(const Phys &p, const std::vector<Led> &l, const Esp &e, R &r) : ph(p), leds(l), esp(e), rng(r) {}

    bool project(const Cam &c, const Vec3 &X, double &px, double &py, double &z) const {
        Vec3 Y = c.R * (X - c.C);
        z = Y.z();
        if (z < 0.3) return false;
        double u = Y.x() / z, v = Y.y() / z, d = 1 + ph.k1 * (u * u + v * v);
        px = ph.f_true * u * d + ph.W / 2;
        py = ph.f_true * v * d + ph.H / 2;
        return true;
    }

    // The camera at image row fraction yr (rolling shutter), between the first and last row.
    static Cam lerp(const Cam &a, const Cam &b, const Vec3 &w, double yr) {
        Cam c;
        c.C = a.C + yr * (b.C - a.C);
        c.R = m3d::exp_so3(yr * w) * a.R;
        return c;
    }

    void render(const Walk &walk, double tf, std::vector<Spot> &out, int &n_led_spots) {
        Cam top, bot;
        walk.at(tf - t_phone0 + ph.exposure / 2, top.C, top.R);
        walk.at(tf - t_phone0 + ph.exposure / 2 + ph.readout, bot.C, bot.R);
        Vec3 w = m3d::log_so3(bot.R * top.R.transpose());
        dbg_vis = false;
        std::vector<SpotEx> sp;
        sp.reserve(800);
        const int n = int(leds.size());
        for (int i = 0; i < n; i++) {
            if (diag && count_potential && leds[i].deep) {
                // Could the camera see this deep LED now if it were lit (cone, gaps, in the image)?
                const Led &l = leds[i];
                Cam mid = lerp(top, bot, w, 0.5);
                Vec3 vh = (mid.C - l.P).normalized();
                double px, py, z;
                if (l.axis.dot(vh) >= l.cone_cos && std::sin(l.gk.dot(vh) + l.gph) >= l.gthr && project(mid, l.P, px, py, z) &&
                    px >= 0 && py >= 0 && px < ph.W && py < ph.H)
                    (*diag)[i].potential++;
            }
            if (!esp.lit[i]) continue;
            if (diag) (*diag)[i].lit_frames++;
            const Led &l = leds[i];
            // Visibility from the middle of the frame.
            Cam mid = lerp(top, bot, w, 0.5);
            Vec3 v = mid.C - l.P;
            double dist = v.norm();
            Vec3 vh = v / dist;
            double cv = l.n.dot(vh);
            bool direct = false, glow = false;
            if (l.deep) {
                // Only through a narrow tunnel in the branches, and even there through gaps.
                if (l.axis.dot(vh) < l.cone_cos) continue;
                if (std::sin(l.gk.dot(vh) + l.gph) < l.gthr) continue;
                direct = true;
            } else {
                if (cv <= 0.05) continue;
                // Foliage between the LED and the camera: P(direct) falls with depth and viewing angle;
                // a fixed per-LED threshold keeps it coherent over time (a branch stays where it is).
                double path = l.depth / std::max(cv, 0.15);
                direct = std::exp(-path / 0.06) > l.u;
                if (!direct) {
                    if (!ph.glow || path > 0.15 || cv < 0.15) continue;
                    glow = true;
                }
            }
            if (diag) {
                if (!esp.hunt.empty() && esp.hunt[i]) (*diag)[i].hunt_vis++;
                (*diag)[i].vis_frames++;
                if (glow) (*diag)[i].glow_frames++;
            }
            Vec3 X = l.P;
            if (glow) {
                Vec3 tang = vh - l.n * l.n.dot(vh);
                X = l.P + l.bias + 0.4 * l.depth * tang;
            }
            double px, py, z;
            if (!project(mid, X, px, py, z)) continue;
            double yr = std::min(1.0, std::max(0.0, py / ph.H));
            Cam rc = lerp(top, bot, w, yr);
            if (!project(rc, X, px, py, z)) continue;
            yr = std::min(1.0, std::max(0.0, py / ph.H));
            if (px < 0 || py < 0 || px >= ph.W || py >= ph.H) continue;
            double t_row = tf + ph.readout * yr + ph.exposure / 2;
            // Colour over the exposure (three samples).
            double cr = 0, cb = 0, lum = 0;
            int lit_n = 0;
            for (int k = 0; k < 3; k++) {
                int c = esp.colour(leds, i, t_row + (k - 1) * ph.exposure / 2.5);
                if (c < 0) continue;
                lit_n++;
                double hue = (HUE[c] + l.hue[c] + rng.n(ph.hue_noise)) * DEG;
                double base = 170 * LUMA[c] * l.gain * (2.4 / dist) * (2.4 / dist) * esp.level_of(i) / 2.0;
                double sat = std::min(110.0, SATK[c] * (10 + 0.45 * std::min(base, 200.0)));
                if (glow) sat *= 0.4;
                cr += base * sat * std::cos(hue);
                cb += base * sat * std::sin(hue);
                lum += base;
            }
            if (!lit_n || lum <= 0) continue;
            double peak = lum / lit_n;
            if (glow) peak *= l.glow_gain;
            peak = std::min(255.0, peak);
            if (peak < 20) continue;
            Spot s;
            double pn = glow ? ph.glow_px_noise : ph.px_noise;
            s.x = float(px + rng.n(pn));
            s.y = float(py + rng.n(pn));
            // A blob above the threshold (20) of a profile with this width: r = sigma sqrt(2 ln(peak / 20)).
            double sg = (glow ? l.glow_sigma : l.sigma) * std::exp(rng.n(0.15));
            s.r = float(std::max(0.8, sg * std::sqrt(2 * std::log(std::max(1.05, peak / 20.0)))));
            s.cr = float(128 + cr / lum + rng.n(ph.chroma_noise));
            s.cb = float(128 + cb / lum + rng.n(ph.chroma_noise));
            s.peak = float(peak);
            sp.push_back({s, peak, i});
            if (l.refl && !glow && peak * l.rgain >= 20) {
                Spot r2 = s;
                r2.x = float(s.x + l.rdx + rng.n(0.5));
                r2.y = float(s.y + l.rdy + rng.n(0.5));
                r2.peak = float(peak * l.rgain);
                r2.r = float(std::max(0.8, 2.0 * std::sqrt(2 * std::log(std::max(1.05, r2.peak / 20.0)))));
                if (r2.x >= 0 && r2.y >= 0 && r2.x < ph.W && r2.y < ph.H) sp.push_back({r2, r2.peak, i});
            }
            if (i + 1 == debug_led) {
                dbg_vis = true;
                dbg_glow = glow;
                dbg_spot = s;
            }
        }
        n_led_spots = int(sp.size());
        // Merge spots closer than 4 px: one blob, brightness-weighted.
        if (ph.merges) merge(sp);
        out.clear();
        src_spots.clear();
        for (auto &e : sp) {
            out.push_back(e.s);
            src_spots.push_back({e.s.x, e.s.y, e.src});
        }
        if (ph.noise) {
            // Grey noise: dim fragments near the LEDs and random ones.
            int nn = rng.poisson(ph.noise_frac * n_led_spots);
            for (int k = 0; k < nn; k++) {
                Spot s;
                if (!out.empty() && rng.u() < 0.6) {
                    const Spot &b = out[size_t(rng.u() * out.size()) % out.size()];
                    double a = rng.u(0, 2 * PI), d = rng.u(6, 20);
                    s.x = float(b.x + d * std::cos(a));
                    s.y = float(b.y + d * std::sin(a));
                } else {
                    s.x = float(rng.u(0, ph.W));
                    s.y = float(rng.u(0, ph.H));
                }
                if (s.x < 0 || s.y < 0 || s.x >= ph.W || s.y >= ph.H) continue;
                s.r = float(rng.u(0.8, 1.2));
                s.cr = float(130 + rng.n(4));
                s.cb = float(124 + rng.n(4));
                s.peak = float(rng.u(20, 23));
                out.push_back(s);
            }
            // Persistent false spots (reflections, a lamp): steady colour, no code.
            Cam mid = lerp(top, bot, w, 0.5);
            for (size_t k = 0; k < false_pts.size(); k++) {
                double px, py, z;
                if (!project(mid, false_pts[k], px, py, z)) continue;
                if (px < 0 || py < 0 || px >= ph.W || py >= ph.H) continue;
                Spot s;
                s.x = float(px + rng.n(0.3));
                s.y = float(py + rng.n(0.3));
                s.r = 2.5f;
                s.cr = float(false_col[k][0] + rng.n(3));
                s.cb = float(false_col[k][1] + rng.n(3));
                s.peak = float(false_col[k][2]);
                out.push_back(s);
            }
        }
        // The detector reports spots in raster order.
        std::sort(out.begin(), out.end(), [](const Spot &a, const Spot &b) {
            return int(a.y) != int(b.y) ? a.y < b.y : a.x < b.x;
        });
    }

    double t_phone0 = 0;
    struct Diag {
        int lit_frames = 0, vis_frames = 0, glow_frames = 0, hunt_vis = 0, potential = 0;
    };
    std::vector<Diag> *diag = nullptr;
    bool count_potential = false;   // --hunt, after the laps
    struct Src {
        float x, y;
        int led;
    };
    std::vector<Src> src_spots;     // the LED spots of the last frame and their LED (0-based)
    int debug_led = 0;
    bool dbg_vis = false, dbg_glow = false;
    Spot dbg_spot{};

private:
    static void merge(std::vector<SpotEx> &sp) {
        if (sp.size() < 2) return;
        std::sort(sp.begin(), sp.end(), [](const SpotEx &a, const SpotEx &b) { return a.w > b.w; });
        const double cell = 8.0;
        std::map<long long, std::vector<int>> grid;
        std::vector<char> keep(sp.size(), 1);
        auto key = [&](double x, double y) { return (long long)(std::floor(x / cell)) * 100000 + (long long)std::floor(y / cell); };
        for (size_t i = 0; i < sp.size(); i++) {
            int into = -1;
            long long gx = (long long)std::floor(sp[i].s.x / cell), gy = (long long)std::floor(sp[i].s.y / cell);
            for (long long a = gx - 1; a <= gx + 1 && into < 0; a++)
                for (long long b = gy - 1; b <= gy + 1 && into < 0; b++) {
                    auto it = grid.find(a * 100000 + b);
                    if (it == grid.end()) continue;
                    for (int j : it->second)
                        if (std::hypot(sp[j].s.x - sp[i].s.x, sp[j].s.y - sp[i].s.y) < 4.0) {
                            into = j;
                            break;
                        }
                }
            if (into < 0) {
                grid[key(sp[i].s.x, sp[i].s.y)].push_back(int(i));
                continue;
            }
            keep[i] = 0;
            SpotEx &a = sp[into];
            const SpotEx &b = sp[i];
            double wa = a.w, wb = b.w, ws = wa + wb;
            double d = std::hypot(a.s.x - b.s.x, a.s.y - b.s.y);
            a.s.x = float((a.s.x * wa + b.s.x * wb) / ws);
            a.s.y = float((a.s.y * wa + b.s.y * wb) / ws);
            a.s.cr = float(128 + ((a.s.cr - 128) * wa + (b.s.cr - 128) * wb) / ws);
            a.s.cb = float(128 + ((a.s.cb - 128) * wa + (b.s.cb - 128) * wb) / ws);
            a.s.r = float(std::max(a.s.r, b.s.r) + d / 2);
            a.s.peak = std::max(a.s.peak, b.s.peak);
            a.w = ws;
        }
        size_t w = 0;
        for (size_t i = 0; i < sp.size(); i++)
            if (keep[i]) sp[w++] = sp[i];
        sp.resize(w);
    }
};

// The calibration's colour model: Gaussians fitted to what this camera model produces.
ColourModel calib_model(const Phys &ph, R &rng) {
    ColourModel m;
    for (int c = 0; c < 4; c++) {
        double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
        const int n = 4000;
        for (int k = 0; k < n; k++) {
            double x, y;
            if (c < 3) {
                double dist = rng.u(1.8, 3.2);
                double base = std::min(255.0, 170 * LUMA[c] * std::exp(rng.n(0.25)) * (2.4 / dist) * (2.4 / dist));
                double sat = std::min(110.0, SATK[c] * (10 + 0.45 * std::min(base, 200.0)));
                double hue = (HUE[c] + rng.n(ph.led_hue) + rng.n(ph.hue_noise)) * DEG;
                x = 128 + sat * std::cos(hue) + rng.n(ph.chroma_noise);
                y = 128 + sat * std::sin(hue) + rng.n(ph.chroma_noise);
            } else {
                x = 130 + rng.n(4);
                y = 124 + rng.n(4);
            }
            sx += x;
            sy += y;
            sxx += x * x;
            sxy += x * y;
            syy += y * y;
        }
        double mx = sx / n, my = sy / n;
        ColourModel::Gauss g{mx, my, sxx / n - mx * mx + 1, sxy / n - mx * my, syy / n - my * my + 1};
        if (c < 3) m.rgb[c] = g;
        else m.grey = g;
    }
    m.valid = true;
    return m;
}

const char *phase_name(Phase p) {
    switch (p) {
        case Phase::Idle: return "idle";
        case Phase::Bootstrap: return "boot";
        case Phase::Mapping: return "map";
        case Phase::Stubborn: return "stub";
        case Phase::Finished: return "done";
    }
    return "?";
}

const char *phrase_name(Phrase p) {
    static const char *names[] = {"None",      "PointAtTree", "Calibrating", "Ready",     "WalkLeft",   "KeepGoing",
                                  "Slower",    "PointAtLights", "HoldStill",  "Closer",    "Further",    "FilmTop",
                                  "FilmBottom", "TurnBack",    "OtherSide",   "StayHere",  "Half",       "AlmostDone",
                                  "Done",      "DoneMissing", "NoContact",   "Great",     "LostMap",   "HuntHere",
                                  "FilmFromBelow", "FilmFromAbove", "FoundSome"};
    int k = int(p);
    return k >= 0 && k < int(Phrase::COUNT) ? names[k] : "?";
}

std::string find_plan(const std::string &given, const char *argv0) {
    if (!given.empty()) return given;
    std::string dir = argv0;
    size_t sl = dir.find_last_of('/');
    dir = sl == std::string::npos ? "." : dir.substr(0, sl);
    for (std::string p : {dir + "/../../mapper/app/src/main/assets/codeplan.json", std::string("mapper/app/src/main/assets/codeplan.json"),
                          std::string("../../mapper/app/src/main/assets/codeplan.json")}) {
        FILE *f = fopen(p.c_str(), "rb");
        if (f) {
            fclose(f);
            return p;
        }
    }
    return "mapper/app/src/main/assets/codeplan.json";
}

}  // namespace

int main(int argc, char **argv) {
    Args a;
    for (int i = 1; i < argc; i++) {
        std::string s = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) {
                fprintf(stderr, "missing value for %s\n", s.c_str());
                exit(2);
            }
            return argv[++i];
        };
        if (s == "--leds") a.leds = atoi(next().c_str());
        else if (s == "--rounds") a.rounds = atoi(next().c_str());
        else if (s == "--walk") a.walk = next();
        else if (s == "--seed") a.seed = strtoull(next().c_str(), nullptr, 10);
        else if (s == "--hard") a.hard = true;
        else if (s == "--easy") a.easy = true;
        else if (s == "--threaded") a.threaded = true;
        else if (s == "--rec") a.rec = next();
        else if (s == "--truth") a.truth = next();
        else if (s == "--csv") a.csv = next();
        else if (s == "--json") a.json = next();
        else if (s == "--plan") a.plan = next();
        else if (s == "--duration") a.duration = atof(next().c_str());
        else if (s == "--quiet") a.quiet = true;
        else if (s == "--verbose") a.verbose = true;
        else if (s == "--debug-led") a.debug_led = atoi(next().c_str());
        else if (s == "--speed") a.speed = atof(next().c_str());
        else if (s == "--noise") a.noise = atof(next().c_str());
        else if (s == "--deep") a.deep = true;
        else if (s == "--hunt") a.hunt = a.deep = true;
        else if (s == "--laps") a.laps = atoi(next().c_str());
        else if (s == "--lap-speed") a.lap_speed = atof(next().c_str());
        else if (s == "--total") a.total = atof(next().c_str());
        else if (s == "--cone") {
            std::string v = next();
            a.cone_lo = atof(v.c_str());
            size_t c = v.find(',');
            a.cone_hi = c == std::string::npos ? a.cone_lo : atof(v.c_str() + c + 1);
        }
        else {
            fprintf(stderr, "unknown option %s\n", s.c_str());
            return 2;
        }
    }
    Phys ph;
    if (a.hard) {
        ph.shake_deg = 0.8;
        ph.jerk_rate = 0.2;
        ph.chroma_noise = 6.0;
        ph.hue_noise = 4.0;
        ph.led_hue = 5.0;
        ph.px_noise = 0.4;
        ph.false_spots = 6;
        ph.depth_mix[0] = 0.40;
        ph.depth_mix[1] = 0.35;
        ph.depth_mix[2] = 0.25;
        ph.fail_rate = 0.02;
        ph.drift = 45e-6;
    }
    ph.deep = a.deep;
    ph.cone_lo = a.cone_lo;
    ph.cone_hi = a.cone_hi;
    if (a.easy) {
        ph.glow = ph.merges = ph.noise = false;
        ph.drop = 0;
        ph.shake_deg = 0.1;
        ph.jerk_rate = 0;
        ph.false_spots = 0;
        ph.depth_mix[0] = 1;
        ph.depth_mix[1] = ph.depth_mix[2] = 0;
    }
    const int mode = a.walk == "half" ? 1 : a.walk == "quarter" ? 2 : 0;
    ph.noise_frac *= a.noise;

    livetools::Plan plan = livetools::load_plan(find_plan(a.plan, argv[0]), a.leds);
    Config cfg = plan.cfg;
    cfg.width = int(ph.W);
    cfg.height = int(ph.H);
    cfg.focal_px = ph.f_engine;
    cfg.led_spacing_m = 0.10;
    cfg.walk_mode = mode;
    cfg.code_hz = 10;
    cfg.max_lit = 600;
    const int N = cfg.n_leds;

    R rng(a.seed * 7777 + 1);
    Walk walk;
    walk.mode = mode;
    walk.shake = ph.shake_deg * DEG;
    walk.az0 = rng.u(0, 2 * PI);
    walk.az_c = walk.az0;
    walk.p1 = rng.u(0, 2 * PI);
    walk.p2 = rng.u(0, 2 * PI);
    walk.p3 = rng.u(0, 2 * PI);
    walk.yaw = rng.u(0, 2 * PI);
    if (a.hunt) walk.speed = a.lap_speed;
    double az_lo = 0, az_span = 2 * PI;
    if (mode == 1) { az_span = 220 * DEG; az_lo = walk.az_c - az_span / 2; }
    if (mode == 2) { az_span = 130 * DEG; az_lo = walk.az_c - az_span / 2; }
    std::vector<Led> leds = make_tree(cfg, ph, rng, az_lo, az_span);
    if (a.easy)
        for (Led &l : leds) l.u = 0;
    const double circ = mode == 0 ? 2 * PI * walk.r0 : (mode == 1 ? PI : PI / 2) * walk.r0;
    double duration = a.duration > 0 ? a.duration
                                     : walk.t_go + (mode == 0 ? a.rounds * circ : 2 * PI * walk.r0 * a.rounds) / walk.speed + 4;
    if (a.hunt) {
        walk.t_keys = walk.t_go + a.laps * circ / walk.speed;
        duration = a.duration > 0 ? a.duration : a.total;
    }
    (void)circ;
    for (double t = 0; t < duration; t += 1.0)
        if (rng.u() < ph.jerk_rate) walk.jerks.push_back({t + rng.u(), Vec3(rng.n(), rng.n(), rng.n()) * ph.jerk_deg * DEG / std::sqrt(3.0)});

    Esp esp;
    esp.cfg = &cfg;
    esp.lit.assign(N, 1);   // calibration left everything lit, steady red
    esp.drift = ph.drift;
    Renderer ren(ph, leds, esp, rng);
    ren.debug_led = a.debug_led;
    std::vector<Renderer::Diag> diag(N);
    ren.diag = &diag;
    const double T0 = 5000.0;   // phone clock at the start
    ren.t_phone0 = T0;
    for (int k = 0; k < ph.false_spots; k++) {
        double az = rng.u(0, 2 * PI), r = rng.u(3.5, 5.0);
        ren.false_pts.push_back(Vec3(r * std::cos(az), r * std::sin(az), rng.u(0.3, 2.2)));
        int kind = k % 3;
        if (kind == 0) ren.false_col.push_back({175, 105, rng.u(60, 140)});
        else if (kind == 1) ren.false_col.push_back({110, 170, rng.u(60, 140)});
        else ren.false_col.push_back({128, 128, rng.u(80, 200)});
    }

    if (ph.deep) {
        // A bright horizon / sky band and distant lamps: steady, some with dusk colours.
        for (int k = 0; k < ph.horizon; k++) {
            double az = rng.u(0, 2 * PI), r = rng.u(15, 30);
            ren.false_pts.push_back(Vec3(r * std::cos(az), r * std::sin(az), rng.u(0.5, 5.0)));
            double q = rng.u();
            if (q < 0.4) ren.false_col.push_back({rng.u(140, 160), rng.u(108, 120), rng.u(35, 120)});      // orange glow
            else if (q < 0.7) ren.false_col.push_back({rng.u(116, 124), rng.u(136, 150), rng.u(35, 100)}); // blue sky
            else ren.false_col.push_back({rng.u(125, 131), rng.u(125, 131), rng.u(40, 180)});              // white
        }
    }
    EngineOptions &eo = engine_options();
    eo.synchronous = !a.threaded;
    eo.verbose = a.verbose;
    Engine engine(cfg);
    auto *impl = static_cast<Engine::Impl *>(engine_internals(engine));
    ColourModel cm = calib_model(ph, rng);
    engine.set_colour_model(cm);

    std::unique_ptr<livetools::RecWriter> recw;
    if (!a.rec.empty()) {
        char hdr[512];
        snprintf(hdr, sizeof hdr,
                 "{\"width\": %d, \"height\": %d, \"focal\": %.1f, \"round\": \"live\", \"hz\": 10.0, \"level\": 2, "
                 "\"ts_source\": 1, \"app\": \"live_sim\", \"sim\": true, \"seed\": %llu, \"colour\": "
                 "[[%.2f, %.2f, %.2f, %.2f, %.2f], [%.2f, %.2f, %.2f, %.2f, %.2f], [%.2f, %.2f, %.2f, %.2f, %.2f], "
                 "[%.2f, %.2f, %.2f, %.2f, %.2f]]}",
                 int(ph.W), int(ph.H), ph.f_engine, (unsigned long long)a.seed, cm.rgb[0].mx, cm.rgb[0].my,
                 cm.rgb[0].cxx, cm.rgb[0].cxy, cm.rgb[0].cyy, cm.rgb[1].mx, cm.rgb[1].my, cm.rgb[1].cxx, cm.rgb[1].cxy,
                 cm.rgb[1].cyy, cm.rgb[2].mx, cm.rgb[2].my, cm.rgb[2].cxx, cm.rgb[2].cxy, cm.rgb[2].cyy, cm.grey.mx,
                 cm.grey.my, cm.grey.cxx, cm.grey.cxy, cm.grey.cyy);
        recw.reset(new livetools::RecWriter(a.rec, hdr));
    }
    FILE *csv = a.csv.empty() ? nullptr : fopen(a.csv.c_str(), "w");
    if (csv) fprintf(csv, "t,mapped,approx,seen,interp,merged,lit,phase,ms,azimuth,keyframes,pose\n");

    // Sensors: rotation at 50 Hz, gyro at 125 Hz, a little noise and a slow yaw drift.
    double t_rot = 0, t_gyro = 0;
    auto feed_sensors = [&](double upto) {
        while (t_rot <= upto) {
            Vec3 C;
            Mat3 Rcw;
            walk.at(t_rot, C, Rcw);
            double yaw = walk.yaw + 0.3 * DEG / 60 * t_rot;
            Mat3 Rn = m3d::exp_so3(Vec3(rng.n(), rng.n(), rng.n()) * 0.03 * DEG);
            Eigen::Quaterniond q = device_quat(Rn * Rcw, yaw);
            engine.rotation(T0 + t_rot, float(q.w()), float(q.x()), float(q.y()), float(q.z()));
            if (recw) recw->quat(T0 + t_rot, float(q.w()), float(q.x()), float(q.y()), float(q.z()));
            t_rot += 0.02;
        }
        while (t_gyro <= upto) {
            Vec3 C;
            Mat3 Ra, Rb;
            walk.at(t_gyro, C, Ra);
            walk.at(t_gyro + 0.002, C, Rb);
            // device-frame angular velocity: R_wd^T dR_wd/dt
            Mat3 Da = Ra.transpose() * r_dev_cam().transpose(), Db = Rb.transpose() * r_dev_cam().transpose();
            Vec3 w = m3d::log_so3(Da.transpose() * Db) / 0.002;
            w += Vec3(rng.n(), rng.n(), rng.n()) * 0.002;
            engine.gyro(T0 + t_gyro, float(w.x()), float(w.y()), float(w.z()));
            if (recw) recw->gyro(T0 + t_gyro, float(w.x()), float(w.y()), float(w.z()));
            t_gyro += 0.008;
        }
    };

    std::deque<PendingCmd> pending;
    std::map<std::string, int> phrase_count;
    std::vector<Spot> spots;
    int frame_no = 0, delivered = 0, done_at_240 = -1;
    double next_report = 10, t_started = -1, lost_frames_s = 0;
    double wall0 = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    const double dt = 1.0 / ph.fps;
    bool started = false;
    // ---- the hunt walker (--hunt): after the laps, follow the engine's HuntTarget like a person would:
    // walk there, then film the region from 0.5-1.1 m in a raster: sideways (+-60 deg, 14 s) and up and down
    // (+-55 deg over 50 s: from below looking up, from above looking down), at most 0.35 m/s.
    struct HuntWalker {
        bool init = false, have_target = false;
        Vec3 C = Vec3::Zero(), L = Vec3::Zero(), T = Vec3::Zero();
        double tau = 0, t_align = -1e9, t_target = -1e9;
        double sc = 1;
        Mat3 Ra = Mat3::Identity();
        Vec3 ta = Vec3::Zero();
        bool aligned = false;
        int targets = 0;
    } hw;
    // Pose statistics after the laps: frames by distance to the nearest LED.
    long close_frames = 0, close_valid = 0, close_dr = 0, hunt_track_ok = 0, hunt_track_bad = 0;
    long hunt_bad_kind[3] = {0, 0, 0};   // nothing lit there, another hunt LED, a normal LED
    double pitch_min = 0, pitch_max = 0;
    int n_led_spots = 0;
    long long total_spots = 0;
    double bucket_ms[6] = {0}, bucket_max[6] = {0}, snap_ms_max = 0;
    long bucket_n[6] = {0};
    for (;; frame_no++) {
        double ts = frame_no * dt + rng.n(0.0002);
        if (ts > duration) break;
        double t = T0 + ts;
        feed_sensors(ts + 0.03);
        // Command effects on the ESP32 (they happen before the reply).
        for (PendingCmd &c : pending) {
            if (c.t_effect > t || c.t_effect < 0) continue;
            c.t_effect = -1;
            if (c.fail) continue;
            if (c.cmd[0] == 'M') {
                std::vector<uint8_t> bits, hbits;
                if (decode_lit_hunt(c.cmd, bits, hbits)) {
                    esp.hunt.assign(N, 0);
                    for (int i = 0; i < N; i++) {
                        esp.hunt[i] = lit_has(hbits, i + 1);
                        esp.lit[i] = lit_has(bits, i + 1) || esp.hunt[i];
                    }
                }
            } else if (c.cmd[0] == 'W') {
                esp.hunt_level = std::max(1, std::min(255, atoi(c.cmd.c_str() + 1)));
            } else if (c.cmd[0] == 'K') {
                double hz = atof(c.cmd.c_str() + 1);
                if (hz <= 0) hz = esp.hz;
                if (!esp.code_on || hz != esp.hz) {
                    esp.code_on = true;
                    esp.hz = hz;
                    esp.t_k = c.t_reply - ph.reply;   // the ESP32 got it at t_effect
                }
            } else if (c.cmd[0] == 'V') {
                esp.level = std::max(1, atoi(c.cmd.c_str() + 1));
            }
        }
        // Command replies that are due.
        while (!pending.empty() && pending.front().t_reply <= t) {
            PendingCmd c = pending.front();
            pending.pop_front();
            if (c.fail) {
                engine.command_failed(c.cmd);
                continue;
            }
            std::string reply;
            char buf[96];
            if (c.cmd[0] == 'M') {
                int cnt = 0, h = 0;
                for (char v : esp.lit) cnt += v;
                for (char v : esp.hunt) h += v;
                if (h) snprintf(buf, sizeof buf, "Set: %d LEDs, hunt %d", cnt, h);
                else snprintf(buf, sizeof buf, "Set: %d LEDs", cnt);
            } else if (c.cmd[0] == 'W') {
                snprintf(buf, sizeof buf, "Hunt level %d", esp.hunt_level);
            } else if (c.cmd[0] == 'K') {
                int cnt = 0;
                for (char v : esp.lit) cnt += v;
                snprintf(buf, sizeof buf, "Code: %d LEDs, %.1f Hz, level %d", cnt, esp.hz, esp.level);
            } else if (c.cmd[0] == 'V') {
                snprintf(buf, sizeof buf, "Level %d", esp.level);
            } else {
                snprintf(buf, sizeof buf, "OK %s", c.cmd.c_str());
            }
            reply = buf;
            engine.command_done(c.t_reply, c.cmd, reply);
            if (recw) recw->text(c.t_reply, c.cmd + " -> " + reply);
        }
        if (!started && ts >= 0.3) {
            engine.start();
            started = true;
            t_started = ts;
        }
        if (a.speed > 0) {
            // Pace the camera like the phone does (scaled), so the worker thread gets its share.
            double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count() - wall0;
            double ahead = ts / a.speed - wall;
            if (ahead > 0) std::this_thread::sleep_for(std::chrono::duration<double>(ahead));
        }
        ren.count_potential = a.hunt && ts >= walk.t_keys;
        if (a.hunt && ts >= walk.t_keys - 1.5) {
            // Truth <- tree frame (for reading the engine's target), re-fitted every 5 s.
            if (ts - hw.t_align >= 5) {
                hw.t_align = ts;
                Snapshot sn = engine.snapshot();
                std::vector<Vec3> est, tru;
                for (int i = 0; i < N; i++)
                    if (sn.leds[i].status == LedStatus::Mapped) {
                        est.push_back(Vec3(sn.leds[i].x, sn.leds[i].y, sn.leds[i].z));
                        tru.push_back(leds[i].P);
                    }
                hw.aligned = est.size() >= 20 && livetools::align(est, tru, hw.sc, hw.Ra, hw.ta);
            }
            if (ts - hw.t_target >= 1.0 && hw.aligned) {
                hw.t_target = ts;
                Snapshot sn = engine.snapshot();
                if (sn.hunt.active) {
                    Vec3 T = hw.sc * hw.Ra * Vec3(sn.hunt.x, sn.hunt.y, sn.hunt.z) + hw.ta;
                    if (!hw.have_target || (T - hw.T).norm() > 0.3) hw.targets++;
                    hw.T = T;
                    hw.have_target = true;
                }
            }
            if (!hw.init) {
                hw.init = true;
                walk.base(walk.t_keys, hw.C, hw.L);
                walk.keys.push_back({walk.t_keys, hw.C.x(), hw.C.y(), hw.C.z(), hw.L.x(), hw.L.y(), hw.L.z()});
            }
            while (walk.keys.back()[0] < ts + 1.0) {
                const double tk = walk.keys.back()[0] + 0.1;
                Vec3 P, Lw;
                if (hw.have_target) {
                    hw.tau += 0.1;
                    const double az0 = std::atan2(hw.T.y(), hw.T.x());
                    // A raster: sideways +-60 deg every 8 s, up and down +-55 deg over 40 s, 0.5-1.1 m.
                    const double az = az0 + 60 * DEG * std::sin(2 * PI * hw.tau / 14);
                    const double el = 55 * DEG * std::sin(2 * PI * hw.tau / 50 + 1.0);
                    const double d = 0.5 + 0.6 * (0.5 + 0.5 * std::sin(2 * PI * hw.tau / 17));
                    P = hw.T + d * Vec3(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
                    P.z() = std::max(P.z(), 0.15);
                    Lw = hw.T;
                } else {
                    walk.base(tk, P, Lw);
                }
                Vec3 dC = P - hw.C, dL = Lw - hw.L;
                if (dC.norm() > 0.035) dC *= 0.035 / dC.norm();   // 0.35 m/s
                if (dL.norm() > 0.10) dL *= 0.10 / dL.norm();
                hw.C += dC;
                hw.L += dL;
                walk.keys.push_back({tk, hw.C.x(), hw.C.y(), hw.C.z(), hw.L.x(), hw.L.y(), hw.L.z()});
            }
        }
        bool drop = rng.u() < ph.drop;
        if (!drop) {
            ren.render(walk, t, spots, n_led_spots);
            total_spots += long(spots.size());
            const double ms_before = impl->ms_sum;
            engine.frame(t, ph.exposure, spots.data(), int(spots.size()));
            {
                double ms = impl->ms_sum - ms_before;
                int b = std::min(5, int(spots.size()) / 100);
                bucket_ms[b] += ms;
                bucket_n[b]++;
                bucket_max[b] = std::max(bucket_max[b], ms);
            }
            if (recw) recw->frame(t, ph.exposure, 3200, spots.data(), int(spots.size()));
            delivered++;
            if (a.hunt && ts >= walk.t_keys && impl->map_ready) {
                Vec3 Cc;
                Mat3 Rc;
                walk.at(ts + ph.exposure / 2, Cc, Rc);
                // Hunt-identified tracks: is the spot really that LED?
                for (int k : impl->tracker.active) {
                    const Track &tr = impl->tracker.tracks[size_t(k)];
                    if (tr.spot < 0 || !tr.led || !impl->hunt[size_t(tr.led - 1)]) continue;
                    int src = -2;
                    for (const auto &q : ren.src_spots)
                        if (std::abs(q.x - tr.x) < 0.01f && std::abs(q.y - tr.y) < 0.01f) src = q.led;
                    if (src == tr.led - 1) {
                        hunt_track_ok++;
                        continue;
                    }
                    hunt_track_bad++;
                    if (src < 0 && getenv("SIM_HUNT_DEBUG") && hunt_bad_kind[0] % 50 == 0) {
                        const Spot &sp = impl->kept_spots[size_t(tr.spot)];
                        printf("  hunt-id on a non-LED spot: t %.1f LED %d track %d age %d hits %d margin %.1f | spot (%.0f,%.0f) "
                               "pk %.0f r %.1f c (%.0f,%.0f) | wsum/n %.2f checks %d bits %x\n",
                               ts, tr.led, tr.id, tr.n_ob, tr.hits, tr.margin, sp.x, sp.y, sp.peak, sp.r, sp.cr, sp.cb,
                               tr.wsum / std::max(1, tr.n_ob), tr.checks, tr.check_bits);
                    }
                    if (src < 0) hunt_bad_kind[0]++;
                    else if (esp.hunt[size_t(src)]) hunt_bad_kind[1]++;
                    else hunt_bad_kind[2]++;
                }
                double dmin = 1e9;
                for (const Led &l : leds) dmin = std::min(dmin, (l.P - Cc).norm());
                if (dmin >= 0.5 && dmin <= 1.5) {
                    close_frames++;
                    close_valid += impl->pose_valid && impl->last_valid_frame == impl->frame_idx;
                    close_dr += !impl->pose_valid && impl->last_valid_frame >= 0 && t - impl->t_last_valid <= 3.0;
                }
                const double pitch = std::asin(std::max(-1.0, std::min(1.0, Rc.row(2).z()))) / DEG;
                pitch_min = std::min(pitch_min, pitch);
                pitch_max = std::max(pitch_max, pitch);
            }
            if (a.debug_led < 0 && frame_no % 30 == 0) {
                const TrackerStats &st = impl->tracker.stats;
                printf("trk %6.2f spots %3d matched %3d born %3d died %3d shift %.1f sim %d active %zu\n", ts,
                       int(spots.size()), st.matched, st.born, st.died, st.shift, st.sim_inliers,
                       impl->tracker.active.size());
            }
            if (a.debug_led > 0 && esp.lit[a.debug_led - 1]) {
                const double ph_H = ph.H;
                char line[512];
                int len = snprintf(line, sizeof line, "dbg %6.2f lit", ts);
                if (ren.dbg_vis) {
                    const Spot &q = ren.dbg_spot;
                    SpotColour sc;
                    impl->colour.eval(q.cr, q.cb, sc);
                    len += snprintf(line + len, sizeof line - len, " %s (%.0f,%.0f) pk %.0f r %.1f c (%.0f,%.0f) w %.2f l %.1f/%.1f/%.1f",
                                    ren.dbg_glow ? "GLOW" : "dir ", q.x, q.y, q.peak, q.r, q.cr, q.cb, sc.w, sc.l[0], sc.l[1], sc.l[2]);
                    // The engine's track at that spot.
                    for (int k : impl->tracker.active) {
                        const Track &tr = impl->tracker.tracks[k];
                        if (tr.spot < 0 || std::hypot(tr.x - q.x, tr.y - q.y) > 3) continue;
                        DecodeOut d;
                        std::vector<float> scr;
                        Decoder::decode(tr, impl->litc, d, scr);
                        int hb = 0;
                        float hm = 0;
                        bool hok = impl->hunt_decode(tr, hb, hm);
                        {
                            const TimingModel &tm = impl->clock.model;
                            const double phs = tm.phase(t, q.y / ph_H, ph.exposure);
                            const long long ab = (long long)std::floor(phs);
                            const int pred = cfg.codes[a.debug_led - 1][pmod(ab + impl->k_offset(), CODE_DATA)];
                            const int truth = esp.colour(leds, a.debug_led - 1, t + ph.readout * (q.y / ph_H) + ph.exposure / 2);
                            len += snprintf(line + len, sizeof line - len, " | pred %d true %d clean %d koff %lld", pred, truth,
                                            int(tm.clean(phs, ph.exposure)), impl->k_offset());
                        }
                        len += snprintf(line + len, sizeof line - len, " | H%d hunt %d/%d m %.1f assoc %d",
                                        int(!esp.hunt.empty() && esp.hunt[a.debug_led - 1]), int(hok), hb, hm, tr.assoc);
                        len += snprintf(line + len, sizeof line - len,
                                        " | trk %d age %d led %d cand %d m %.1f slots %d ent %d sync %.2f/%.1f st %d",
                                        tr.id, tr.n_ob, tr.led, d.best, d.margin, d.slots, d.entries, d.sync_mean,
                                        d.sync_w, int(impl->track_status(tr)));
                        break;
                    }
                } else {
                    len += snprintf(line + len, sizeof line - len, " not visible");
                }
                puts(line);
            }
        }
        for (const std::string &c : engine.take_commands()) {
            PendingCmd p;
            p.cmd = c;
            p.t_effect = t + ph.latency;
            p.t_reply = t + ph.latency + ph.reply;
            p.fail = c[0] == 'M' && rng.u() < ph.fail_rate;
            if (p.fail) p.t_reply = t + 0.5;
            pending.push_back(p);
        }
        for (Phrase p : engine.take_phrases()) {
            phrase_count[phrase_name(p)]++;
            if (!a.quiet && a.verbose) printf("  [%6.1f s] say %s\n", ts, phrase_name(p));
        }
        if (started && done_at_240 < 0 && ts - t_started >= 240) {
            Snapshot s = engine.snapshot();
            done_at_240 = s.mapped + s.approx;
        }
        if (ts >= next_report) {
            next_report += 10;
            auto sw0 = std::chrono::steady_clock::now();
            Snapshot s = engine.snapshot();
            snap_ms_max = std::max(snap_ms_max, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - sw0).count());
            double ms_mean = impl->frames_done ? impl->ms_sum / impl->frames_done : 0;
            if (!a.quiet)
                printf("[%5.0f s] mapped %4d approx %4d seen %4d merged %3d | lit %3d | %-4s | %4.1f ms/frame | "
                       "azimuth %3.0f | kf %4zu | spots %d | %s\n",
                       ts, s.mapped, s.approx, s.seen, s.merged, s.lit, phase_name(s.phase), ms_mean,
                       s.azimuth_covered_deg, impl->kfs.size(), int(spots.size()), s.pose_valid ? "pose" : "LOST");
            if (a.verbose) printf("          %s\n", s.status.c_str());
            if (csv)
                fprintf(csv, "%.1f,%d,%d,%d,%d,%d,%d,%s,%.2f,%.0f,%zu,%d\n", ts, s.mapped, s.approx, s.seen, s.interp,
                        s.merged, s.lit, phase_name(s.phase), ms_mean, s.azimuth_covered_deg, impl->kfs.size(),
                        int(s.pose_valid));
            fflush(stdout);
        }
        (void)lost_frames_s;
    }
    if (done_at_240 < 0) {
        Snapshot s = engine.snapshot();
        done_at_240 = s.mapped + s.approx;
    }
    engine.finish();
    for (Phrase p : engine.take_phrases()) phrase_count[phrase_name(p)]++;
    Snapshot s = engine.snapshot();
    double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count() - wall0;

    // ---- metrics against the truth (similarity alignment on the Mapped LEDs)
    std::vector<Vec3> est, tru;
    for (int i = 0; i < N; i++)
        if (s.leds[i].status == LedStatus::Mapped) {
            est.push_back(Vec3(s.leds[i].x, s.leds[i].y, s.leds[i].z));
            tru.push_back(leds[i].P);
        }
    double sc = 1;
    Mat3 Ra = Mat3::Identity();
    Vec3 ta = Vec3::Zero();
    bool aligned = livetools::align(est, tru, sc, Ra, ta);
    std::vector<double> e_m, e_a, e_i;
    for (int i = 0; i < N; i++) {
        const LedState &l = s.leds[i];
        if (l.status != LedStatus::Mapped && l.status != LedStatus::Approx && l.status != LedStatus::Interp) continue;
        double e = aligned ? (sc * Ra * Vec3(l.x, l.y, l.z) + ta - leds[i].P).norm() : 1e9;
        (l.status == LedStatus::Mapped ? e_m : l.status == LedStatus::Approx ? e_a : e_i).push_back(e * 100);
    }
    auto em = livetools::stats_of(e_m), ea = livetools::stats_of(e_a), ei = livetools::stats_of(e_i);
    {
        // Errors split by how the LED was seen (direct at least once / only as glow).
        std::vector<double> md, mg, ad, ag;
        for (int i = 0; i < N; i++) {
            const LedState &l = s.leds[i];
            if (l.status != LedStatus::Mapped && l.status != LedStatus::Approx) continue;
            double e = aligned ? (sc * Ra * Vec3(l.x, l.y, l.z) + ta - leds[i].P).norm() * 100 : 1e9;
            bool glow_only = diag[i].vis_frames == diag[i].glow_frames;
            if (l.status == LedStatus::Mapped) (glow_only ? mg : md).push_back(e);
            else (glow_only ? ag : ad).push_back(e);
        }
        auto a1 = livetools::stats_of(md), a2 = livetools::stats_of(mg), a3 = livetools::stats_of(ad),
             a4 = livetools::stats_of(ag);
        printf("by visibility: mapped direct %.2f cm (n %d), mapped glow-only %.2f cm (n %d), approx direct %.2f cm "
               "(n %d), approx glow-only %.2f cm (n %d)\n",
               a1.median, a1.n, a2.median, a2.n, a3.median, a3.n, a4.median, a4.n);
    }
    double hunt_mag = -1, hunt_wrong = 0, close_pct = -1;
    int hunt_bad_kf = 0;
    if (a.hunt || a.deep) {
        // Glimpse tier, wrong identities (placed > 20 cm from the truth), wrong-pose keyframes (> 10 cm).
        std::vector<double> e_g;
        int wrong = 0, placed = 0;
        for (int i = 0; i < N; i++) {
            const LedState &l = s.leds[i];
            bool pl = l.status == LedStatus::Mapped || l.status == LedStatus::Approx || l.status == LedStatus::Glimpse;
            if (!pl || !aligned) continue;
            double e = (sc * Ra * Vec3(l.x, l.y, l.z) + ta - leds[i].P).norm();
            placed++;
            wrong += e > 0.20;
            if (l.status == LedStatus::Glimpse) {
                e_g.push_back(e * 100);
                if (e > 1.0) {
                    const Landmark &L = impl->lms[size_t(i)];
                    double dn = 1e18;
                    for (const Landmark &q : impl->lms)
                        if (q.status == LedStatus::Mapped && q.has_pos) dn = std::min(dn, (q.X - L.X).norm());
                    printf("  far glimpse LED %d: err %.1f m, map X (%.2f %.2f %.2f) has_ray %d views %zu | nearest mapped %.3f "
                           "map units, gap %.4f, tree (%.2f %.2f %.2f)\n", i + 1, e, L.X.x(), L.X.y(), L.X.z(),
                           int(L.has_ray), L.views.size(), dn, impl->gap_map, l.x, l.y, l.z);
                }
            }
        }
        auto eg = livetools::stats_of(e_g);
        int bad_kf = 0, n_kf = 0;
        std::vector<double> kf_err;
        if (aligned && impl->tf.valid) {
            for (const Keyframe &k : impl->kfs) {
                Vec3 Ct = impl->tf.to_tree(k.pose.centre());
                Vec3 Cw = sc * Ra * Ct + ta;
                Vec3 Cc;
                Mat3 Rc;
                walk.at(k.t - T0 + ph.exposure / 2 + ph.readout / 2, Cc, Rc);
                n_kf++;
                bad_kf += (Cw - Cc).norm() > 0.10;
                kf_err.push_back((Cw - Cc).norm() * 100);
                if ((Cw - Cc).norm() > 0.10 && getenv("SIM_KF_DEBUG"))
                    printf("  bad keyframe t %.1f err %.1f cm obs %zu\n", k.t - T0, (Cw - Cc).norm() * 100, k.obs.size());
            }
        }
        {
            auto ke = livetools::stats_of(kf_err);
            printf("keyframe pose error: median %.1f cm p95 %.1f cm\n", ke.median, ke.p95);
        }
        const int mag = s.mapped + s.approx + s.glimpse;
        hunt_mag = 100.0 * mag / N;
        hunt_wrong = 100.0 * wrong / std::max(1, placed);
        hunt_bad_kf = bad_kf;
        close_pct = 100.0 * close_valid / std::max(1L, close_frames);
        printf("hunt: mapped+approx+glimpse %.1f %% (%d + %d + %d) | glimpse error median %.1f cm p95 %.1f cm (n %d) | "
               "wrong ids (> 20 cm) %d of %d placed (%.2f %%) | keyframes with a wrong pose (> 10 cm) %d of %d\n",
               100.0 * mag / N, s.mapped, s.approx, s.glimpse, eg.median, eg.p95, eg.n, wrong, placed,
               100.0 * wrong / std::max(1, placed), bad_kf, n_kf);
        if (a.hunt) {
            int hv[4] = {0, 0, 0, 0}, pv[4] = {0, 0, 0, 0};
            for (int i = 0; i < N; i++) {
                LedStatus st = s.leds[i].status;
                if (st == LedStatus::Mapped || st == LedStatus::Approx || st == LedStatus::Glimpse) continue;
                const int f = diag[i].hunt_vis, g = diag[i].potential;
                hv[f == 0 ? 0 : f < 15 ? 1 : f < 60 ? 2 : 3]++;
                pv[g == 0 ? 0 : g < 15 ? 1 : g < 60 ? 2 : 3]++;
            }
            {
                int shown = 0;
                for (int i = 0; i < N && shown < 10; i++) {
                    LedStatus st = s.leds[i].status;
                    if (st == LedStatus::Mapped || st == LedStatus::Approx || st == LedStatus::Glimpse) continue;
                    if (diag[i].hunt_vis < 30) continue;
                    const Landmark &L = impl->lms[i];
                    printf("  hunt-visible %d frames, not placed: LED %d status %d views %zu ray %d ball %d\n",
                           diag[i].hunt_vis, i + 1, int(L.status), L.views.size(), int(L.has_ray), int(impl->balls[i].ok));
                    shown++;
                }
            }
            printf("hunt: not placed by frames the camera could see them (deep, after the laps): none %d, < 0.5 s %d, "
                   "0.5-2 s %d, > 2 s %d\n", pv[0], pv[1], pv[2], pv[3]);
            printf("hunt: not placed by frames visible while in the hunt set: none %d, < 0.5 s %d, 0.5-2 s %d, > 2 s %d | "
                   "hunt identifications %d (track-frames on the right LED %ld, elsewhere %ld: nothing lit %ld, other hunt LED %ld, normal LED %ld), poses by verification %d\n",
                   hv[0], hv[1], hv[2], hv[3], impl->n_hunt_ident, hunt_track_ok, hunt_track_bad, hunt_bad_kind[0],
                   hunt_bad_kind[1], hunt_bad_kind[2], impl->n_acquired);
        }
        if (a.hunt)
            printf("hunt: %d targets visited | close range (0.5-1.5 m from the nearest LED): %ld frames, pose valid %.1f %%, "
                   "dead-reckoned %.1f %% | camera pitch %.0f..%.0f deg\n",
                   hw.targets, close_frames, 100.0 * close_valid / std::max(1L, close_frames),
                   100.0 * close_dr / std::max(1L, close_frames), pitch_min, pitch_max);
    }
    const double pm = 100.0 * s.mapped / N, pma = 100.0 * (s.mapped + s.approx) / N,
                 pall = 100.0 * (s.mapped + s.approx + s.interp) / N;
    const double per_min = done_at_240 / 4.0;
    const double ms_mean = impl->frames_done ? impl->ms_sum / impl->frames_done : 0;
    printf("\n== live_sim %s%s walk %s, %d LEDs, seed %llu: %.0f s simulated in %.0f s (%d frames, %.0f spots/frame)\n",
           a.hard ? "hard " : "", a.easy ? "easy " : "", a.walk.c_str(), N, (unsigned long long)a.seed, duration, wall,
           delivered, double(total_spots) / std::max(1, delivered));
    printf("mapped %.1f %%, mapped+approx %.1f %%, +interp %.1f %% (%d / %d / %d, seen %d)\n", pm, pma, pall, s.mapped,
           s.approx, s.interp, s.seen);
    printf("error after similarity alignment (scale %.3f%s): mapped median %.2f cm p95 %.2f cm (n %d) | approx median %.2f "
           "cm p95 %.2f cm (n %d) | interp median %.2f cm p95 %.2f cm (n %d)\n",
           sc, s.scale_known ? ", metric" : ", NOT metric", em.median, em.p95, em.n, ea.median, ea.p95, ea.n, ei.median,
           ei.p95, ei.n);
    printf("LEDs/min over the first 4 min: %.0f | frame(): mean %.2f ms, max %.1f ms | pose lost %.1f s | f %.1f k1 %.4f "
           "| keyframes %zu | BA %d local / %d global\n",
           per_min, ms_mean, impl->ms_max, impl->lost_total, s.focal_px, s.k1, impl->kfs.size(), impl->ba_local_runs,
           impl->ba_global_runs);
    {
        int never_lit = 0, never_vis = 0, glow_only = 0, glow_id = 0, vis_not_id = 0, id_not_mapped = 0;
        for (int i = 0; i < N; i++) {
            LedStatus st = s.leds[i].status;
            if (st == LedStatus::Mapped || st == LedStatus::Approx) continue;
            bool identified = !impl->lms[i].views.empty();
            if (diag[i].lit_frames == 0) never_lit++;
            else if (diag[i].vis_frames == 0) never_vis++;
            else if (diag[i].vis_frames == diag[i].glow_frames) (identified ? glow_id : glow_only)++;
            else if (!identified) vis_not_id++;
            else id_not_mapped++;
        }
        std::string ex;
        int shown = 0;
        for (int i = 0; i < N && shown < 12; i++) {
            LedStatus st = s.leds[i].status;
            if (st == LedStatus::Mapped || st == LedStatus::Approx) continue;
            if (diag[i].vis_frames && diag[i].vis_frames == diag[i].glow_frames && impl->lms[i].views.empty()) {
                ex += " " + std::to_string(i + 1);
                shown++;
            }
        }
        printf("examples of glow-only, never decoded:%s\n", ex.c_str());
        printf("not mapped: %d never lit, %d lit but never visible, %d only as glow (+%d of them decoded), %d visible "
               "but never decoded, %d decoded but not placed\n",
               never_lit, never_vis, glow_only, glow_id, vis_not_id, id_not_mapped);
        // Glow-only LEDs: how many frames visible while lit.
        std::vector<double> gf;
        for (int i = 0; i < N; i++)
            if (diag[i].vis_frames && diag[i].vis_frames == diag[i].glow_frames) gf.push_back(diag[i].vis_frames);
        if (!gf.empty())
            printf("glow-only LEDs: %zu, visible frames median %.0f, p10 %.0f, p90 %.0f\n", gf.size(), median_of(gf),
                   percentile_of(gf, 0.1), percentile_of(gf, 0.9));
    }
    printf("snapshot(): max %.2f ms | local BA mean %.0f ms, max %.0f ms | global BA max %.0f ms | worker holds the "
           "lock at most %.1f ms\n",
           snap_ms_max, impl->ba_local_runs ? impl->ba_local_ms_sum / impl->ba_local_runs : 0.0, impl->ba_local_ms_max,
           impl->ba_global_ms_max, impl->worker_lock_ms_max);
    printf("frame() by spots per frame:");
    for (int b = 0; b < 6; b++)
        if (bucket_n[b])
            printf(" [%d%s: %ld frames, mean %.2f ms, max %.1f ms]", b * 100, b == 5 ? "+" : "-" , bucket_n[b],
                   bucket_ms[b] / bucket_n[b], bucket_max[b]);
    printf("\n");
    printf("decoder: %d identified, %d splits, %d conflicts, %d merged, %d demoted\nphrases:", impl->n_ident,
           impl->n_split, impl->n_conflict, impl->n_merged, impl->n_demote);
    for (auto &kv : phrase_count) printf(" %s x%d", kv.first.c_str(), kv.second);
    printf("\n");

    if (!a.truth.empty()) {
        FILE *f = fopen(a.truth.c_str(), "w");
        if (f) {
            fprintf(f, "{");
            for (int i = 0; i < N; i++)
                fprintf(f, "%s\"%d\": [%.4f, %.4f, %.4f]", i ? ", " : "", i + 1, leds[i].P.x(), leds[i].P.y(),
                        leds[i].P.z());
            fprintf(f, "}\n");
            fclose(f);
        }
    }
    if (!a.json.empty()) {
        FILE *f = fopen(a.json.c_str(), "w");
        if (f) {
            fputs(engine.export_json().c_str(), f);
            fclose(f);
        }
    }
    if (csv) fclose(csv);

    // ---- acceptance
    if (a.hunt) {
        // Hard mode: >= 98 % mapped+approx+glimpse, <= 0.5 % wrong identities, pose >= 95 % at close
        // range, no keyframe with a wrong pose.
        std::vector<std::string> fails;
        if (hunt_mag < 98) fails.push_back("mapped+approx+glimpse " + std::to_string(hunt_mag) + " %");
        if (hunt_wrong > 0.5) fails.push_back("wrong ids " + std::to_string(hunt_wrong) + " %");
        if (close_pct < 95) fails.push_back("close-range pose " + std::to_string(close_pct) + " %");
        if (hunt_bad_kf > 0) fails.push_back("wrong-pose keyframes " + std::to_string(hunt_bad_kf));
        if (ms_mean >= 15) fails.push_back("frame() mean " + std::to_string(ms_mean) + " ms");
        if (fails.empty()) {
            printf("ACCEPTANCE: PASS (hunt bar)\n");
            return 0;
        }
        printf("ACCEPTANCE: FAIL (hunt bar):");
        for (auto &f : fails) printf(" [%s]", f.c_str());
        printf("\n");
        return 1;
    }
    const bool eased = a.hard || mode != 0 || a.leds < 400;
    const double bar_all = eased ? 95 : 98, bar_ma = eased ? 90 : 95;
    std::vector<std::string> fails;
    if (pall < bar_all) fails.push_back("mapped+approx+interp " + std::to_string(pall) + " %");
    if (pma < bar_ma) fails.push_back("mapped+approx " + std::to_string(pma) + " %");
    if (em.n == 0 || em.median >= 2.0) fails.push_back("mapped median error " + std::to_string(em.median) + " cm");
    if (ea.n > 0 && ea.median >= 5.0) fails.push_back("approx median error " + std::to_string(ea.median) + " cm");
    const double per_min_bar = 250.0 * std::min(1.0, N / 1600.0);
    if (!eased && per_min < per_min_bar) fails.push_back("LEDs/min " + std::to_string(per_min));
    if (ms_mean >= 15) fails.push_back("frame() mean " + std::to_string(ms_mean) + " ms");
    if (fails.empty()) {
        printf("ACCEPTANCE: PASS (%s bar)\n", eased ? "eased" : "full");
        return 0;
    }
    printf("ACCEPTANCE: FAIL (%s bar):", eased ? "eased" : "full");
    for (auto &f : fails) printf(" [%s]", f.c_str());
    printf("\n");
    return 1;
}
