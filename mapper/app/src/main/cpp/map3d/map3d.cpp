#include "map3d.hpp"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>

#include "sfm.hpp"

namespace m3d {

namespace {

constexpr int KEY_STRIDE = 6;    // every 6th camera frame is a keyframe (5 per second)
constexpr int MIN_KEY_OBS = 12;
constexpr double PI = 3.14159265358979323846;

// Camera axes (x right, y down, z forward in the sensor image) in the Android device
// frame, for the back camera with sensor orientation 90 degrees.
Mat3 r_dev_cam() {
    Mat3 m;
    m << 0, -1, 0, -1, 0, 0, 0, 0, -1;
    return m;
}

double median(std::vector<double> v) {
    if (v.empty()) return 0;
    size_t h = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + h, v.end());
    double hi = v[h];
    if (v.size() % 2) return hi;
    return (*std::max_element(v.begin(), v.begin() + h) + hi) / 2;
}

std::string stem(const std::string &name) {
    size_t dot = name.rfind('.');
    return dot == std::string::npos ? name : name.substr(0, dot);
}

// Camera -> gravity world at time t from the nearest orientation sample (within 0.1 s).
bool sensor_rotation(const Recording &r, double t, Mat3 &S) {
    if (r.quat.empty()) return false;
    auto it = std::lower_bound(r.quat.begin(), r.quat.end(), t,
                               [](const std::array<double, 5> &q, double v) { return q[0] < v; });
    const std::array<double, 5> *best = nullptr;
    if (it != r.quat.end()) best = &*it;
    if (it != r.quat.begin() && (!best || std::abs((it - 1)->at(0) - t) <= std::abs((*best)[0] - t))) best = &*(it - 1);
    if (!best || std::abs((*best)[0] - t) > 0.1) return false;
    Eigen::Quaterniond q((*best)[1], (*best)[2], (*best)[3], (*best)[4]);
    S = q.normalized().toRotationMatrix() * r_dev_cam();
    return true;
}

// pick_refs.py: well-mapped, spread-out reference LEDs for an extra round.
std::vector<int> pick_refs(const std::vector<int> &ids, const std::vector<Vec3> &pos, const std::vector<int> &views,
                           const std::vector<int> &missing, int n = 40, double clear = 0.10) {
    if (ids.empty()) return {};
    std::vector<double> vd(views.begin(), views.end());
    double med = median(vd);
    std::map<int, int> index;
    for (size_t i = 0; i < ids.size(); i++) index[ids[i]] = int(i);
    std::vector<char> near(ids.size(), 0);
    for (int i : missing)
        for (int j : {i - 1, i + 1}) {
            if ((j - 1) / 20 != (i - 1) / 20 || !index.count(j)) continue;
            const Vec3 &q = pos[index[j]];
            for (size_t k = 0; k < ids.size(); k++)
                if ((pos[k] - q).norm() < clear) near[k] = 1;
        }
    std::vector<int> pool;
    for (size_t k = 0; k < ids.size(); k++)
        if (views[k] >= med && !near[k]) pool.push_back(int(k));
    if (int(pool.size()) < n) {
        pool.clear();
        for (size_t k = 0; k < ids.size(); k++)
            if (views[k] >= med) pool.push_back(int(k));
    }
    if (pool.empty()) return {};
    Vec3 centre = Vec3::Zero();
    for (int k : pool) centre += pos[k];
    centre /= pool.size();
    int first = pool[0];
    for (int k : pool)
        if ((pos[k] - centre).norm() < (pos[first] - centre).norm()) first = k;
    std::vector<int> chosen{first};
    std::vector<double> dist(pool.size());
    for (size_t a = 0; a < pool.size(); a++) dist[a] = (pos[pool[a]] - pos[first]).norm();
    while (int(chosen.size()) < std::min<int>(n, int(pool.size()))) {
        size_t a = std::max_element(dist.begin(), dist.end()) - dist.begin();
        int k = pool[a];
        chosen.push_back(k);
        for (size_t b = 0; b < pool.size(); b++) dist[b] = std::min(dist[b], (pos[pool[b]] - pos[k]).norm());
    }
    std::vector<int> refs;
    for (int k : chosen) refs.push_back(ids[k]);
    std::sort(refs.begin(), refs.end());
    return refs;
}

std::string json_str(const std::string &s) {
    std::string o = "\"";
    for (char c : s) {
        if (c == '"' || c == '\\') o += '\\';
        o += c;
    }
    return o + "\"";
}

std::string ints(const std::vector<int> &v) {
    std::string s = "[";
    for (size_t i = 0; i < v.size(); i++) s += (i ? ", " : "") + std::to_string(v[i]);
    return s + "]";
}

}  // namespace

MapResult build_map(const std::vector<std::string> &files, const Plan &plan,
                    const std::function<void(const std::string &)> &log) {
    if (files.empty()) throw std::runtime_error("no recordings");
    const int nf = int(files.size());

    // Decode all recordings in parallel. Only this thread calls log (it may be Java).
    std::vector<std::unique_ptr<Recording>> recs(nf);
    std::vector<std::vector<Obs>> obs(nf);
    std::vector<std::string> errors(nf), lines;
    std::atomic<int> next{0};
    std::mutex m;
    std::condition_variable cv;
    int threads = std::max(1, std::min<int>(nf, int(std::thread::hardware_concurrency())));
    std::vector<std::thread> pool;
    for (int t = 0; t < threads; t++)
        pool.emplace_back([&] {
            for (int i; (i = next++) < nf;) {
                std::string line;
                try {
                    recs[i] = std::make_unique<Recording>(read_rec(files[i]));
                    DecodeInfo info;
                    obs[i] = decode(*recs[i], plan, info);
                    line = recs[i]->name + ": " + info.line();
                } catch (const std::exception &e) {
                    errors[i] = e.what();
                    line = "error: " + errors[i];
                }
                std::lock_guard<std::mutex> g(m);
                lines.push_back(line);
                cv.notify_one();
            }
        });
    for (int shown = 0; shown < nf;) {
        std::vector<std::string> now;
        {
            std::unique_lock<std::mutex> lk(m);
            cv.wait(lk, [&] { return int(lines.size()) > shown; });
            now.assign(lines.begin() + shown, lines.end());
        }
        for (const std::string &l : now) log(l);
        shown += int(now.size());
    }
    for (auto &t : pool) t.join();
    for (int i = 0; i < nf; i++)
        if (!errors[i].empty()) throw std::runtime_error(errors[i]);

    const Json &h0 = recs[0]->header;
    Problem prob(h0["width"].number(), h0["height"].number(), h0["focal"].number(), int(plan.codes.size()));
    prob.log = log;
    for (int i = 0; i < nf; i++) {
        const Recording &r = *recs[i];
        // Observations are sorted by frame, then LED.
        size_t a = 0;
        while (a < obs[i].size()) {
            size_t b = a;
            while (b < obs[i].size() && obs[i][b].frame == obs[i][a].frame) b++;
            int fr = obs[i][a].frame;
            if (fr % KEY_STRIDE == 0 && int(b - a) >= MIN_KEY_OBS) {
                Cam c;
                c.key = stem(r.name) + ":" + std::to_string(fr);
                c.round = i;
                c.frame = fr;
                for (size_t k = a; k < b; k++) {
                    c.led.push_back(obs[i][k].led);
                    c.xy.push_back(Vec2(obs[i][k].x, obs[i][k].y));
                }
                c.hasS = sensor_rotation(r, r.frames[fr].t, c.S);
                prob.cams.push_back(std::move(c));
            }
            a = b;
        }
    }
    log(std::to_string(prob.cams.size()) + " keyframes");
    std::vector<double> res = prob.solve();

    // Up: the phone's gravity-referenced orientation; fallback: the phone held upright.
    std::vector<Vec3> ups;
    Vec3 held = Vec3::Zero();
    int nreg = 0;
    for (const Cam &c : prob.cams) {
        if (!c.reg) continue;
        nreg++;
        held += -(c.R.transpose() * Vec3::UnitX());
        if (c.hasS) ups.push_back(c.R.transpose() * c.S.transpose() * Vec3::UnitZ());
    }
    held.normalize();
    Vec3 up = held;
    if (ups.size() >= 10) {
        up = Vec3::Zero();
        for (const Vec3 &u : ups) up += u;
        up.normalize();
        std::vector<double> spread;
        for (const Vec3 &u : ups) spread.push_back(std::acos(std::min(1.0, std::max(-1.0, u.dot(up)))) * 180 / PI);
        char buf[160];
        snprintf(buf, sizeof buf, "up: gravity spread %.1f°, %.0f° from 'phone held upright'", median(spread),
                 std::acos(std::min(1.0, std::max(-1.0, up.dot(held)))) * 180 / PI);
        log(buf);
    }

    // Upright: up is +z, trunk at x = y = 0, lowest LED at z = 0, height 1.
    std::vector<int> ids;
    for (size_t i = 1; i < prob.has.size(); i++)
        if (prob.has[i]) ids.push_back(int(i));
    if (ids.empty()) throw std::runtime_error("no LEDs in 3D");
    Vec3 z = up.normalized();
    Vec3 x = std::abs(z.y()) < 0.9 ? Vec3::UnitY().cross(z) : Vec3::UnitX().cross(z);
    x.normalize();
    Vec3 y = z.cross(x);
    std::vector<Vec3> P;
    for (int i : ids) {
        const Vec3 &p = prob.pts[i];
        P.push_back(Vec3(p.dot(x), p.dot(y), p.dot(z)));
    }
    std::vector<double> xs, ys;
    double zmin = 1e18;
    for (const Vec3 &p : P) { xs.push_back(p.x()); ys.push_back(p.y()); zmin = std::min(zmin, p.z()); }
    double mx = median(xs), my = median(ys), zmax = -1e18;
    for (Vec3 &p : P) {
        p -= Vec3(mx, my, zmin);
        zmax = std::max(zmax, p.z());
    }
    for (Vec3 &p : P) {
        p /= zmax;
        for (int k = 0; k < 3; k++) p[k] = std::round(p[k] * 1e4) / 1e4;
    }
    std::vector<int> views(ids.size(), 0);
    {
        std::vector<int> at(prob.has.size(), -1);
        for (size_t k = 0; k < ids.size(); k++) at[ids[k]] = int(k);
        for (const Cam &c : prob.cams)
            if (c.reg)
                for (int led : c.led)
                    if (at[led] >= 0) views[at[led]]++;
    }

    MapResult out;
    out.total = int(plan.codes.size());
    out.mapped = int(ids.size());
    {
        std::vector<char> in(out.total + 1, 0);
        for (int i : ids) in[i] = 1;
        for (int i = 1; i <= out.total; i++)
            if (!in[i]) out.missing.push_back(i);
    }
    out.refs = out.missing.empty() ? std::vector<int>() : pick_refs(ids, P, views, out.missing);
    out.median_error_px = median(res);

    std::string j = "{\n \"units\": \"height of the lowest-to-highest LED = 1, z up, trunk at x = y = 0\",\n \"leds\": {";
    char buf[128];
    for (size_t k = 0; k < ids.size(); k++) {
        snprintf(buf, sizeof buf, "%s\n  \"%d\": [%.4f, %.4f, %.4f]", k ? "," : "", ids[k], P[k].x(), P[k].y(), P[k].z());
        j += buf;
    }
    j += "\n },\n \"views\": {";
    for (size_t k = 0; k < ids.size(); k++) j += (k ? ", " : "") + ("\"" + std::to_string(ids[k]) + "\": " + std::to_string(views[k]));
    j += "},\n \"missing\": " + ints(out.missing) + ",\n \"total\": " + std::to_string(out.total);
    snprintf(buf, sizeof buf, ",\n \"median_error_px\": %.4f,\n \"focal_px\": %.3f,\n \"k1\": %.5f,\n \"files\": [",
             out.median_error_px, prob.f, prob.k1);
    j += buf;
    for (int i = 0; i < nf; i++) j += (i ? ", " : "") + json_str(files[i]);
    j += "],\n \"refs\": " + ints(out.refs) + "\n}\n";
    out.json = j;

    snprintf(buf, sizeof buf, "%d of %d LEDs mapped, median error %.2f px", out.mapped, out.total, out.median_error_px);
    log(buf);
    return out;
}

}  // namespace m3d
