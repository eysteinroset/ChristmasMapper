// Shared helpers of the PC tools around the live engine (live_sim, live_replay, tests):
// code plans -> live::Config, .rec files (all record types, see mapping/rec.py), and the
// similarity alignment used for the error metrics.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "common.hpp"
#include "json.hpp"
#include "live.hpp"

namespace livetools {

inline std::string slurp(const std::string &path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

// A code plan from tools/gen_codes.py (n_leds, chains, column_len, codes, code_index) or the old 400-LED plan
// (codes, anchors, batches: index = id - 1, one chain, columns of 20). n_limit > 0 keeps the first
// n_limit LEDs (chains cut to match).
struct Plan {
    live::Config cfg;
    std::vector<int> anchors;
    std::vector<std::vector<int>> batches;
};

inline Plan load_plan(const std::string &path, int n_limit = 0) {
    m3d::Json j = m3d::Json::parse(slurp(path));
    Plan p;
    live::Config &c = p.cfg;
    for (const m3d::Json &w : j["codes"].arr) {
        std::array<uint8_t, live::CODE_DATA> a{};
        for (int k = 0; k < live::CODE_DATA && k < int(w.str.size()); k++)
            a[k] = w.str[k] == 'R' ? 0 : w.str[k] == 'G' ? 1 : 2;
        c.codes.push_back(a);
    }
    int n = int(c.codes.size());
    c.n_leds = j.has("n_leds") ? int(j["n_leds"].number()) : n;
    if (j.has("code_index"))
        for (const m3d::Json &v : j["code_index"].arr) c.code_index.push_back(int(v.num));
    else
        for (int i = 0; i < n; i++) c.code_index.push_back(i);
    if (j.has("chains"))
        for (const m3d::Json &v : j["chains"].arr) c.chains.push_back(int(v.num));
    else
        c.chains = {n};
    c.column_len = j.has("column_len") ? int(j["column_len"].number()) : 20;
    for (const m3d::Json &a : j["anchors"].arr) p.anchors.push_back(int(a.num));
    for (const m3d::Json &b : j["batches"].arr) {
        std::vector<int> v;
        for (const m3d::Json &i : b.arr) v.push_back(int(i.num));
        p.batches.push_back(v);
    }
    if (n_limit > 0 && n_limit < c.n_leds) {
        c.n_leds = n_limit;
        c.codes.resize(n_limit);
        c.code_index.resize(n_limit);
        std::vector<int> ch;
        int left = n_limit;
        for (int k : c.chains) {
            if (left <= 0) break;
            ch.push_back(std::min(k, left));
            left -= ch.back();
        }
        c.chains = ch;
    }
    return p;
}

// ---- .rec files (big-endian, Java DataOutputStream)

struct RecFrame {
    double t, exp;
    int iso;
    std::vector<live::Spot> spots;
};
struct RecText {
    double t;
    std::string s;
};
struct Rec {
    m3d::Json header;
    std::string header_text;
    std::vector<RecFrame> frames;
    std::vector<std::array<double, 4>> gyro;   // t, wx, wy, wz
    std::vector<std::array<double, 5>> quat;   // t, w, x, y, z
    std::vector<RecText> texts;
};

inline Rec read_rec_all(const std::string &path) {
    std::string data = slurp(path);
    Rec r;
    size_t nl = data.find('\n');
    if (nl == std::string::npos) throw std::runtime_error("no header in " + path);
    r.header_text = data.substr(0, nl);
    r.header = m3d::Json::parse(r.header_text);
    const unsigned char *p = reinterpret_cast<const unsigned char *>(data.data()) + nl + 1;
    const unsigned char *end = reinterpret_cast<const unsigned char *>(data.data()) + data.size();
    auto has = [&](size_t n) { return size_t(end - p) >= n; };
    auto u32 = [&]() {
        uint32_t v = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
        p += 4;
        return v;
    };
    auto i64 = [&]() {
        uint64_t hi = u32(), lo = u32();
        return int64_t((hi << 32) | lo);
    };
    auto f32 = [&]() {
        uint32_t u = u32();
        float f;
        memcpy(&f, &u, 4);
        return f;
    };
    while (p < end) {
        unsigned char tag = *p++;
        if (tag == 'F') {
            if (!has(20)) break;
            int64_t t = i64();
            int32_t e = int32_t(u32()), iso = int32_t(u32()), n = int32_t(u32());
            if (n < 0 || !has(size_t(n) * 24)) break;
            RecFrame f{t * 1e-9, e * 1e-9, iso, {}};
            f.spots.resize(n);
            for (int i = 0; i < n; i++) {
                float v[6];
                for (float &x : v) x = f32();
                f.spots[i] = {v[0], v[1], v[2], v[3], v[4], v[5]};
            }
            r.frames.push_back(std::move(f));
        } else if (tag == 'G') {
            if (!has(20)) break;
            int64_t t = i64();
            float a = f32(), b = f32(), c = f32();
            r.gyro.push_back({t * 1e-9, a, b, c});
        } else if (tag == 'Q') {
            if (!has(24)) break;
            int64_t t = i64();
            float w = f32(), x = f32(), y = f32(), z = f32();
            r.quat.push_back({t * 1e-9, w, x, y, z});
        } else if (tag == 'C') {
            if (!has(10)) break;
            int64_t t = i64();
            int len = int16_t((p[0] << 8) | p[1]);
            p += 2;
            if (len < 0 || !has(size_t(len))) break;
            r.texts.push_back({t * 1e-9, std::string(reinterpret_cast<const char *>(p), size_t(len))});
            p += len;
        } else {
            throw std::runtime_error("bad tag in " + path);
        }
    }
    return r;
}

class RecWriter {
public:
    explicit RecWriter(const std::string &path, const std::string &header_json) : f_(fopen(path.c_str(), "wb")) {
        if (!f_) throw std::runtime_error("cannot write " + path);
        fputs(header_json.c_str(), f_);
        fputc('\n', f_);
    }
    ~RecWriter() {
        if (f_) fclose(f_);
    }
    void frame(double t, double e, int iso, const live::Spot *s, int n) {
        put('F');
        i64(llround(t * 1e9));
        u32(uint32_t(int32_t(e * 1e9)));
        u32(uint32_t(iso));
        u32(uint32_t(n));
        for (int i = 0; i < n; i++)
            for (float v : {s[i].x, s[i].y, s[i].r, s[i].cr, s[i].cb, s[i].peak}) f32(v);
    }
    void gyro(double t, float a, float b, float c) {
        put('G');
        i64(llround(t * 1e9));
        f32(a);
        f32(b);
        f32(c);
    }
    void quat(double t, float w, float x, float y, float z) {
        put('Q');
        i64(llround(t * 1e9));
        f32(w);
        f32(x);
        f32(y);
        f32(z);
    }
    void text(double t, const std::string &s) {
        put('C');
        i64(llround(t * 1e9));
        int n = int(std::min<size_t>(s.size(), 32767));
        put(uint8_t(n >> 8));
        put(uint8_t(n & 255));
        fwrite(s.data(), 1, size_t(n), f_);
    }

private:
    FILE *f_;
    void put(uint8_t c) { fputc(c, f_); }
    void u32(uint32_t v) {
        for (int s = 24; s >= 0; s -= 8) put(uint8_t(v >> s));
    }
    void i64(long long v) {
        u32(uint32_t(uint64_t(v) >> 32));
        u32(uint32_t(uint64_t(v)));
    }
    void f32(float f) {
        uint32_t u;
        memcpy(&u, &f, 4);
        u32(u);
    }
};

// ---- alignment

struct ErrStats {
    int n = 0;
    double median = 0, p95 = 0;
};

inline ErrStats stats_of(std::vector<double> e) {
    ErrStats s;
    s.n = int(e.size());
    if (e.empty()) return s;
    s.median = live::median_of(e);
    s.p95 = live::percentile_of(e, 0.95);
    return s;
}

// Similarity aligning est onto truth, robust: fit, drop the worst 20 %, refit on the rest.
inline bool align(const std::vector<live::Vec3> &est, const std::vector<live::Vec3> &truth, double &s, live::Mat3 &R,
                  live::Vec3 &t) {
    if (!live::umeyama(est, truth, s, R, t)) return false;
    std::vector<double> e(est.size());
    for (size_t i = 0; i < est.size(); i++) e[i] = (s * R * est[i] + t - truth[i]).norm();
    double cut = live::percentile_of(e, 0.8);
    std::vector<live::Vec3> a, b;
    for (size_t i = 0; i < est.size(); i++)
        if (e[i] <= cut) {
            a.push_back(est[i]);
            b.push_back(truth[i]);
        }
    if (a.size() >= 3) live::umeyama(a, b, s, R, t);
    return true;
}

}  // namespace livetools
