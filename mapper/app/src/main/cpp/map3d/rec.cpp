#include "rec.hpp"

#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <stdexcept>

namespace m3d {

namespace {

struct Reader {
    const unsigned char *p, *end;
    bool has(size_t n) const { return size_t(end - p) >= n; }
    uint32_t u32() {
        uint32_t v = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
        p += 4;
        return v;
    }
    int64_t i64() {
        uint64_t hi = u32(), lo = u32();
        return int64_t((hi << 32) | lo);
    }
    int32_t i32() { return int32_t(u32()); }
    int16_t i16() {
        int16_t v = int16_t((p[0] << 8) | p[1]);
        p += 2;
        return v;
    }
    float f32() {
        uint32_t u = u32();
        float f;
        memcpy(&f, &u, 4);
        return f;
    }
};

}  // namespace

Recording read_rec(const std::string &path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open " + path);
    std::vector<unsigned char> data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    Recording r;
    r.path = path;
    size_t slash = path.find_last_of('/');
    r.name = slash == std::string::npos ? path : path.substr(slash + 1);
    size_t nl = 0;
    while (nl < data.size() && data[nl] != '\n') nl++;
    if (nl == data.size()) throw std::runtime_error("no header in " + path);
    r.header = Json::parse(std::string(data.begin(), data.begin() + nl));
    Reader rd{data.data() + nl + 1, data.data() + data.size()};
    while (rd.p < rd.end) {
        unsigned char tag = *rd.p++;
        if (tag == 'F') {
            if (!rd.has(20)) break;
            int64_t t = rd.i64();
            int32_t e = rd.i32(), iso = rd.i32(), n = rd.i32();
            if (n < 0 || !rd.has(size_t(n) * 24)) break;   // truncated last record
            Frame f{t * 1e-9, e * 1e-9, iso, int(r.spots.size()), n};
            for (int i = 0; i < n; i++) {
                std::array<float, 6> s;
                for (int k = 0; k < 6; k++) s[k] = rd.f32();
                r.spots.push_back(s);
            }
            r.frames.push_back(f);
        } else if (tag == 'G') {
            if (!rd.has(20)) break;
            rd.p += 20;
        } else if (tag == 'Q') {
            if (!rd.has(24)) break;
            int64_t t = rd.i64();
            std::array<double, 5> q{t * 1e-9, 0, 0, 0, 0};
            for (int k = 1; k < 5; k++) q[k] = rd.f32();
            r.quat.push_back(q);
        } else if (tag == 'C') {
            if (!rd.has(10)) break;
            rd.i64();
            int len = rd.i16();
            if (len < 0 || !rd.has(len)) break;
            rd.p += len;
        } else {
            throw std::runtime_error("bad tag in " + path);
        }
    }
    return r;
}

}  // namespace m3d
