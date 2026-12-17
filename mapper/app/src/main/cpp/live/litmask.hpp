// The "M<base64>" lit-set command: bit (id - 1) of the mask = LED id is lit. Header-only so the
// engine, the stub and the PC tools share one implementation (the firmware has its own decoder).
#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "live.hpp"

namespace live {

namespace litmask_detail {
constexpr const char *B64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
inline int b64val(char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}
}  // namespace litmask_detail

inline std::string encode_lit(const std::vector<uint8_t> &bits) {
    using namespace litmask_detail;
    std::string out = "M";
    size_t i = 0;
    for (; i + 2 < bits.size(); i += 3) {
        uint32_t v = (uint32_t(bits[i]) << 16) | (uint32_t(bits[i + 1]) << 8) | bits[i + 2];
        out += B64[(v >> 18) & 63];
        out += B64[(v >> 12) & 63];
        out += B64[(v >> 6) & 63];
        out += B64[v & 63];
    }
    if (i < bits.size()) {
        uint32_t v = uint32_t(bits[i]) << 16;
        if (i + 1 < bits.size()) v |= uint32_t(bits[i + 1]) << 8;
        out += B64[(v >> 18) & 63];
        out += B64[(v >> 12) & 63];
        out += i + 1 < bits.size() ? B64[(v >> 6) & 63] : '=';
        out += '=';
    }
    return out;
}

inline bool decode_lit(const std::string &cmd, std::vector<uint8_t> &bits) {
    using namespace litmask_detail;
    bits.clear();
    if (cmd.empty() || cmd[0] != 'M') return false;
    uint32_t acc = 0;
    int n = 0;
    for (size_t k = 1; k < cmd.size(); k++) {
        char c = cmd[k];
        if (c == '=' || c == ';') break;
        int v = b64val(c);
        if (v < 0) return false;
        acc = (acc << 6) | uint32_t(v);
        n += 6;
        if (n >= 8) {
            n -= 8;
            bits.push_back(uint8_t((acc >> n) & 255));
        }
    }
    return true;
}

// "M<b64>" or "M<b64>;H<b64>": the lit bits and the hunt bits (empty when there is no H part).
inline bool decode_lit_hunt(const std::string &cmd, std::vector<uint8_t> &lit_bits, std::vector<uint8_t> &hunt_bits) {
    hunt_bits.clear();
    if (!decode_lit(cmd, lit_bits)) return false;
    size_t h = cmd.find(";H");
    if (h == std::string::npos) return true;
    return decode_lit("M" + cmd.substr(h + 2), hunt_bits);
}
inline std::string encode_lit_hunt(const std::vector<uint8_t> &lit_bits, const std::vector<uint8_t> &hunt_bits) {
    std::string m = encode_lit(lit_bits);
    bool any = false;
    for (uint8_t b : hunt_bits) any = any || b;
    if (!any) return m;
    return m + ";H" + encode_lit(hunt_bits).substr(1);
}

// Convenience: id (1-based) <-> bit.
inline bool lit_has(const std::vector<uint8_t> &bits, int id) {
    size_t b = size_t(id - 1);
    return b / 8 < bits.size() && (bits[b / 8] >> (b % 8)) & 1;
}
inline void lit_set(std::vector<uint8_t> &bits, int id, bool on) {
    size_t b = size_t(id - 1);
    if (b / 8 >= bits.size()) bits.resize(b / 8 + 1, 0);
    if (on) bits[b / 8] |= uint8_t(1 << (b % 8));
    else bits[b / 8] &= uint8_t(~(1 << (b % 8)));
}

}  // namespace live
