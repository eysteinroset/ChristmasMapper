#include "decoder.hpp"

namespace live {

void LitCodes::build(const std::vector<char> &lit, const std::vector<std::array<uint8_t, CODE_DATA>> &all) {
    ids.clear();
    codes.clear();
    for (size_t i = 0; i < lit.size(); i++)
        if (lit[i]) {
            ids.push_back(int(i) + 1);
            codes.push_back(all[i]);
        }
}

void Decoder::add(Track &t, long long abs, const float l[3], float w, bool off) {
    SlotEv &e = t.ev[pmod(abs, Track::EVN)];
    if (e.abs != abs) {
        e = SlotEv();
        e.abs = abs;
    }
    for (int c = 0; c < 3; c++) e.l[c] += w * l[c];
    e.w += w;
    if (e.n < 255) e.n++;
    if (w > 0.5f && e.nc < 255) {
        e.nc++;
        e.noff += off;
    }
    if (abs > t.ev_last_abs) t.ev_last_abs = abs;
}

bool Decoder::decode(const Track &t, const LitCodes &lit, DecodeOut &out, std::vector<float> &scratch) {
    out = DecodeOut();
    if (t.ev_last_abs == LLONG_MIN) return false;
    float E[CODE_DATA][3] = {};
    bool seen[CODE_DATA] = {};
    double slw = 0, sw = 0;
    int nc = 0, noff = 0;
    long long amin = LLONG_MAX, amax = LLONG_MIN;
    const long long lo = t.ev_last_abs - WINDOW;
    for (const SlotEv &e : t.ev) {
        if (e.abs == LLONG_MIN || e.abs <= lo) continue;
        int s = pmod(e.abs, CODE_PERIOD);
        if (s < CODE_SYNC) {
            slw += e.l[s];
            sw += e.w;
            continue;
        }
        nc += e.nc;
        noff += e.noff;
        if (e.w < 0.05f) continue;
        const int j = s - CODE_SYNC;
        const float inv = 1.0f / std::max(1.0f, e.w);
        for (int c = 0; c < 3; c++) E[j][c] += e.l[c] * inv;
        if (e.w >= 0.5f) {
            seen[j] = true;
            out.entries++;
            amin = std::min(amin, e.abs);
            amax = std::max(amax, e.abs);
        }
    }
    for (bool b : seen) out.slots += b;
    out.span = out.entries ? int(amax - amin + 1) : 0;
    out.sync_w = float(sw);
    out.sync_mean = sw > 0 ? float(slw / sw) : 0;
    out.sync_ok = sw < 1.0 || out.sync_mean > SYNC_MIN;
    out.mixed = nc >= 6 ? float(noff) / nc : 0.f;
    const int n = int(lit.ids.size());
    if (n == 0 || out.slots == 0) return false;
    scratch.resize(n);
    int b1 = -1, b2 = -1;
    for (int i = 0; i < n; i++) {
        const uint8_t *cw = lit.codes[i].data();
        float s = 0;
        for (int j = 0; j < CODE_DATA; j++) s += E[j][cw[j]];
        scratch[i] = s;
        if (b1 < 0 || s > scratch[b1]) { b2 = b1; b1 = i; }
        else if (b2 < 0 || s > scratch[b2]) b2 = i;
    }
    out.best = lit.ids[b1];
    out.second = b2 >= 0 ? lit.ids[b2] : 0;
    out.margin = b2 >= 0 ? scratch[b1] - scratch[b2] : 1e9f;
    return out.margin >= MIN_MARGIN && out.slots >= MIN_SLOTS && out.sync_ok && out.mixed < MAX_MIXED;
}

int Decoder::check(Track &t, const std::array<uint8_t, CODE_DATA> &code) {
    // Entries strictly before the latest abs slot are complete.
    if (t.ev_last_abs == LLONG_MIN) return 0;
    int done = 0;
    long long next = t.checked_abs;
    for (long long a = std::max(t.checked_abs + 1, t.ev_last_abs - Track::EVN + 1); a < t.ev_last_abs; a++) {
        const SlotEv &e = t.ev[pmod(a, Track::EVN)];
        next = a;
        if (e.abs != a) continue;
        int s = pmod(a, CODE_PERIOD);
        if (s < CODE_SYNC || e.w < 0.6f) continue;
        const float inv = 1.0f / std::max(1.0f, e.w);
        float v[3], mx = -1e9f;
        for (int c = 0; c < 3; c++) {
            v[c] = e.l[c] * inv;
            mx = std::max(mx, v[c]);
        }
        bool miss = mx - v[code[s - CODE_SYNC]] > 1.5f;
        t.check_bits = ((t.check_bits << 1) | (miss ? 1 : 0)) & 0xFF;
        t.checks++;
        done++;
    }
    if (next > t.checked_abs) t.checked_abs = next;
    return done;
}

}  // namespace live
