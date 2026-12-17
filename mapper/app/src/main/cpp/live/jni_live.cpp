// jni_live.cpp – JNI glue for LiveNative.java over live::Engine (live.hpp). Only this file knows
// about Java: nanoseconds become seconds here, the config arrives as JSON (map3d/json.hpp), and the
// snapshot is flattened into the app's preallocated arrays (layout documented in LiveNative.java).
// Android only: the PC build (mapping/native) must leave this file out.
#include <jni.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "json.hpp"
#include "live.hpp"

namespace {

static_assert(sizeof(live::Spot) == 6 * sizeof(float), "live::Spot must be the detector's 6 packed floats");
static_assert(std::is_standard_layout<live::Spot>::value, "live::Spot must be plain data");

constexpr int N_INTS = 19, N_DOUBLES = 35, LED_STRIDE = 7, TRACK_STRIDE = 6, EXPECTED_STRIDE = 5, REGION_STRIDE = 6,
              COLOUR_MODEL_LEN = 20;
constexpr double NS = 1e-9;

struct Handle {
    std::unique_ptr<live::Engine> engine;
    std::vector<live::Spot> spots;   // frame(): reused, camera thread only
    std::mutex snap_mutex;           // guards scratch
    std::vector<float> scratch;      // snapshot(): reused
};

Handle *get(jlong h) { return reinterpret_cast<Handle *>(h); }

std::string from_java(JNIEnv *env, jstring s) {
    if (!s) return {};
    const char *c = env->GetStringUTFChars(s, nullptr);
    if (!c) return {};
    std::string out(c);
    env->ReleaseStringUTFChars(s, c);
    return out;
}

// NewStringUTF wants (modified) UTF-8 and aborts under CheckJNI on anything else: keep valid 1-3 byte
// sequences, replace the rest with '?'.
jstring to_java(JNIEnv *env, const std::string &s) {
    std::string out;
    out.reserve(s.size());
    for (size_t i = 0; i < s.size();) {
        unsigned char c = (unsigned char)s[i];
        int len = c < 0x80 ? 1 : (c >> 5) == 0x6 ? 2 : (c >> 4) == 0xE ? 3 : 0;
        bool ok = len > 0 && c != 0 && i + len <= s.size();
        for (int k = 1; ok && k < len; k++) ok = ((unsigned char)s[i + k] >> 6) == 0x2;
        if (ok) {
            out.append(s, i, size_t(len));
            i += size_t(len);
        } else {
            out += '?';
            i++;
        }
    }
    return env->NewStringUTF(out.c_str());
}

void throw_java(JNIEnv *env, const char *cls, const char *msg) {
    if (env->ExceptionCheck()) return;
    jclass c = env->FindClass(cls);
    if (c) env->ThrowNew(c, msg);
}

// Engine errors become Java RuntimeExceptions instead of taking the app down.
template <class F>
void guarded(JNIEnv *env, F &&f) {
    try {
        f();
    } catch (const std::exception &e) {
        throw_java(env, "java/lang/RuntimeException", e.what());
    } catch (...) {
        throw_java(env, "java/lang/RuntimeException", "live engine: unknown error");
    }
}

int colour_of(char ch, int id) {
    if (ch == 'R') return 0;
    if (ch == 'G') return 1;
    if (ch == 'B') return 2;
    throw std::runtime_error("config: bad colour '" + std::string(1, ch) + "' in the code of LED " + std::to_string(id));
}

live::Config parse_config(const std::string &text) {
    m3d::Json j = m3d::Json::parse(text);
    if (j.type != m3d::Json::Obj) throw std::runtime_error("config: not a JSON object");
    live::Config c;
    c.n_leds = int(j["n_leds"].number(0));
    if (c.n_leds <= 0) throw std::runtime_error("config: n_leds missing");
    for (const m3d::Json &v : j["chains"].arr) c.chains.push_back(int(v.number(0)));
    if (c.chains.empty()) c.chains.push_back(c.n_leds);
    c.column_len = int(j["column_len"].number(c.column_len));
    c.led_spacing_m = j["led_spacing_m"].number(c.led_spacing_m);

    const std::vector<m3d::Json> &codes = j["codes"].arr;
    if (int(codes.size()) < c.n_leds)
        throw std::runtime_error("config: " + std::to_string(codes.size()) + " codes for " + std::to_string(c.n_leds) + " LEDs");
    c.codes.resize(size_t(c.n_leds));
    for (int i = 0; i < c.n_leds; i++) {
        const std::string &s = codes[size_t(i)].str;
        if (s.size() != size_t(live::CODE_DATA))
            throw std::runtime_error("config: the code of LED " + std::to_string(i + 1) + " is not " +
                                     std::to_string(live::CODE_DATA) + " slots");
        for (int k = 0; k < live::CODE_DATA; k++) c.codes[size_t(i)][size_t(k)] = uint8_t(colour_of(s[size_t(k)], i + 1));
    }
    const std::vector<m3d::Json> &ci = j["code_index"].arr;
    c.code_index.resize(size_t(c.n_leds));
    for (int i = 0; i < c.n_leds; i++) c.code_index[size_t(i)] = i < int(ci.size()) ? int(ci[size_t(i)].number(i)) : i;

    c.code_hz = j["code_hz"].number(c.code_hz);
    c.max_lit = int(j["max_lit"].number(c.max_lit));
    c.width = int(j["width"].number(c.width));
    c.height = int(j["height"].number(c.height));
    double f = j["focal_px"].number(0);
    if (f > 0) c.focal_px = f;   // else keep the engine's default guess
    c.walk_mode = int(j["walk_mode"].number(c.walk_mode));
    return c;
}

// Elements of a Java array that hold whole items of `stride`, capped at n.
int fit(JNIEnv *env, jarray a, size_t n, int stride) {
    if (!a) return 0;
    size_t room = size_t(env->GetArrayLength(a)) / size_t(stride);
    return int(std::min(n, room));
}

}  // namespace

#define LIVE_FN(name) Java_no_mappedchristmas_mapper_LiveNative_##name

extern "C" {

JNIEXPORT jlong JNICALL LIVE_FN(create)(JNIEnv *env, jclass, jstring json) {
    try {
        live::Config cfg = parse_config(from_java(env, json));
        auto h = std::make_unique<Handle>();
        h->engine = std::make_unique<live::Engine>(cfg);
        return reinterpret_cast<jlong>(h.release());
    } catch (const std::exception &e) {
        throw_java(env, "java/lang/IllegalArgumentException", e.what());
    } catch (...) {
        throw_java(env, "java/lang/IllegalArgumentException", "live engine: unknown error");
    }
    return 0;
}

JNIEXPORT void JNICALL LIVE_FN(destroy)(JNIEnv *, jclass, jlong h) {
    delete get(h);   // ~Engine joins its worker thread
}

JNIEXPORT void JNICALL LIVE_FN(setColourModel)(JNIEnv *env, jclass, jlong hh, jdoubleArray model) {
    Handle *h = get(hh);
    if (!h || !model || env->GetArrayLength(model) < COLOUR_MODEL_LEN) {
        throw_java(env, "java/lang/IllegalArgumentException", "colour model: 20 values expected");
        return;
    }
    double v[COLOUR_MODEL_LEN];
    env->GetDoubleArrayRegion(model, 0, COLOUR_MODEL_LEN, v);
    live::ColourModel m;
    live::ColourModel::Gauss *g[4] = {&m.rgb[0], &m.rgb[1], &m.rgb[2], &m.grey};
    for (int k = 0; k < 4; k++) {
        const double *p = v + 5 * k;
        g[k]->mx = p[0];
        g[k]->my = p[1];
        g[k]->cxx = p[2];
        g[k]->cxy = p[3];
        g[k]->cyy = p[4];
    }
    m.valid = true;
    guarded(env, [&] { h->engine->set_colour_model(m); });
}

JNIEXPORT void JNICALL LIVE_FN(frame)(JNIEnv *env, jclass, jlong hh, jlong t_ns, jlong exposure_ns,
                                      jfloatArray spots, jint n) {
    Handle *h = get(hh);
    if (!h) return;
    int count = std::max(0, std::min(int(n), fit(env, spots, size_t(std::max(0, int(n))), 6)));
    if (h->spots.size() < size_t(count)) h->spots.resize(size_t(count));   // grows once, then reused
    if (count > 0) env->GetFloatArrayRegion(spots, 0, count * 6, reinterpret_cast<jfloat *>(h->spots.data()));
    guarded(env, [&] { h->engine->frame(double(t_ns) * NS, double(exposure_ns) * NS, h->spots.data(), count); });
}

JNIEXPORT void JNICALL LIVE_FN(gyro)(JNIEnv *env, jclass, jlong hh, jlong t_ns, jfloat wx, jfloat wy, jfloat wz) {
    Handle *h = get(hh);
    if (!h) return;
    guarded(env, [&] { h->engine->gyro(double(t_ns) * NS, wx, wy, wz); });
}

JNIEXPORT void JNICALL LIVE_FN(rotation)(JNIEnv *env, jclass, jlong hh, jlong t_ns, jfloat qw, jfloat qx,
                                         jfloat qy, jfloat qz) {
    Handle *h = get(hh);
    if (!h) return;
    guarded(env, [&] { h->engine->rotation(double(t_ns) * NS, qw, qx, qy, qz); });
}

JNIEXPORT void JNICALL LIVE_FN(commandDone)(JNIEnv *env, jclass, jlong hh, jlong t_ns, jstring cmd, jstring reply) {
    Handle *h = get(hh);
    if (!h) return;
    std::string c = from_java(env, cmd), r = from_java(env, reply);
    guarded(env, [&] { h->engine->command_done(double(t_ns) * NS, c, r); });
}

JNIEXPORT void JNICALL LIVE_FN(commandFailed)(JNIEnv *env, jclass, jlong hh, jstring cmd) {
    Handle *h = get(hh);
    if (!h) return;
    std::string c = from_java(env, cmd);
    guarded(env, [&] { h->engine->command_failed(c); });
}

JNIEXPORT void JNICALL LIVE_FN(start)(JNIEnv *env, jclass, jlong hh) {
    Handle *h = get(hh);
    if (!h) return;
    guarded(env, [&] { h->engine->start(); });
}

JNIEXPORT void JNICALL LIVE_FN(finish)(JNIEnv *env, jclass, jlong hh) {
    Handle *h = get(hh);
    if (!h) return;
    guarded(env, [&] { h->engine->finish(); });
}

JNIEXPORT jobjectArray JNICALL LIVE_FN(takeCommands)(JNIEnv *env, jclass, jlong hh) {
    Handle *h = get(hh);
    if (!h) return nullptr;
    std::vector<std::string> cmds;
    guarded(env, [&] { cmds = h->engine->take_commands(); });
    if (env->ExceptionCheck()) return nullptr;
    jclass string_class = env->FindClass("java/lang/String");
    jobjectArray out = env->NewObjectArray(jsize(cmds.size()), string_class, nullptr);
    if (!out) return nullptr;
    for (size_t i = 0; i < cmds.size(); i++) {
        jstring s = to_java(env, cmds[i]);
        env->SetObjectArrayElement(out, jsize(i), s);
        env->DeleteLocalRef(s);
    }
    return out;
}

JNIEXPORT jintArray JNICALL LIVE_FN(takePhrases)(JNIEnv *env, jclass, jlong hh) {
    Handle *h = get(hh);
    if (!h) return nullptr;
    std::vector<live::Phrase> phrases;
    guarded(env, [&] { phrases = h->engine->take_phrases(); });
    if (env->ExceptionCheck()) return nullptr;
    std::vector<jint> v(phrases.size());
    for (size_t i = 0; i < phrases.size(); i++) v[i] = jint(phrases[i]);
    jintArray out = env->NewIntArray(jsize(v.size()));
    if (out && !v.empty()) env->SetIntArrayRegion(out, 0, jsize(v.size()), v.data());
    return out;
}

JNIEXPORT jstring JNICALL LIVE_FN(exportJson)(JNIEnv *env, jclass, jlong hh) {
    Handle *h = get(hh);
    if (!h) return nullptr;
    std::string json;
    guarded(env, [&] { json = h->engine->export_json(); });
    if (env->ExceptionCheck()) return nullptr;
    return to_java(env, json);
}

JNIEXPORT jstring JNICALL LIVE_FN(snapshot)(JNIEnv *env, jclass, jlong hh, jintArray ints, jdoubleArray doubles,
                                            jfloatArray leds, jfloatArray tracks, jfloatArray trail,
                                            jfloatArray expected, jfloatArray regions) {
    Handle *h = get(hh);
    if (!h) return nullptr;
    live::Snapshot s;
    guarded(env, [&] { s = h->engine->snapshot(); });
    if (env->ExceptionCheck()) return nullptr;

    int n_leds = fit(env, leds, s.leds.size(), LED_STRIDE);
    int n_tracks = fit(env, tracks, s.tracks2d.size(), TRACK_STRIDE);
    int n_trail = fit(env, trail, s.trail.size(), 3);
    int n_expected = fit(env, expected, s.expected.size(), EXPECTED_STRIDE);
    int n_regions = fit(env, regions, s.regions.size(), REGION_STRIDE);

    if (ints) {
        jint iv[N_INTS] = {jint(s.phase), s.total, s.mapped, s.approx, s.interp, s.seen, s.merged, s.lit,
                           s.tracks, s.pose_valid ? 1 : 0, s.scale_known ? 1 : 0, n_trail, n_expected, n_tracks,
                           n_regions, s.glimpse, s.hunt_lit, s.close ? 1 : 0, s.dead_reckoned ? 1 : 0};
        env->SetIntArrayRegion(ints, 0, std::min(jsize(N_INTS), env->GetArrayLength(ints)), iv);
    }
    if (doubles) {
        jdouble dv[N_DOUBLES];
        std::copy(s.R, s.R + 9, dv);
        std::copy(s.t, s.t + 3, dv + 9);
        dv[12] = s.focal_px;
        dv[13] = s.k1;
        dv[14] = s.tree_height;
        dv[15] = s.tree_radius;
        dv[16] = s.azimuth_covered_deg;
        dv[17] = s.azimuth_now_deg;
        dv[18] = s.fps;
        dv[19] = s.ms_per_frame;
        dv[20] = s.cam_distance;
        dv[21] = s.cam_axis_distance;
        dv[22] = s.cam_pitch_deg;
        const live::HuntTarget &g = s.hunt;
        const double hv[12] = {g.active ? 1.0 : 0.0, g.x, g.y, g.z, g.radius, double(g.n_leds),
                               g.view[0], g.view[1], g.view[2], g.look[0], g.look[1], g.look[2]};
        std::copy(hv, hv + 12, dv + 23);
        env->SetDoubleArrayRegion(doubles, 0, std::min(jsize(N_DOUBLES), env->GetArrayLength(doubles)), dv);
    }

    std::lock_guard<std::mutex> lock(h->snap_mutex);
    std::vector<float> &f = h->scratch;
    if (n_leds > 0) {
        f.resize(size_t(n_leds) * LED_STRIDE);
        for (int i = 0; i < n_leds; i++) {
            const live::LedState &l = s.leds[size_t(i)];
            float *o = &f[size_t(i) * LED_STRIDE];
            o[0] = float(int(l.status));
            o[1] = l.x;
            o[2] = l.y;
            o[3] = l.z;
            o[4] = l.sigma;
            o[5] = l.lit ? 1.f : 0.f;
            o[6] = l.hunt ? 1.f : 0.f;
        }
        env->SetFloatArrayRegion(leds, 0, n_leds * LED_STRIDE, f.data());
    }
    if (n_tracks > 0) {
        f.resize(size_t(n_tracks) * TRACK_STRIDE);
        for (int i = 0; i < n_tracks; i++) {
            const live::TrackState &t = s.tracks2d[size_t(i)];
            float *o = &f[size_t(i) * TRACK_STRIDE];
            o[0] = t.x;
            o[1] = t.y;
            o[2] = t.r;
            o[3] = float(int(t.status));
            o[4] = float(t.led);
            o[5] = t.ours ? 1.f : 0.f;
        }
        env->SetFloatArrayRegion(tracks, 0, n_tracks * TRACK_STRIDE, f.data());
    }
    if (n_trail > 0) {   // the newest n_trail positions, oldest first
        size_t first = s.trail.size() - size_t(n_trail);
        f.resize(size_t(n_trail) * 3);
        for (int i = 0; i < n_trail; i++)
            std::copy(s.trail[first + size_t(i)].begin(), s.trail[first + size_t(i)].end(), &f[size_t(i) * 3]);
        env->SetFloatArrayRegion(trail, 0, n_trail * 3, f.data());
    }
    if (n_expected > 0) {
        f.resize(size_t(n_expected) * EXPECTED_STRIDE);
        for (int i = 0; i < n_expected; i++) {
            float *o = &f[size_t(i) * EXPECTED_STRIDE];
            std::copy(s.expected[size_t(i)].begin(), s.expected[size_t(i)].end(), o);
            o[3] = size_t(i) < s.expected_state.size() ? float(s.expected_state[size_t(i)]) : 0.f;
            o[4] = size_t(i) < s.expected_led.size() ? float(s.expected_led[size_t(i)]) : 0.f;
        }
        env->SetFloatArrayRegion(expected, 0, n_expected * EXPECTED_STRIDE, f.data());
    }
    if (n_regions > 0) {
        f.resize(size_t(n_regions) * REGION_STRIDE);
        for (int i = 0; i < n_regions; i++) {
            const live::Region &r = s.regions[size_t(i)];
            float *o = &f[size_t(i) * REGION_STRIDE];
            o[0] = r.x;
            o[1] = r.y;
            o[2] = r.z;
            o[3] = r.radius;
            o[4] = float(r.count);
            o[5] = float(r.state);
        }
        env->SetFloatArrayRegion(regions, 0, n_regions * REGION_STRIDE, f.data());
    }
    return to_java(env, s.status);
}

}  // extern "C"
