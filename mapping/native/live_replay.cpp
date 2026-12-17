// live_replay: runs the live engine on real recordings (*.rec), with the lit sets the recording's
// commands set (the engine's own commands are ignored), and reports the same metrics as live_sim
// minus the truth; compares with a reference map (--batch, e.g. the app's exported map3d.json) after
// similarity alignment for the LEDs both have.
//
//   live_replay <plan.json> <file.rec> [more.rec ...] [--joint] [--batch map3d.json]
//               [--no-sensor] [--verbose] [--json out.json] [--spacing m] [--threaded [--speed X]]
//               [--fate fate.tsv] [--log engine.log] [--min-mapped N] [--max-lost S]
//
// Example (the bundled recording, 1200 LEDs on a spruce):
//   live_replay examples/codeplan-tree1200.json examples/live-20261020-192954.rec
//               --batch examples/map3d-20261020-v11.json      (one line)
//
// The colour model is the recording's calibration ("calibration.colour" {r,g,b,grey} in the header;
// older recordings: a top-level "colour" array), exactly what the phone handed the engine.
// --threaded runs the worker on its own thread like the phone, pacing the frames at X x real time
// (default 1); the result then varies a little from run to run (the phone does too).
// --fate writes one row per LED: what became of it (see print_fate).
//
// Old recordings (before the live mapper) use the 400-LED batch plan: "S<r>" = anchors + batch r,
// "S0" = all, "S9" = anchors, "X:<ids>" = anchors + ids, "Z:<ids>" = ids, "SX" keeps the set.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include "engine_impl.hpp"
#include "live_common.hpp"

using namespace live;

namespace {

struct Opts {
    std::string plan, batch, json;
    std::vector<std::string> recs;
    bool joint = false, no_sensor = false, verbose = false, threaded = false, default_colour = false;
    double spacing = 0, speed = 1;
    std::string fate, logf;
    int min_mapped = 170;        // acceptance: mapped + approx per recording
    double max_lost = 2.0;       // acceptance: longest pose loss (s)
};

std::vector<char> lit_from(const livetools::Plan &plan, int N, const std::string &cmd, const std::vector<char> &cur,
                           bool &changed) {
    changed = false;
    std::vector<char> lit(N, 0);
    auto anchors = [&]() {
        for (int a : plan.anchors)
            if (a >= 1 && a <= N) lit[a - 1] = 1;
    };
    if (cmd.empty()) return cur;
    if (cmd[0] == 'M') {
        std::vector<uint8_t> bits, hbits;
        if (!decode_lit_hunt(cmd, bits, hbits)) return cur;
        for (int i = 0; i < N; i++) lit[i] = lit_has(bits, i + 1) || lit_has(hbits, i + 1);
    } else if (cmd[0] == 'S') {
        std::string r = cmd.substr(1);
        if (r == "X" || r.empty()) return cur;
        int k = atoi(r.c_str());
        if (k == 0) std::fill(lit.begin(), lit.end(), 1);
        else if (k == 9) anchors();
        else if (k >= 1 && k <= int(plan.batches.size())) {
            anchors();
            for (int i : plan.batches[k - 1])
                if (i >= 1 && i <= N) lit[i - 1] = 1;
        } else return cur;
    } else if ((cmd[0] == 'X' || cmd[0] == 'Z') && cmd.size() > 1 && cmd[1] == ':') {
        if (cmd[0] == 'X') anchors();
        const char *p = cmd.c_str() + 1;
        while (p && *p) {
            p++;
            int n = atoi(p);
            if (n >= 1 && n <= N) lit[n - 1] = 1;
            p = strchr(p, ',');
        }
    } else {
        return cur;
    }
    changed = true;
    return lit;
}

struct Result {
    std::string name;
    int frames = 0, mapped = 0, approx = 0, seen = 0, lit = 0;
    double lost = 0, lost_max = 0, ms_mean = 0, ms_max = 0, med_px = 0;
    double t_lock = -1, t_map = -1;
    double cmp_med = -1, cmp_p95 = -1;
    int cmp_n = 0;
};

}  // namespace

int main(int argc, char **argv) {
    Opts o;
    for (int i = 1; i < argc; i++) {
        std::string s = argv[i];
        if (s == "--joint") o.joint = true;
        else if (s == "--no-sensor") o.no_sensor = true;
        else if (s == "--verbose") o.verbose = true;
        else if (s == "--batch" && i + 1 < argc) o.batch = argv[++i];
        else if (s == "--json" && i + 1 < argc) o.json = argv[++i];
        else if (s == "--spacing" && i + 1 < argc) o.spacing = atof(argv[++i]);
        else if (s == "--threaded") o.threaded = true;
        else if (s == "--default-colour") o.default_colour = true;
        else if (s == "--speed" && i + 1 < argc) o.speed = atof(argv[++i]);
        else if (s == "--fate" && i + 1 < argc) o.fate = argv[++i];
        else if (s == "--log" && i + 1 < argc) o.logf = argv[++i];
        else if (s == "--min-mapped" && i + 1 < argc) o.min_mapped = atoi(argv[++i]);
        else if (s == "--max-lost" && i + 1 < argc) o.max_lost = atof(argv[++i]);
        else if (o.plan.empty()) o.plan = s;
        else o.recs.push_back(s);
    }
    if (o.plan.empty() || o.recs.empty()) {
        fprintf(stderr, "usage: %s plan.json file.rec [...] [--joint] [--batch map3d.json] [--no-sensor] [--verbose]\n"
                "       [--min-mapped N (170)] [--max-lost S (2.0)]   acceptance thresholds for the exit code\n",
                argv[0]);
        return 2;
    }
    livetools::Plan plan = livetools::load_plan(o.plan);
    std::map<int, Vec3> batch;
    if (!o.batch.empty()) {
        m3d::Json j = m3d::Json::parse(livetools::slurp(o.batch));
        for (auto &kv : j["leds"].obj)
            batch[atoi(kv.first.c_str())] = Vec3(kv.second.arr[0].num, kv.second.arr[1].num, kv.second.arr[2].num);
    }
    EngineOptions &eo = engine_options();
    eo.synchronous = !o.threaded;
    eo.verbose = o.verbose || !o.logf.empty();
    if (!o.logf.empty()) eo.log = fopen(o.logf.c_str(), "w");
    eo.no_sensor_tracking = o.no_sensor;

    std::vector<Result> results;
    std::unique_ptr<Engine> engine;
    Engine::Impl *impl = nullptr;
    const int N = plan.cfg.n_leds;
    for (size_t ri = 0; ri < o.recs.size(); ri++) {
        livetools::Rec rec = livetools::read_rec_all(o.recs[ri]);
        const m3d::Json &h = rec.header;
        if (!engine || !o.joint) {
            Config cfg = plan.cfg;
            cfg.width = int(h["width"].number(1920));
            cfg.height = int(h["height"].number(1440));
            cfg.focal_px = h["focal"].number(1300);
            cfg.code_hz = h["hz"].number(10);
            cfg.led_spacing_m = o.spacing > 0 ? o.spacing : h["config"]["led_spacing_m"].number(0);
            cfg.walk_mode = 0;
            cfg.max_lit = 600;
            engine.reset(new Engine(cfg));
            impl = static_cast<Engine::Impl *>(engine_internals(*engine));
            const m3d::Json &cal = h["calibration"]["colour"];
            if (o.default_colour) {
                // the engine's built-in model (what older live_replay versions used)
            } else if (cal.type == m3d::Json::Obj && cal["r"].type == m3d::Json::Arr) {
                ColourModel cm;
                const char *nm[4] = {"r", "g", "b", "grey"};
                for (int c = 0; c < 4; c++) {
                    const auto &g = cal[nm[c]].arr;
                    ColourModel::Gauss q{g[0].num, g[1].num, g[2].num, g[3].num, g[4].num};
                    if (c < 3) cm.rgb[c] = q;
                    else cm.grey = q;
                }
                cm.valid = true;
                engine->set_colour_model(cm);
            } else if (h["colour"].type == m3d::Json::Arr && h["colour"].arr.size() == 4) {
                ColourModel cm;
                for (int c = 0; c < 4; c++) {
                    const auto &g = h["colour"].arr[c].arr;
                    ColourModel::Gauss q{g[0].num, g[1].num, g[2].num, g[3].num, g[4].num};
                    if (c < 3) cm.rgb[c] = q;
                    else cm.grey = q;
                }
                cm.valid = true;
                engine->set_colour_model(cm);
            }
        }
        Result res;
        {
            std::string p = o.recs[ri];
            size_t sl = p.find_last_of('/');
            res.name = sl == std::string::npos ? p : p.substr(sl + 1);
        }
        std::vector<char> lit(N, 0);
        size_t qi = 0, gi = 0, ti = 0;
        bool started = false;
        double lost_run = 0, t_prev = -1, t_first = rec.frames.empty() ? 0 : rec.frames[0].t;
        double shift_sum = 0, matched_sum = 0, kept_sum = 0;
        double next_report = 5;
        auto wall0 = std::chrono::steady_clock::now();
        std::vector<int> lit_fr(N + 1, 0), id_fr(N + 1, 0);
        std::vector<double> first_id(N + 1, -1);
        std::vector<int> rings_ours, rings_other, rings_white, rings_static;
        const int frames_before = int(impl->frames_done);
        const double ms_before = impl->ms_sum;
        impl->ms_max = 0;
        for (const livetools::RecFrame &f : rec.frames) {
            if (o.threaded) {
                double target = (f.t - t_first) / std::max(0.01, o.speed);
                while (std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count() < target)
                    std::this_thread::sleep_for(std::chrono::microseconds(500));
            }
            // Sensor samples up to 30 ms after the frame (they arrive while the frame is processed).
            while (qi < rec.quat.size() && rec.quat[qi][0] <= f.t + 0.03) {
                const auto &q = rec.quat[qi++];
                engine->rotation(q[0], float(q[1]), float(q[2]), float(q[3]), float(q[4]));
            }
            while (gi < rec.gyro.size() && rec.gyro[gi][0] <= f.t + 0.03) {
                const auto &g = rec.gyro[gi++];
                engine->gyro(g[0], float(g[1]), float(g[2]), float(g[3]));
            }
            if (!started) {
                engine->start();
                started = true;
            }
            // Recorded commands whose reply arrived before this frame.
            while (ti < rec.texts.size() && rec.texts[ti].t <= f.t) {
                const std::string &s = rec.texts[ti].s;
                double t = rec.texts[ti].t;
                ti++;
                size_t arrow = s.find(" -> ");
                std::string cmd = arrow == std::string::npos ? s : s.substr(0, arrow);
                std::string reply = arrow == std::string::npos ? "" : s.substr(arrow + 4);
                bool changed = false;
                std::vector<char> nl = lit_from(plan, N, cmd, lit, changed);
                if (changed) {
                    lit = nl;
                    std::vector<uint8_t> bits((N + 7) / 8, 0);
                    for (int i = 0; i < N; i++)
                        if (lit[i]) lit_set(bits, i + 1, true);
                    engine->command_done(t, encode_lit(bits), reply);
                } else if (!cmd.empty() && cmd[0] == 'K') {
                    std::string k = cmd.size() > 1 ? cmd : "K" + std::to_string(int(h["hz"].number(10)));
                    engine->command_done(t, k, reply);
                } else if (!cmd.empty() && (cmd[0] == 'V' || cmd[0] == 'W')) {
                    engine->command_done(t, cmd, reply);
                }
            }
            engine->frame(f.t, f.exp, f.spots.data(), int(f.spots.size()));
            {
                const TrackerStats &ts = impl->tracker.stats;
                shift_sum += ts.shift;
                matched_sum += ts.matched;
                kept_sum += double(impl->kept_spots.size());
            }
            engine->take_commands();   // the recording decides what is lit
            engine->take_phrases();
            res.frames++;
            {
                std::lock_guard<std::mutex> g(impl->m);
                for (int i = 0; i < N; i++) lit_fr[i + 1] += impl->lit[i] != 0;
                for (int k : impl->tracker.active) {
                    const Track &tr = impl->tracker.tracks[k];
                    if (tr.spot < 0 || !tr.led) continue;
                    id_fr[tr.led]++;
                    if (first_id[tr.led] < 0) first_id[tr.led] = f.t - t_first;
                }
            }
            if (res.frames % 10 == 0) {
                Snapshot sn = engine->snapshot();
                int a = 0, b = 0, wh = 0, st = 0;
                for (const TrackState &ts : sn.tracks2d) {
                    st += ts.status == TrackStatus::Static;
                    if (ts.status == TrackStatus::Noise || ts.status == TrackStatus::Static) continue;
                    (ts.ours ? a : b)++;
                    wh += ts.ours && (ts.status == TrackStatus::Decoding || ts.status == TrackStatus::New);
                }
                rings_ours.push_back(a);
                rings_other.push_back(b);
                rings_white.push_back(wh);
                rings_static.push_back(st);
            }
            if (t_prev >= 0) {
                if (impl->map_ready && !impl->pose_valid) {
                    lost_run += f.t - t_prev;
                    res.lost += f.t - t_prev;
                    res.lost_max = std::max(res.lost_max, lost_run);
                } else {
                    lost_run = 0;
                }
            }
            t_prev = f.t;
            if (res.t_lock < 0 && impl->clock.model.valid) res.t_lock = f.t - t_first;
            if (res.t_map < 0 && impl->map_ready) res.t_map = f.t - t_first;
            if (f.t - t_first >= next_report) {
                next_report += 5;
                Snapshot s = engine->snapshot();
                printf("  %-26s %5.1f s: mapped %3d approx %3d seen %3d lit %3d | %s\n", res.name.c_str(), f.t - t_first,
                       s.mapped, s.approx, s.seen, s.lit, s.status.c_str());
            }
        }
        // Before finish: what the walk achieved, per LED.
        std::vector<LedStatus> st_before(N);
        std::vector<size_t> views_before(N);
        int orphans = 0;
        {
            std::lock_guard<std::mutex> g(impl->m);
            for (int i = 0; i < N; i++) {
                st_before[i] = impl->lms[i].status;
                views_before[i] = impl->lms[i].views.size();
                bool done = st_before[i] == LedStatus::Mapped || st_before[i] == LedStatus::Approx;
                orphans += done && views_before[i] < 3;
            }
        }
        if (!o.joint || ri + 1 == o.recs.size()) engine->finish();
        Snapshot s = engine->snapshot();
        res.mapped = s.mapped;
        res.approx = s.approx;
        res.seen = s.seen;
        res.lit = s.lit;
        res.ms_mean = impl->frames_done > frames_before ? (impl->ms_sum - ms_before) / (impl->frames_done - frames_before) : 0;
        res.ms_max = impl->ms_max;
        res.med_px = impl->ba_err;
        double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
        if (!batch.empty()) {
            std::vector<Vec3> est, ref;
            for (int i = 0; i < N; i++)
                if (s.leds[i].status == LedStatus::Mapped && batch.count(i + 1)) {
                    est.push_back(Vec3(s.leds[i].x, s.leds[i].y, s.leds[i].z));
                    ref.push_back(batch[i + 1]);
                }
            double sc;
            Mat3 R;
            Vec3 t;
            if (est.size() >= 10 && livetools::align(est, ref, sc, R, t)) {
                std::vector<double> e;
                for (size_t k = 0; k < est.size(); k++) e.push_back((sc * R * est[k] + t - ref[k]).norm());
                auto st = livetools::stats_of(e);
                res.cmp_med = st.median;
                res.cmp_p95 = st.p95;
                res.cmp_n = st.n;
            }
        }
        printf("%s: %d frames in %.1f s | timing locked at %.1f s (score %.2f, readout %.0f ms, drift %.0f ppm) | map at "
               "%.1f s | mapped %d approx %d seen %d (lit %d) | pose lost %.1f s (longest %.1f s) | frame() %.2f ms mean, "
               "%.1f max | BA %.2f px, f %.1f k1 %.4f | vs batch: median %.4f p95 %.4f (height units, n %d)\n",
               res.name.c_str(), res.frames, wall, res.t_lock, impl->clock.model.score, impl->clock.model.readout * 1000,
               impl->clock.drift_ppm(), res.t_map, res.mapped, res.approx, res.seen, res.lit, res.lost, res.lost_max,
               res.ms_mean, res.ms_max, res.med_px, s.focal_px, s.k1, res.cmp_med, res.cmp_p95, res.cmp_n);
        {
            const GlimpsePool &gp = impl->glimpses;
            int placed = 0, lone = 0, r3 = 0, r6 = 0, pos8 = 0;
            for (const GlimpsePoint &p : gp.pts) {
                if (!p.has_x) { lone++; continue; }
                placed++;
                r3 += p.rays.size() >= 3;
                r6 += p.rays.size() >= 6;
                bool sp[CODE_DATA] = {};
                for (const auto &kv : p.ev) {
                    int sl = pmod(kv.first, CODE_PERIOD);
                    if (sl >= CODE_SYNC && kv.second[3] >= 0.5f) sp[sl - CODE_SYNC] = true;
                }
                int c = 0;
                for (bool b : sp) c += b;
                pos8 += c >= 8;
            }
            if (getenv("GLIMPSE_DEBUG")) {   // per-point dump on stderr (GL = decoded point, GW = wire check, GD = undecoded)
                std::vector<float> scr;
                for (const GlimpsePoint &p : gp.pts) {
                    if (p.led) {
                        const Landmark &l = impl->lms[p.led - 1];
                        bool done = l.status == LedStatus::Mapped || l.status == LedStatus::Approx;
                        fprintf(stderr, "GL\t%d\t%d\t%.3f\t%zu\t%.1f\n", p.led, done ? 1 : (l.status == LedStatus::Glimpse ? 2 : 0),
                                l.has_pos && impl->gap_map > 0 ? (l.X - p.X).norm() / impl->gap_map : -1.0, p.rays.size(), p.margin);
                        if (done || l.status == LedStatus::Glimpse) {
                            // wire check vs mapped id-neighbours
                            for (int dd = -2; dd <= 2; dd++) {
                                int j = p.led + dd;
                                if (!dd || j < 1 || j > N || !impl->strands.same_column(p.led, j)) continue;
                                const Landmark &q = impl->lms[j - 1];
                                if (!(q.status == LedStatus::Mapped || q.status == LedStatus::Approx) || !q.has_pos) continue;
                                fprintf(stderr, "GW\t%d\t%d\t%d\t%.3f\n", p.led, done ? 1 : 2, std::abs(dd), (q.X - p.X).norm() / impl->gap_map);
                            }
                        }
                    }
                    if (!p.has_x || p.led) continue;
                    GlimpseDecode d;
                    gp.decode(p, impl->codes, impl->lith, impl->clock.model.t0, impl->clock.model.slot, d, scr);
                    if (d.positions >= 8)
                        fprintf(stderr, "GD\t%zu\t%d\t%.2f\t%.2f\t%.1f\t%d\t%zu\n", p.rays.size(), d.positions, d.sync_mean, d.sync_w, d.margin, d.candidates, p.ev.size());
                }
            }
            printf("  glimpses: %d rays, %d points now (%d lone rays, %d placed: %d with >= 3 rays, %d >= 6, %d with >= 8 "
                   "data positions), %d decoded\n",
                   gp.n_rays, int(gp.pts.size()), lone, placed, r3, r6, pos8, gp.n_decoded);
        }
        printf("  decoder: %d identified, %d splits, %d conflicts, %d merged, %d demoted; keyframes %zu\n", impl->n_ident,
               impl->n_split, impl->n_conflict, impl->n_merged, impl->n_demote, impl->kfs.size());
        printf("  tracker: residual global shift %.2f px/frame after the %s prediction, %.0f %% of the kept spots matched, "
               "%d re-linked\n",
               shift_sum / std::max(1, res.frames), o.no_sensor ? "constant-velocity" : "rotation-sensor",
               100.0 * matched_sum / std::max(1.0, kept_sum), impl->tracker.relinked);
        {
            // Fate of every LED.
            int done_b = 0, never = 0, ident_np = 0, glimpse = 0, dropped_fin = 0;
            for (int i = 0; i < N; i++) {
                bool db = st_before[i] == LedStatus::Mapped || st_before[i] == LedStatus::Approx;
                bool da = s.leds[i].status == LedStatus::Mapped || s.leds[i].status == LedStatus::Approx;
                done_b += db;
                glimpse += st_before[i] == LedStatus::Glimpse;
                if (!db && st_before[i] != LedStatus::Glimpse) (id_fr[i + 1] > 0 ? ident_np : never)++;
                dropped_fin += db && !da;
            }
            auto med = [](std::vector<int> v) { return v.empty() ? 0 : (std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()), v[v.size() / 2]); };
            printf("  fate: done before finish %d (orphans < 3 views %d), dropped at finish %d, glimpse %d, "
                   "identified but not placed %d, never identified %d | per frame (medians): rings %d (white %d), "
                   "no ring %d, static %d\n",
                   done_b, orphans, dropped_fin, glimpse, ident_np, never, med(rings_ours), med(rings_white),
                   med(rings_other), med(rings_static));
            if (!o.fate.empty()) {
                FILE *ff = fopen(o.fate.c_str(), "w");
                if (ff) {
                    fprintf(ff, "id\tstatus_walk\tviews_walk\tstatus_final\tlit_s\tid_frames\tfirst_id_s\n");
                    for (int i = 0; i < N; i++)
                        fprintf(ff, "%d\t%d\t%zu\t%d\t%.1f\t%d\t%.1f\n", i + 1, int(st_before[i]), views_before[i],
                                int(s.leds[i].status), lit_fr[i + 1] / 30.0, id_fr[i + 1], first_id[i + 1]);
                    fclose(ff);
                }
            }
        }
        results.push_back(res);
        if (!o.json.empty() && (!o.joint || ri + 1 == o.recs.size())) {
            std::string path = o.json;
            if (!o.joint && o.recs.size() > 1) path += "." + std::to_string(ri + 1);
            FILE *jf = fopen(path.c_str(), "w");
            if (jf) {
                fputs(engine->export_json().c_str(), jf);
                fclose(jf);
            }
        }
    }
    bool pass = true;
    for (const Result &r : results)
        if (r.mapped + r.approx < o.min_mapped || r.lost_max > o.max_lost) pass = false;
    printf("REPLAY ACCEPTANCE (>= %d mapped+approx, pose never lost > %.1f s): %s\n", o.min_mapped, o.max_lost,
           pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
