// Engine internals (shared by engine.cpp, engine_frame.cpp, engine_worker.cpp, export.cpp).
//
// Threads: frame() runs the camera-side work under `m` (tracking, evidence, decoding, pose,
// keyframes, triangulation of new LEDs). The worker thread runs the timing fit, colour refit,
// bootstrap, local/global bundle adjustment, tree frame, planner and advisor: each task copies its
// inputs under `m`, computes without it, and swaps the result in under `m` again. `task_m`
// serialises the worker's tasks with finish().
#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "advisor.hpp"
#include "ba.hpp"
#include "colour.hpp"
#include "decoder.hpp"
#include "engine_opts.hpp"
#include "geometry.hpp"
#include "glimpse.hpp"
#include "litmask.hpp"
#include "live.hpp"
#include "planner.hpp"
#include "timing.hpp"
#include "tracker.hpp"
#include "treeframe.hpp"

namespace live {

struct KeyObs {
    int led;
    float x, y;       // pixels
    int track;        // track id (for undoing a wrong identity)
    uint8_t src;      // 0 = decoded track, 1 = associated by projection
    uint8_t sig10 = 0; // blob width (sigma_eff x 10, 0 = unknown/saturated): diffuse = glow
};

struct Keyframe {
    int frame = 0;
    double t = 0;
    Pose pose;
    bool hasS = false;
    Mat3 S = Mat3::Identity();     // camera -> gravity world (rotation sensor)
    std::vector<KeyObs> obs;       // sorted by led
    int version = 0;               // bumps when the pose changes outside a BA
};

struct Landmark {
    LedStatus status = LedStatus::Unknown;
    bool has_pos = false;          // a 3D estimate (Seen: tentative)
    Vec3 X = Vec3::Zero();         // map coordinates
    std::vector<int> views;        // keyframes that observe it
    int tri_views = 0;             // views at the last triangulation
    float sigma = 0, err = 0, angle = 0;
    int strikes = 0;
    int version = 0;               // bumps when X is set outside a BA
    double t_done = -1;
    bool dirty = false;
    bool has_ray = false;          // a viewing ray from an identification (for a Glimpse placement)
    Vec3 ray_C = Vec3::Zero(), ray_d = Vec3::Zero();
};

struct FrameRec {
    int frame = -1;
    double t = 0;
    bool pose_valid = false;
    Pose pose;
    bool hasS = false;
    Mat3 S = Mat3::Identity();
    int kf = -1;
};

struct SensorBuf {
    std::deque<std::pair<double, Eigen::Quaterniond>> q;   // device -> world
    std::deque<std::pair<double, double>> g;               // gyro rate, deg/s
    std::deque<std::pair<double, Vec3>> w;                 // gyro, rad/s, device axes
    bool rotation_at(double t, Mat3 &Rwd) const;
    // Device rotation vector integrated over (t0, t1] (rad, device axes); false without samples.
    bool gyro_between(double t0, double t1, Vec3 &rot) const;
};

struct Engine::Impl {
    explicit Impl(const Config &c);
    ~Impl();

    // ---- configuration
    Config cfg;
    int N = 0;
    std::vector<std::array<uint8_t, CODE_DATA>> codes;
    std::vector<int> code_index;
    Strands strands;
    EngineOptions opt;

    // ---- threading
    mutable std::mutex m;          // engine state
    std::mutex sm;                 // sensor buffers
    std::mutex task_m;             // worker tasks vs finish()
    std::condition_variable cv;
    std::thread worker;
    bool stop = false;
    void worker_loop();
    void worker_tick(double now);

    // ---- sensors
    SensorBuf sensors;

    // ---- state (under m)
    bool started = false, finished = false, map_ready = false;
    double t_start = 0, t_last = 0, t_first = -1;
    double t_any = 0;                 // latest time seen on any input (frames, sensors, replies)
    bool start_timers_pending = false;   // start() came before any timestamp: set up at the first frame
    void start_timers(double now, bool say);
    int frame_idx = -1;
    Intrinsics K;
    ColourClassifier colour;
    SlotClock clock;
    Tracker tracker;
    std::vector<SpotColour> col;
    std::vector<Spot> kept_spots;         // this frame's spots without the noise specks (and gated)
    std::vector<uint8_t> gate_mask;       // envelope cells (40 px) of this frame
    int gated = 0;                        // spots dropped by the envelope this frame
    bool gate_active = false;             // the envelope has been in use
    void gate_spots(double t, bool hasS, const Mat3 &S);
    static constexpr double GATE_REL = 0.30, GATE_PX = 80;   // envelope margin: share of its extent + px
    std::vector<int> spot_track;
    std::vector<float> scratch;
    Rng rng{20261020};

    // glimpses (anonymous fragments pooled in 3D)
    GlimpsePool glimpses;
    LitHistory lith;
    std::vector<float> gscratch;
    int n_glimpse = 0;
    void glimpse_accumulate(int fi, double t);
    void glimpse_flush(Track &tr);
    void glimpse_found(GlimpsePoint &p, const GlimpseDecode &d);
    // Hunt LEDs (no sync, word[abs % 12]): decode an anonymous track against the hunt set.
    bool hunt_decode(const Track &tr, int &best, float &margin);
    void hunt_check(Track &tr);   // per completed slot: does it still show its hunt LED's word?
    static constexpr int HUNT_MIN_POS = 8;          // distinct positions (of 12) with evidence (the window rule)
    static constexpr double HUNT_MARGIN = 6.0;      // log-likelihood lead over the runner-up
    static constexpr double HUNT_FIT = -1.05;       // mean log P per slot of the winner (log 0.35)
    int n_hunt_ident = 0;
    void place_on_rays_locked();                    // finish: hunt-identified, not triangulated -> Glimpse
    static constexpr double GLIMPSE_MARGIN = 12;   // a glimpse places an LED only this clearly

    // lit set
    std::vector<char> lit;                // M ∪ H as the firmware shows it
    std::vector<char> hunt;               // the H part (no sync, word[abs % 12], hunt level)
    int hunt_level = 8;
    LitCodes litc;                        // normal code candidates (lit, not hunt)
    LitCodes litc_hunt;                   // the hunt set
    std::vector<double> lit_changes;      // times of lit-set changes (latest last)
    int last_level = 2;
    bool level_seen = false;
    bool level_boosted = false;           // the stubborn phase doubled the level once
    std::vector<std::string> cmds;        // outgoing
    std::vector<std::string> pending_m;   // "M" commands sent, not acknowledged yet
    int planner_version_sent = -1;
    double t_last_m = -1e9;
    bool k_acked = false;

    // frames
    static constexpr int FRING = 160;
    std::array<FrameRec, FRING> fring;
    FrameRec &fr(int f) { return fring[f % FRING]; }
    bool have_S_prev = false;
    Mat3 S_prev = Mat3::Identity();
    double t_mid_prev = -1;          // mid-exposure time of the previous frame (gyro integration)

    // pose
    Pose pose;
    bool pose_valid = false;
    int last_valid_frame = -1;
    double t_last_valid = -1;
    Mat3 S_last_valid = Mat3::Identity();
    bool S_last_valid_ok = false;
    Vec3 vel = Vec3::Zero();          // camera centre velocity, map units / s
    int pose_inliers = 0, pose_corr = 0;
    double pose_err = 0;
    std::vector<PoseCorr> corr;
    std::vector<P2> spot_pts;
    GridIndex spot_grid;
    double lost_total = 0;

    // map
    std::vector<Keyframe> kfs;
    std::vector<Landmark> lms;            // index id - 1
    std::vector<int> led_track;           // id -> track pool index (identified), -1
    std::vector<int> dirty;               // LEDs to (re)triangulate
    int last_kf_frame = -1000;
    int ba_local_runs = 0, ba_global_runs = 0;
    double ba_local_ms_max = 0, ba_local_ms_sum = 0, ba_global_ms_max = 0;
    double worker_lock_ms_max = 0;   // longest time a worker task held `m` (the camera thread waits)

    // Lock `m` from a worker task, recording how long it is held.
    struct WorkerLock {
        Impl &s;
        std::unique_lock<std::mutex> lk;
        std::chrono::steady_clock::time_point t0;
        explicit WorkerLock(Impl &s_) : s(s_), lk(s_.m), t0(std::chrono::steady_clock::now()) {}
        ~WorkerLock() {
            double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            if (ms > s.worker_lock_ms_max) s.worker_lock_ms_max = ms;
        }
    };
    double ba_err = 0;
    std::deque<double> done_times;        // when LEDs became done (yield)
    struct Blob {
        int track;      // track id
        double t;       // last update
        Vec3 X;         // map coordinates
    };
    std::vector<Blob> merged_pts;         // anonymous merged blobs (two LEDs in one spot), triangulated

    // ---- hunt (hard mode): wire regions of the unmapped LEDs, the target, the camera's state
    struct Ball {
        Vec3 c = Vec3::Zero();     // map coordinates
        double r = 0;              // map units
        bool ok = false;
    };
    std::vector<Ball> balls;                  // index id - 1 (not done LEDs only)
    std::vector<Region> regions_out;          // tree frame (snapshot)
    std::vector<std::vector<int>> region_ids; // members of each region
    HuntTarget hunt_out;
    Vec3 target_c = Vec3::Zero();             // map coordinates of the current target
    bool have_target = false;
    double t_target = -1e9;                   // when the current target was chosen
    int target_found = 0;                     // done count when it was chosen (progress)
    double t_target_progress = -1e9;
    std::vector<std::pair<Vec3, double>> target_cooldown;   // given-up targets (map) until time
    bool new_target = false;
    float cam_dist_out = 0, cam_axis_out = 0, cam_pitch_out = 0;
    bool close_now = false;
    bool dead_reckoned = false;               // this frame's pose comes from the gyro only (M4)
    Pose dr_pose;                             // the dead-reckoned pose (valid with dead_reckoned)
    Vec3 acq_t = Vec3::Zero();
    int n_acquired = 0;                       // poses found by verification (no prediction)
    double last_exposure = 0.001;
    static constexpr double DR_S = 3.0;       // dead reckoning (sensor rotation, centre held) at most
    static constexpr double ACQ_S = 120.0;    // the sensor's rotation is trusted this long after a pose
    static constexpr int ACQ_MIN = 5, ACQ_SLOTS = 3;
    static constexpr int KF_MIN_INLIERS = 8, DR_MIN_INLIERS = 8;
    static constexpr double ACQ_PX = 8.0;
    int spot_symbol(double t, float y, int id, int j) const;
    // Hunt LEDs show word[slot % 12] with the firmware's slot count since the K: the slot clock's t0
    // is a period start (multiple of 15 slots after the K) but moves on when the clock re-anchors, so
    // its abs index is converted with the K time (good to +-7 slots, the K reply's delay is ~0.1 slot).
    double t_k_first = -1;
    long long k_offset() const {
        const TimingModel &tm = clock.model;
        if (t_k_first < 0 || !tm.valid) return 0;
        return 15 * (long long)std::llround((tm.t0 - t_k_first) / (15 * tm.slot));
    }
    bool acquire_pose(double t, const Mat3 &R, const Spot *spots, int n, std::vector<PoseCorr> &out);
    double walked_deg = 0, az_prev = -1;      // azimuth walked (all laps), for "the laps are done"
    bool w_sent = false;                      // "W" (hunt level) sent
    std::deque<double> hunt_found_times;      // LEDs done while hunting (FoundSome)
    double t_hunt_view = -1e9;                // the target region in view since (for FilmFromBelow/Above)
    int below_above = 0;
    static constexpr double CLOSE_M = 1.3, REGION_M = 0.35, VIEW_M = 0.8, HUNT_RANGE_M = 2.5;
    static constexpr double LAPS = 1.75;      // laps (x the walk's arc) before the hunt may start
    static constexpr double TARGET_GIVEUP_S = 45;   // no find at a target for this long: try another
    static constexpr double TARGET_MAX_S = 60;      // at most this long at one target (one sweep up and down)
    double metres_per_map() const;
    void hunt_geometry_locked(double now, PlannerIn &in);
    void compute_balls_locked();

    // tree frame, walk
    TreeFrame tf;
    std::vector<Vec3> trail;              // camera centres, map coordinates
    std::array<char, 36> az_bins{};
    float az_now = 0;
    double t_cover_grew = 0;
    float cover_deg = 0;
    std::deque<std::pair<double, Vec3>> centres;   // recent camera centres (speed, stall)

    // planner, advisor
    Planner planner;
    Advisor advisor;
    std::vector<Phrase> phrases;
    std::vector<std::array<float, 3>> expected;    // tree frame
    std::vector<int> expected_led;                 // parallel: id (0 = blob)
    std::vector<uint8_t> expected_state;           // parallel: 0 unknown, 1 seen, 2 blob
    double gap_map = 0;                            // median distance of consecutive ids in a column (map units)

    // spot detection threshold (estimated from the dimmest spots), for the glow test
    std::array<int, 64> peak_hist{};
    double spot_threshold = 20;
    uint8_t blob_sigma10(float r, float peak) const;

    // colour refit samples
    std::array<std::deque<std::array<float, 2>>, 3> csamp;
    std::deque<std::array<float, 2>> gsamp;

    // stats
    double ms_ema = 0, fps_ema = 0, ms_max = 0;
    long long frames_done = 0;
    double ms_sum = 0;
    int n_ident = 0, n_split = 0, n_conflict = 0, n_merged = 0, n_demote = 0;

    // worker schedule (data time)
    double next_colour = 0, next_boot = 0, next_local = 0, next_global = 0, next_plan = 0;

    // ---- camera thread (engine_frame.cpp)
    void frame(double t, double exposure, const Spot *spots, int n);
    void add_evidence(Track &tr);
    bool in_lit_guard(double ts) const;
    void decode_tracks(int fi);
    void identify(int ti, int led, float margin);
    void unidentify(int ti, bool remove_obs);
    void split(int ti);
    void attach_track(const Track &tr, int led);
    bool add_obs(int kf, int led, float x, float y, int track, uint8_t src, uint8_t sig10);
    void remove_track_obs(int track_id, int led, int from_frame);
    void strike(int led);
    void unplace(int led, const char *why);
    void classify(Track &tr, const DecodeOut &d, int fi);
    static constexpr double BLINK_W = 1.5;        // sync-slot weight before judging
    static constexpr double BLINK_MIN = -0.6931;  // log(0.5): looks like our sync
    static constexpr double STATIC_W = 2.5;
    static constexpr double STATIC_MAX = -1.204;  // log(0.3): clearly not our sync (our LEDs: p5 -0.3 identified, -0.7 associated)
    bool track_ours(const Track &tr, TrackStatus st) const;   // done -> Seen without a position (keeps its views)
    static constexpr double DUP_PX = 20;      // a second track of the same LED this close: a duplicate spot
    void demote(int led);
    void track_pose(int fi, double t, bool hasS, const Mat3 &S, const Spot *spots, int n);
    void maybe_keyframe(int fi, double t, bool hasS, const Mat3 &S);
    void triangulate_dirty(int budget);
    bool triangulate_one(int led);
    void mark_dirty(int led);
    void note_done(int led, double t);
    void walk_bookkeeping(double t);
    TrackStatus track_status(const Track &tr) const;

    // ---- commands (engine.cpp)
    void on_command_done(double t, const std::string &cmd, const std::string &reply);
    void on_command_failed(const std::string &cmd);
    void set_lit(const std::vector<char> &bits, const std::vector<char> &hunt_bits, double t);
    void issue_commands(double now);

    // ---- worker (engine_worker.cpp)
    void task_timing(double now);
    void task_colour(double now);
    void task_bootstrap(double now);
    void task_local_ba(double now);
    void task_global_ba(double now, bool final_pass);
    void task_plan(double now);
    void update_tree_frame_locked();
    void compute_expected_locked();
    // The wire: consecutive ids in a column are at most one spacing apart. Mapped LEDs that sit far
    // from neighbours which agree with each other lose their position and observations.
    void strand_check_locked(bool final_pass);
    void drop_landmark_locked(int led, const char *why);
    void triangulate_blobs_locked(double now);
    void interpolate_remaining_locked();
    void finish_locked_parts();

    // ---- output (engine.cpp, export.cpp)
    Snapshot snapshot() const;
    std::string export_json() const;
    std::string status_line() const;
    void log(const char *fmt, ...) const __attribute__((format(printf, 2, 3)));
};

}  // namespace live
