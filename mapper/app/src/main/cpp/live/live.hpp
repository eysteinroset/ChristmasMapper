// live.hpp – the live 3D LED mapper engine. The contract between the engine (C++, built for the
// phone via JNI and for the PC via mapping/native) and the app. See docs/mapper-design.md.
//
// Threads: frame() is called on the camera thread (30 fps), gyro()/rotation() on the sensor
// thread, everything else from the UI thread. The engine owns one worker thread for bundle
// adjustment and the planner. All public methods are thread-safe; snapshot() copies.
// Time: seconds on ONE clock for everything (Android: SystemClock.elapsedRealtimeNanos() / 1e9,
// which is also the camera and sensor timestamp clock when SENSOR_INFO_TIMESTAMP_SOURCE is REALTIME).
#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace live {

constexpr int CODE_SYNC = 3;     // slots: all lit LEDs R, G, B
constexpr int CODE_DATA = 12;    // slots: the LED's Golay word
constexpr int CODE_PERIOD = CODE_SYNC + CODE_DATA;

struct Config {
    // ---- LEDs. ids are 1..n_leds, consecutive across chains (chain 1 = 1..chains[0], ...).
    int n_leds = 0;
    std::vector<int> chains;                       // LEDs per chain (curtain / strand)
    int column_len = 20;                           // LEDs per column inside a chain (20 for the curtains);
                                                   // 0 or 1 = a plain strand (neighbours are id ± 1 only)
    double led_spacing_m = 0.10;                   // distance between consecutive ids in a column; 0 = unknown
    std::vector<std::array<uint8_t, CODE_DATA>> codes;   // codes[id - 1][slot] in {0 R, 1 G, 2 B}
    std::vector<int> code_index;                   // codes[id - 1] == codebook[code_index[id - 1]];
                                                   // two LEDs with the same index are never lit together
    double code_hz = 10;                           // slots per second
    int max_lit = 600;                             // planner: LEDs lit at once (anchors + page)
    // ---- Camera (the detector's image; landscape sensor image, x right, y down).
    int width = 1920, height = 1440;
    double focal_px = 1300;                        // initial guess; refined by the global BA
    // ---- Walk: 0 = all the way around, 1 = half (180°, a wall behind the tree), 2 = quarter (90°)
    int walk_mode = 0;
    // ---- Hunt set (firmware "M<b64>;H<b64>"): hunt LEDs show no sync, data symbol word[abs % 12],
    // at their own level ("W<n>"). The planner lights them when the camera is close to a region of
    // unmapped LEDs.
    int hunt_level = 8;                            // "W" level for hunt LEDs (1..255)
    int max_hunt = 250;                            // hunt LEDs lit at once
};

// One detected spot, exactly as detector.cpp returns it (image pixels, chroma 128 = grey).
struct Spot {
    float x, y, r, cr, cb, peak;
};

// Colour model from the calibration: Gaussians in (cr, cb). grey = spots without chroma (noise,
// glow through the foliage); their evidence weight is 1 - p(grey | cr, cb).
struct ColourModel {
    struct Gauss {
        double mx = 128, my = 128, cxx = 25, cxy = 0, cyy = 25;
    };
    Gauss rgb[3];                                   // R, G, B
    Gauss grey;
    bool valid = false;
};

enum class LedStatus : uint8_t {
    Unknown = 0,    // never identified
    Seen = 1,       // identified in 2D (code decoded) but not in 3D yet (needs parallax)
    Mapped = 2,     // triangulated, tight thresholds
    Approx = 3,     // triangulated with loose thresholds (glow / partly hidden)
    Interp = 4,     // estimated at finish from its wire neighbours (never seen well enough); tier "estimated"
    Estimated = 4,  // the same value: "interp" is kept as an alias in the JSON
    Glimpse = 5,    // decoded from short glimpses only (few views / a short window), position not confirmed
};

struct LedState {
    LedStatus status = LedStatus::Unknown;
    float x = 0, y = 0, z = 0;    // tree frame: z up, x/y centred on the trunk, z = 0 at the lowest LED;
                                  // metres when the scale is known (Snapshot::scale_known), else arbitrary
    float sigma = 0;              // position uncertainty, same units; 0 = unknown
    uint16_t views = 0;           // keyframes that see it
    bool lit = false;             // in the current lit set
    bool hunt = false;            // in the current hunt set (lit at the hunt level, no sync)
};

enum class TrackStatus : uint8_t {
    New = 0,         // just appeared / no evidence yet
    Decoding = 1,    // collecting colour evidence
    Identified = 2,  // code decoded, LED not in 3D yet
    Mapped = 3,      // associated with a mapped LED (by projection or by code)
    Merged = 4,      // long track, good sync, no decode: two LEDs in one blob
    Noise = 5,       // grey / no chroma
    Static = 6,      // a light that does not blink like our LEDs (sky, horizon, lamps, reflections): no ring
};

struct TrackState {
    float x, y, r;           // image pixels
    TrackStatus status;
    int led;                 // 0 = unknown
    bool ours = false;       // draw a ring: identified / associated, or it already blinks like our code
};

// A region of unmapped LEDs, from the wire neighbours that are mapped (tree frame, same units as
// LedState). Shown as "expected here" haze; the planner hunts in them.
struct Region {
    float x = 0, y = 0, z = 0;    // centre
    float radius = 0;             // reach (the wire allows the LEDs anywhere inside)
    int count = 0;                // unmapped LEDs it stands for
    uint8_t state = 0;            // 0 never decoded, 1 some glimpsed/seen, 2 being hunted now
};

// Where the advisor wants the user (after the laps): the biggest region of missing LEDs.
struct HuntTarget {
    bool active = false;
    float x = 0, y = 0, z = 0, radius = 0;     // the region (tree frame)
    int n_leds = 0;                            // missing LEDs in it
    float view[3] = {0, 0, 0};                 // suggested camera position (tree frame)
    float look[3] = {0, 0, 1};                 // suggested viewing direction (unit, tree frame)
};

enum class Phase : uint8_t {
    Idle = 0,        // before start()
    Bootstrap = 1,   // decoding, no 3D yet
    Mapping = 2,     // the main walk
    Stubborn = 3,    // the last ones
    Finished = 4,
};

// Voice prompts. The comment is what the clip says (res/raw/v_<lowercase name>.*).
enum class Phrase : uint8_t {
    None = 0,
    PointAtTree,     // "Point the camera at the tree and hold it still."
    Calibrating,     // "Calibrating."
    Ready,           // "Ready!"
    WalkLeft,        // "Walk slowly around the tree, to the left."
    KeepGoing,       // "Keep walking."
    Slower,          // "A little slower."
    PointAtLights,   // "Point the camera at the lights."
    HoldStill,       // "Hold the phone still for a moment."
    Closer,          // "Move a little closer."
    Further,         // "Move a little further away."
    FilmTop,         // "Film the top of the tree."
    FilmBottom,      // "Film the bottom of the tree."
    TurnBack,        // "Turn around and walk back."
    OtherSide,       // "Walk around to the other side."
    StayHere,        // "Stay here and film slowly up and down."
    Half,            // "Halfway!"
    AlmostDone,      // "Almost done. Just a few left."
    Done,            // "Done! All the lights are mapped."
    DoneMissing,     // "Done. Some lights were placed approximately."
    NoContact,       // "Can't reach the lights."
    Great,           // "Great!"
    LostMap,         // "I lost track. Point at the tree again."
    HuntHere,        // "Some lights are hiding here. Move closer and film into the tree."
    FilmFromBelow,   // "Film up into the tree from below."
    FilmFromAbove,   // "Film down into the tree from above."
    FoundSome,       // "Found some new ones!"
    COUNT
};

struct Snapshot {
    Phase phase = Phase::Idle;
    int total = 0, mapped = 0, approx = 0, interp = 0, seen = 0, merged = 0, lit = 0, tracks = 0;
    int glimpse = 0;                       // LEDs with status Glimpse
    int hunt_lit = 0;                      // LEDs in the hunt set right now (LedState::hunt)
    // Pose of the current frame: x_cam = R * X_tree + t (tree frame -> camera; camera x right, y down,
    // z forward in the sensor image). Row-major R.
    bool pose_valid = false;
    double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double t[3] = {0, 0, 0};
    double focal_px = 0, k1 = 0;           // current intrinsics
    bool scale_known = false;              // tree frame is in metres
    float tree_height = 0, tree_radius = 0;   // extent of the mapped LEDs (tree frame units)
    float azimuth_covered_deg = 0;         // of the walk around the tree axis
    float azimuth_now_deg = 0;             // where the camera is now (0..360), valid if pose_valid
    std::vector<LedState> leds;            // index = id - 1
    std::vector<TrackState> tracks2d;      // for the camera overlay
    std::vector<std::array<float, 3>> trail;       // camera positions (tree frame), oldest first, <= 600
    std::vector<std::array<float, 3>> expected;    // expected positions of unmapped LEDs (stubborn phase)
    std::vector<int> expected_led;                 // parallel to expected: LED id, 0 = an unmapped blob
    std::vector<uint8_t> expected_state;           // parallel: 0 never decoded, 1 seen (decoded, no 3D yet), 2 blob
    std::vector<Region> regions;           // unmapped LEDs grouped by where they must be (all phases)
    HuntTarget hunt;                       // the advisor's goal (stubborn/hunt phase), inactive otherwise
    // Camera state (valid with pose_valid): distance to the nearest mapped LED surface and to the tree
    // axis (tree units, metres when scale_known), pitch of the optical axis (+ = looking up), close = the
    // planner works locally (local anchors + hunt set); dead_reckoned = pose carried by the gyro.
    float cam_distance = 0, cam_axis_distance = 0, cam_pitch_deg = 0;
    bool close = false, dead_reckoned = false;
    float fps = 0, ms_per_frame = 0;       // engine timing
    std::string status;                    // one line of human-readable state (debug overlay)
};

class Engine {
public:
    explicit Engine(const Config &cfg);
    ~Engine();
    Engine(const Engine &) = delete;
    Engine &operator=(const Engine &) = delete;

    void set_colour_model(const ColourModel &m);

    // ---- inputs
    void frame(double t, double exposure_s, const Spot *spots, int n);     // camera thread
    void gyro(double t, float wx, float wy, float wz);                     // rad/s, device axes
    void rotation(double t, float qw, float qx, float qy, float qz);       // device -> world (game rotation vector)
    // The app reports every command it sent when the reply arrived (t = reply time). The engine uses
    // this for the lit set ("M..."), the code start ("K10") and the level ("V").
    void command_done(double t, const std::string &cmd, const std::string &reply);
    void command_failed(const std::string &cmd);                           // no reply after retries

    void start();     // after calibration: Idle -> Bootstrap; the planner issues the first commands
    void finish();    // global BA + interpolation; Phase::Finished. Blocking (a few seconds).

    // ---- outputs
    Snapshot snapshot() const;
    std::vector<std::string> take_commands();   // for the ESP32, in order; send each, then command_done()
    std::vector<Phrase> take_phrases();         // voice prompts, in order
    std::string export_json() const;           // map3d.json format + "status", "sigma", "scale_m"

    struct Impl;

private:
    std::unique_ptr<Impl> impl_;
};

// ---- helpers shared by the engine, the app and the PC tools (header-only, litmask.hpp)
// Lit-set commands: "M<b64>" (clears the hunt set) or "M<b64>;H<b64>" (both atomically; lit = M ∪ H,
// an LED in H is a hunt LED). "W<n>" = hunt level. The engine issues them via take_commands() and
// expects the same string back in command_done().
// Bitmask of lit LEDs <-> the "M" command: byte (id - 1) / 8, bit (id - 1) % 8 set = lit; standard
// base64 with '=' padding. The firmware decodes the same format.
std::string encode_lit(const std::vector<uint8_t> &lit_bits);       // bytes -> "M" + base64
bool decode_lit(const std::string &cmd, std::vector<uint8_t> &lit_bits);

// The codes per LED come from tools/gen_codes.py (the app asset codeplan.json):
// {"n_leds", "data_len": 12, "codes": ["RGBRGB...", ...] (codes[id-1]), "code_index": [...],
//  "chains": [400, 400, 400, 400], "column_len": 20}. The engine never generates codes itself.

}  // namespace live
