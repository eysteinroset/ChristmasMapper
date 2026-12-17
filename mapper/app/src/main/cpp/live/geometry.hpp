// Geometry of the live map: triangulation of one LED from its keyframe views, camera pose from
// 2D-3D correspondences, and the two-view start (five-point) of the bootstrap.
#pragma once
#include <vector>

#include "common.hpp"

namespace live {

// ---- triangulation
constexpr double TIGHT_PX = 4.0, LOOSE_PX = 8.0;
constexpr double TIGHT_DEG = 2.0, LOOSE_DEG = 1.5;

struct TriOut {
    Vec3 X = Vec3::Zero();
    LedStatus status = LedStatus::Unknown;   // Mapped / Approx, or Seen (a position, not trusted yet)
    float sigma = 0;           // map units
    float med_err = 0;         // px, inliers
    float angle = 0;           // widest angle between two viewing rays, degrees
    float spread = 0;          // same, for the anchors' "view spread"
    int inliers = 0;
    std::vector<char> inlier;  // per view
};

bool dlt_point(const std::vector<Pose> &cams, const std::vector<Vec2> &xn, Vec3 &X);

// views: camera poses and pixel positions. eased: the stubborn phase's thresholds.
bool triangulate_led(const Intrinsics &K, const std::vector<Pose> &cams, const std::vector<Vec2> &xy, bool eased,
                     TriOut &out);

// ---- pose
struct PoseCorr {
    Vec3 X;
    Vec2 xy;       // pixels
    Vec2 xn;       // normalised
    int led, track;
    bool by_code;  // from a decoded track (independent of the prediction)
};

struct PoseOut {
    Pose pose;
    int inliers = 0;
    double med_err = 0;   // px
    std::vector<char> inlier;
    bool ransac = false;
};

bool estimate_pose(const Intrinsics &K, const std::vector<PoseCorr> &corr, const Pose *pred,
                   const std::vector<Mat3> &seeds, Rng &rng, PoseOut &out, int min_inliers = 6);

// ---- two-view start
struct BootTrack {
    int led;
    std::vector<std::pair<int, Vec2>> obs;   // (frame, pixels), frames increasing
};

struct BootOut {
    int fa = -1, fb = -1;      // frames: fa = earlier (identity pose), fb = later
    Pose pa, pb;
    std::vector<int> leds;
    std::vector<Vec3> X;
    double parallax = 0;       // median, degrees
    int inliers = 0;
};

bool two_view_init(const Intrinsics &K, const std::vector<BootTrack> &tracks, int f_now, const std::vector<int> &f_back,
                   Rng &rng, BootOut &out, int min_common = 30, double min_parallax = 4.0);

}  // namespace live
