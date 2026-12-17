// Bundle adjustment for the live map: Levenberg-Marquardt with Huber, cameras (6) + points (3)
// [+ focal and k1], the model and Jacobians of map3d/sfm.cpp. Unlike sfm.cpp's dense Schur
// complement over the points (fine for 400 LEDs, 180 MB for 1600), the points are eliminated and
// the reduced camera system is solved by block-Jacobi preconditioned conjugate gradients, so the
// memory and time grow with the number of observations only.
#pragma once
#include <vector>

#include "common.hpp"

namespace live {

struct BAProblem {
    Intrinsics K;
    bool refine_intrinsics = false;
    std::vector<Pose> cams;
    std::vector<char> cam_fixed;
    std::vector<Vec3> pts;
    std::vector<char> pt_fixed;
    struct Ob {
        int cam, pt;
        Vec2 xy;    // pixels
        float wt;   // weight (1 = normal)
    };
    std::vector<Ob> obs;
    double huber_px = 1.5;
    int max_iter = 20;
    double lambda0 = 1e-3;
    int max_cg = 150;
    double cg_tol = 1e-6;        // relative residual of the inner solve (inexact LM steps are fine)
    double stop_rel = 1e-6;      // stop when an accepted step lowers the cost by less than this
};

struct BAResult {
    std::vector<double> res;   // per observation, px
    double cost0 = 0, cost = 0;
    int iterations = 0, accepted = 0, cg_iters = 0;
};

void bundle_adjust(BAProblem &p, BAResult &out);

// Structure only: one point from its views (Gauss-Newton with Huber). Returns the final RMS px.
double refine_point(const Intrinsics &K, const std::vector<Pose> &cams, const std::vector<Vec2> &xy, Vec3 &X,
                    double huber_px = 2.0, int iters = 8);

}  // namespace live
