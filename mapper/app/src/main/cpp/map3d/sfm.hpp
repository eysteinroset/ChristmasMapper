// Incremental structure from motion with known IDs (port of mapping/sfm.py).
#pragma once
#include <functional>
#include <string>
#include <vector>

#include "geom.hpp"

namespace m3d {

struct Cam {
    std::string key;
    int round = 0, frame = 0;
    std::vector<int> led;        // observed LEDs, sorted
    std::vector<Vec2> xy;        // pixel positions, same order
    bool reg = false;
    Mat3 R = Mat3::Identity();   // world -> camera
    Vec3 t = Vec3::Zero();
    bool hasS = false;
    Mat3 S;                      // camera -> gravity world, from the phone's orientation sensor
};

class Problem {
public:
    double W, H, f, k1 = 0;
    std::vector<Cam> cams;
    std::vector<char> has;       // per LED id: triangulated?
    std::vector<Vec3> pts;
    std::function<void(const std::string &)> log = [](const std::string &) {};

    Problem(double W, double H, double focal, int n_leds);
    std::vector<double> solve();     // throws std::runtime_error; returns final residuals (px)

    Vec2 project(const Cam &c, const Vec3 &X, double *z = nullptr) const;
    Vec2 normalized(const Vec2 &xy) const;

private:
    Rng rng{7};
    std::vector<std::vector<int>> views;   // per LED: registered cameras that see it

    void init_pair(const std::vector<int> &keys);
    bool register_cam(int k);
    void add_views(int k);
    void rebuild_views();
    int triangulate_new();
    bool dlt(int led, const std::vector<int> &ks, Vec3 &X) const;
    struct BA {
        std::vector<double> res;            // per observation, px
        std::vector<std::pair<int, int>> where;   // (camera, index in camera)
    };
    BA bundle(bool refine_intrinsics, int max_iter, bool verbose = false);
    int drop_outliers();
};

}  // namespace m3d
