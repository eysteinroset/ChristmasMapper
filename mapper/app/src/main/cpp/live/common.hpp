// Shared types and small helpers of the live engine (internal, not part of the app contract).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "geom.hpp"
#include "live.hpp"
#include "rng.hpp"

namespace live {

using m3d::Mat3;
using m3d::Rng;
using m3d::Vec2;
using m3d::Vec3;

constexpr double PI = 3.14159265358979323846;
constexpr double DEG = PI / 180.0;
constexpr double INF = std::numeric_limits<double>::infinity();

inline int pmod(long long a, int p) {
    long long m = a % p;
    return int(m < 0 ? m + p : m);
}

inline long long floordiv(long long a, long long b) {
    long long q = a / b;
    return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q;
}

inline double clampd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

// Median / percentile of a copy (0 for an empty vector).
inline double median_of(std::vector<double> v) {
    if (v.empty()) return 0;
    size_t h = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + h, v.end());
    double hi = v[h];
    if (v.size() % 2) return hi;
    return (*std::max_element(v.begin(), v.begin() + h) + hi) / 2;
}

inline double percentile_of(std::vector<double> v, double q) {
    if (v.empty()) return 0;
    size_t k = size_t(clampd(q, 0, 1) * double(v.size() - 1) + 0.5);
    std::nth_element(v.begin(), v.begin() + k, v.end());
    return v[k];
}

inline double angle_deg(const Vec3 &a, const Vec3 &b) {
    double c = a.normalized().dot(b.normalized());
    return std::acos(clampd(c, -1, 1)) / DEG;
}

// Camera axes (x right, y down, z forward in the sensor image) in the Android device frame, for
// the back camera with sensor orientation 90 degrees (same as map3d.cpp).
inline Mat3 r_dev_cam() {
    Mat3 m;
    m << 0, -1, 0, -1, 0, 0, 0, 0, -1;
    return m;
}

// Pinhole + one radial term, principal point at the image centre (as map3d/sfm.cpp).
struct Intrinsics {
    double W = 1920, H = 1440, f = 1300, k1 = 0;

    // Camera coordinates -> pixels. False if behind the camera.
    bool project(const Vec3 &Y, Vec2 &px) const {
        if (Y.z() <= 1e-9) return false;
        double u = Y.x() / Y.z(), v = Y.y() / Y.z();
        double d = 1 + k1 * (u * u + v * v);
        px = Vec2(f * u * d + W / 2, f * v * d + H / 2);
        return true;
    }
    Vec2 distort(double u, double v) const {
        double d = 1 + k1 * (u * u + v * v);
        return Vec2(f * u * d + W / 2, f * v * d + H / 2);
    }
    // Pixels -> normalised (undistorted) coordinates.
    Vec2 normalized(double px, double py) const {
        double u0 = (px - W / 2) / f, v0 = (py - H / 2) / f, u = u0, v = v0;
        for (int i = 0; i < 3; i++) {
            double d = 1 + k1 * (u * u + v * v);
            u = u0 / d;
            v = v0 / d;
        }
        return Vec2(u, v);
    }
};

struct Pose {
    Mat3 R = Mat3::Identity();   // world (map) -> camera
    Vec3 t = Vec3::Zero();
    Vec3 centre() const { return -R.transpose() * t; }
    Vec3 to_cam(const Vec3 &X) const { return R * X + t; }
};

// Rotation matrix of a quaternion (w, x, y, z), normalised.
inline Mat3 quat_to_mat(double w, double x, double y, double z) {
    Eigen::Quaterniond q(w, x, y, z);
    if (q.norm() < 1e-9) return Mat3::Identity();
    return q.normalized().toRotationMatrix();
}

// Least-squares similarity (Umeyama): dst ~ s * R * src + t. False if degenerate.
inline bool umeyama(const std::vector<Vec3> &src, const std::vector<Vec3> &dst, double &s, Mat3 &R, Vec3 &t,
                    bool with_scale = true) {
    const size_t n = src.size();
    if (n < 3 || dst.size() != n) return false;
    Vec3 ms = Vec3::Zero(), md = Vec3::Zero();
    for (size_t i = 0; i < n; i++) { ms += src[i]; md += dst[i]; }
    ms /= double(n);
    md /= double(n);
    Mat3 C = Mat3::Zero();
    double vs = 0;
    for (size_t i = 0; i < n; i++) {
        Vec3 a = src[i] - ms, b = dst[i] - md;
        C += b * a.transpose();
        vs += a.squaredNorm();
    }
    C /= double(n);
    vs /= double(n);
    if (vs < 1e-18) return false;
    Eigen::JacobiSVD<Mat3> svd(C, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Mat3 S = Mat3::Identity();
    if (svd.matrixU().determinant() * svd.matrixV().determinant() < 0) S(2, 2) = -1;
    R = svd.matrixU() * S * svd.matrixV().transpose();
    s = with_scale ? (svd.singularValues().asDiagonal() * S).trace() / vs : 1.0;
    t = md - s * R * ms;
    return std::isfinite(s) && s > 0;
}

// Umeyama on the best-agreeing share of the points (a few points that moved a lot - a badly
// conditioned landmark in a bundle adjustment - must not drag the whole gauge): fit on all, then
// refit twice on the `keep` fraction with the smallest residuals.
inline bool umeyama_trimmed(const std::vector<Vec3> &src, const std::vector<Vec3> &dst, double &s, Mat3 &R, Vec3 &t,
                            double keep = 0.8) {
    if (!umeyama(src, dst, s, R, t)) return false;
    const size_t n = src.size();
    if (n < 10) return true;
    std::vector<Vec3> a, b;
    std::vector<std::pair<double, size_t>> e(n);
    for (int it = 0; it < 2; it++) {
        for (size_t i = 0; i < n; i++) e[i] = {(s * R * src[i] + t - dst[i]).squaredNorm(), i};
        size_t m = std::max<size_t>(3, size_t(keep * double(n)));
        std::nth_element(e.begin(), e.begin() + long(m) - 1, e.end());
        a.clear();
        b.clear();
        for (size_t k = 0; k < m; k++) {
            a.push_back(src[e[k].second]);
            b.push_back(dst[e[k].second]);
        }
        double s2;
        Mat3 R2;
        Vec3 t2;
        if (!umeyama(a, b, s2, R2, t2)) break;
        s = s2;
        R = R2;
        t = t2;
    }
    return true;
}

}  // namespace live
