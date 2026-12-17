// Two-view and camera-pose geometry for the 3D solver (what sfm.py gets from OpenCV).
#pragma once
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "rng.hpp"

namespace m3d {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

Mat3 skew(const Vec3 &v);
Mat3 exp_so3(const Vec3 &w);
Vec3 log_so3(const Mat3 &R);

// The up to 10 essential matrices through 5 correspondences (normalised coordinates;
// x2^T E x1 = 0). Stewenius' Groebner basis method.
std::vector<Mat3> five_point(const Vec2 *x1, const Vec2 *x2);

// cv2.findEssentialMat(x1, x2, I, RANSAC, prob, threshold): Sampson error, adaptive.
bool find_essential(const std::vector<Vec2> &x1, const std::vector<Vec2> &x2, double prob, double threshold,
                    Rng &rng, Mat3 &E, std::vector<char> &inliers);

// cv2.recoverPose: the (R, t) of the 4 decompositions with the most points in front of
// both cameras; mask = inliers & in front. Returns that count.
int recover_pose(const Mat3 &E, const std::vector<Vec2> &x1, const std::vector<Vec2> &x2, Mat3 &R, Vec3 &t,
                 std::vector<char> &mask);

// Linear (DLT) triangulation from two views P1 = [I | 0], P2 = [R | t]; homogeneous result.
Eigen::Vector4d triangulate2(const Mat3 &R, const Vec3 &t, const Vec2 &a, const Vec2 &b);

// Camera pose from 3D points and their normalised image positions, refined by
// Levenberg-Marquardt from (R, t). Returns false if it does not converge.
bool refine_pose(const std::vector<Vec3> &X, const std::vector<Vec2> &x, Mat3 &R, Vec3 &t, double huber = 0);

}  // namespace m3d
