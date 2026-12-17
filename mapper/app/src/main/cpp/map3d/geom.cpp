#include "geom.hpp"

#include <algorithm>
#include <cfloat>
#include <cmath>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

namespace m3d {

Mat3 skew(const Vec3 &v) {
    Mat3 m;
    m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
    return m;
}

Mat3 exp_so3(const Vec3 &w) {
    double th = w.norm();
    if (th < 1e-12) return Mat3::Identity() + skew(w);
    return Eigen::AngleAxisd(th, w / th).toRotationMatrix();
}

Vec3 log_so3(const Mat3 &R) {
    Eigen::AngleAxisd aa(R);
    return aa.axis() * aa.angle();
}

// OpenCV's RANSACUpdateNumIters.
int update_iters(double p, double ep, int model_points, int max_iters) {
    p = std::min(std::max(p, 0.0), 1.0);
    ep = std::min(std::max(ep, 0.0), 1.0);
    double num = std::max(1.0 - p, DBL_MIN);
    double denom = 1.0 - std::pow(1.0 - ep, model_points);
    if (denom < DBL_MIN) return 0;
    num = std::log(num);
    denom = std::log(denom);
    return denom >= 0 || -num >= max_iters * (-denom) ? max_iters : int(std::lround(num / denom));
}

// ---- five point

namespace {

// Polynomials in x, y, z of degree <= 3. The 10 cubic monomials come first: they are
// eliminated; the 10 others are the basis of the quotient ring.
using Poly = std::array<double, 20>;
const int EXP[20][3] = {{3, 0, 0}, {2, 1, 0}, {2, 0, 1}, {1, 2, 0}, {1, 1, 1}, {1, 0, 2}, {0, 3, 0},
                        {0, 2, 1}, {0, 1, 2}, {0, 0, 3}, {2, 0, 0}, {1, 1, 0}, {1, 0, 1}, {0, 2, 0},
                        {0, 1, 1}, {0, 0, 2}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, 0}};

struct MonoIndex {
    int idx[4][4][4];
    MonoIndex() {
        for (auto &a : idx)
            for (auto &b : a)
                for (int &c : b) c = -1;
        for (int i = 0; i < 20; i++) idx[EXP[i][0]][EXP[i][1]][EXP[i][2]] = i;
    }
};
const MonoIndex MI;

Poly mul(const Poly &p, const Poly &q) {
    Poly r{};
    for (int i = 0; i < 20; i++) {
        if (p[i] == 0) continue;
        for (int j = 0; j < 20; j++) {
            if (q[j] == 0) continue;
            int a = EXP[i][0] + EXP[j][0], b = EXP[i][1] + EXP[j][1], c = EXP[i][2] + EXP[j][2];
            if (a + b + c > 3) continue;   // never happens for the products below
            r[MI.idx[a][b][c]] += p[i] * q[j];
        }
    }
    return r;
}

Poly add(const Poly &p, const Poly &q, double s = 1) {
    Poly r;
    for (int i = 0; i < 20; i++) r[i] = p[i] + s * q[i];
    return r;
}

Poly scale(const Poly &p, double s) {
    Poly r;
    for (int i = 0; i < 20; i++) r[i] = p[i] * s;
    return r;
}

}  // namespace

std::vector<Mat3> five_point(const Vec2 *x1, const Vec2 *x2) {
    Eigen::Matrix<double, 9, 9> Q = Eigen::Matrix<double, 9, 9>::Zero();
    for (int i = 0; i < 5; i++) {
        Vec3 a(x1[i].x(), x1[i].y(), 1), b(x2[i].x(), x2[i].y(), 1);
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++) Q(i, 3 * r + c) = b[r] * a[c];
    }
    Eigen::JacobiSVD<Eigen::Matrix<double, 9, 9>> svd(Q, Eigen::ComputeFullV);
    const auto &V = svd.matrixV();
    // E = x X + y Y + z Z + W, from the null space.
    Poly e[3][3];
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) {
            Poly p{};
            p[16] = V(3 * r + c, 5);
            p[17] = V(3 * r + c, 6);
            p[18] = V(3 * r + c, 7);
            p[19] = V(3 * r + c, 8);
            e[r][c] = p;
        }
    Eigen::Matrix<double, 10, 20> A;
    Poly det = add(add(mul(e[0][0], add(mul(e[1][1], e[2][2]), mul(e[1][2], e[2][1]), -1)),
                       mul(e[0][1], add(mul(e[1][0], e[2][2]), mul(e[1][2], e[2][0]), -1)), -1),
                   mul(e[0][2], add(mul(e[1][0], e[2][1]), mul(e[1][1], e[2][0]), -1)));
    for (int k = 0; k < 20; k++) A(0, k) = det[k];
    Poly eet[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            Poly s{};
            for (int k = 0; k < 3; k++) s = add(s, mul(e[i][k], e[j][k]));
            eet[i][j] = s;
        }
    Poly tr = add(add(eet[0][0], eet[1][1]), eet[2][2]);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            Poly s{};
            for (int k = 0; k < 3; k++) s = add(s, mul(eet[i][k], e[k][j]));
            s = add(scale(s, 2), mul(tr, e[i][j]), -1);
            for (int k = 0; k < 20; k++) A(1 + 3 * i + j, k) = s[k];
        }
    Eigen::Matrix<double, 10, 10> C = A.leftCols<10>(), D = A.rightCols<10>();
    Eigen::FullPivLU<Eigen::Matrix<double, 10, 10>> lu(C);
    if (!lu.isInvertible()) return {};
    Eigen::Matrix<double, 10, 10> G = lu.solve(D);
    // Multiplication by x on the basis [x2 xy xz y2 yz z2 x y z 1].
    Eigen::Matrix<double, 10, 10> M = Eigen::Matrix<double, 10, 10>::Zero();
    for (int i = 0; i < 6; i++) M.row(i) = -G.row(i);
    M(6, 0) = 1;
    M(7, 1) = 1;
    M(8, 2) = 1;
    M(9, 6) = 1;
    Eigen::EigenSolver<Eigen::Matrix<double, 10, 10>> es(M);
    std::vector<Mat3> out;
    for (int i = 0; i < 10; i++) {
        auto lam = es.eigenvalues()[i];
        if (std::abs(lam.imag()) > 1e-8 * (1 + std::abs(lam.real()))) continue;
        Eigen::Matrix<double, 10, 1> v = es.eigenvectors().col(i).real();
        if (std::abs(v[9]) < 1e-12) continue;
        double x = v[6] / v[9], y = v[7] / v[9], z = v[8] / v[9];
        Mat3 E;
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                E(r, c) = x * V(3 * r + c, 5) + y * V(3 * r + c, 6) + z * V(3 * r + c, 7) + V(3 * r + c, 8);
        out.push_back(E / E.norm());
    }
    return out;
}

static inline double sampson2(const Mat3 &E, const Vec2 &a, const Vec2 &b) {
    Vec3 x1(a.x(), a.y(), 1), x2(b.x(), b.y(), 1);
    Vec3 Ex1 = E * x1, Etx2 = E.transpose() * x2;
    double d = x2.dot(Ex1);
    return d * d / (Ex1[0] * Ex1[0] + Ex1[1] * Ex1[1] + Etx2[0] * Etx2[0] + Etx2[1] * Etx2[1]);
}

bool find_essential(const std::vector<Vec2> &x1, const std::vector<Vec2> &x2, double prob, double threshold,
                    Rng &rng, Mat3 &E, std::vector<char> &inliers) {
    const int n = int(x1.size());
    if (n < 5) return false;
    const double th2 = threshold * threshold;
    int best = 0, niters = 1000;
    std::vector<char> cur(n);
    for (int it = 0; it < niters; it++) {
        int idx[5];
        for (int k = 0; k < 5; k++) {
            bool again;
            do {
                idx[k] = rng.below(n);
                again = false;
                for (int j = 0; j < k; j++) again |= idx[j] == idx[k];
            } while (again);
        }
        Vec2 a[5], b[5];
        for (int k = 0; k < 5; k++) { a[k] = x1[idx[k]]; b[k] = x2[idx[k]]; }
        for (const Mat3 &M : five_point(a, b)) {
            int cnt = 0;
            for (int i = 0; i < n; i++) cnt += cur[i] = sampson2(M, x1[i], x2[i]) <= th2;
            if (cnt > best) {
                best = cnt;
                E = M;
                inliers = cur;
                niters = update_iters(prob, double(n - best) / n, 5, niters);
            }
        }
    }
    return best >= 5;
}

Eigen::Vector4d triangulate2(const Mat3 &R, const Vec3 &t, const Vec2 &a, const Vec2 &b) {
    Eigen::Matrix4d A;
    A.row(0) << -1, 0, a.x(), 0;
    A.row(1) << 0, -1, a.y(), 0;
    Eigen::Matrix<double, 3, 4> P;
    P << R, t;
    A.row(2) = b.x() * P.row(2) - P.row(0);
    A.row(3) = b.y() * P.row(2) - P.row(1);
    Eigen::JacobiSVD<Eigen::Matrix4d> svd(A, Eigen::ComputeFullV);
    return svd.matrixV().col(3);
}

int recover_pose(const Mat3 &E, const std::vector<Vec2> &x1, const std::vector<Vec2> &x2, Mat3 &R, Vec3 &t,
                 std::vector<char> &mask) {
    Eigen::JacobiSVD<Mat3> svd(E, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Mat3 U = svd.matrixU(), V = svd.matrixV();
    if (U.determinant() < 0) U = -U;
    if (V.determinant() < 0) V = -V;
    Mat3 W;
    W << 0, 1, 0, -1, 0, 0, 0, 0, 1;
    Mat3 R1 = U * W * V.transpose(), R2 = U * W.transpose() * V.transpose();
    Vec3 tt = U.col(2);
    const Mat3 Rs[4] = {R1, R2, R1, R2};
    const Vec3 ts[4] = {tt, tt, -tt, -tt};
    const double dist = 50.0;
    int best = -1;
    const std::vector<char> in = mask;
    std::vector<char> m(x1.size());
    for (int s = 0; s < 4; s++) {
        int good = 0;
        for (size_t i = 0; i < x1.size(); i++) {
            m[i] = 0;
            if (!in[i]) continue;
            Eigen::Vector4d Q = triangulate2(Rs[s], ts[s], x1[i], x2[i]);
            if (!(Q[2] * Q[3] > 0)) continue;
            Vec3 X = Q.head<3>() / Q[3];
            if (!(X.z() < dist)) continue;
            Vec3 X2 = Rs[s] * X + ts[s];
            if (!(X2.z() > 0 && X2.z() < dist)) continue;
            m[i] = 1;
            good++;
        }
        if (good > best) {
            best = good;
            R = Rs[s];
            t = ts[s];
            mask = m;
        }
    }
    return best;
}

bool refine_pose(const std::vector<Vec3> &X, const std::vector<Vec2> &x, Mat3 &R, Vec3 &t, double huber) {
    const int n = int(X.size());
    auto cost = [&](const Mat3 &Rr, const Vec3 &tr) {
        double c = 0;
        for (int i = 0; i < n; i++) {
            Vec3 Y = Rr * X[i] + tr;
            if (Y.z() <= 1e-9) { c += 1e6; continue; }
            Vec2 r(Y.x() / Y.z() - x[i].x(), Y.y() / Y.z() - x[i].y());
            for (int k = 0; k < 2; k++) {
                double a = std::abs(r[k]);
                c += huber > 0 && a > huber ? 2 * huber * a - huber * huber : a * a;
            }
        }
        return c;
    };
    double c0 = cost(R, t), lambda = 1e-3;
    for (int it = 0; it < 50; it++) {
        Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
        for (int i = 0; i < n; i++) {
            Vec3 RX = R * X[i], Y = RX + t;
            if (Y.z() <= 1e-9) continue;
            double iz = 1 / Y.z();
            Vec2 r(Y.x() * iz - x[i].x(), Y.y() * iz - x[i].y());
            Eigen::Matrix<double, 2, 3> dp;
            dp << iz, 0, -Y.x() * iz * iz, 0, iz, -Y.y() * iz * iz;
            Eigen::Matrix<double, 2, 6> J;
            J.leftCols<3>() = -dp * skew(RX);
            J.rightCols<3>() = dp;
            for (int k = 0; k < 2; k++) {
                double a = std::abs(r[k]);
                double w = huber > 0 && a > huber ? huber / a : 1;
                H.noalias() += w * J.row(k).transpose() * J.row(k);
                g.noalias() += w * J.row(k).transpose() * r[k];
            }
        }
        bool accepted = false;
        while (!accepted && lambda < 1e10) {
            Eigen::Matrix<double, 6, 6> Hd = H;
            for (int k = 0; k < 6; k++) Hd(k, k) += lambda * std::max(H(k, k), 1e-12);
            Eigen::Matrix<double, 6, 1> d = Hd.ldlt().solve(-g);
            Mat3 R2 = exp_so3(d.head<3>()) * R;
            Vec3 t2 = t + d.tail<3>();
            double c1 = cost(R2, t2);
            if (c1 < c0) {
                accepted = true;
                R = R2;
                t = t2;
                lambda = std::max(lambda / 3, 1e-12);
                bool done = c0 - c1 < 1e-12 * (1 + c0) || d.norm() < 1e-12;
                c0 = c1;
                if (done) return true;
            } else {
                lambda *= 4;
            }
        }
        if (!accepted) return true;   // at a minimum
    }
    return true;
}

}  // namespace m3d
