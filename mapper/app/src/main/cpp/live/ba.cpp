#include "ba.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Dense>

namespace live {

namespace {

using M6 = Eigen::Matrix<double, 6, 6>;
using V6 = Eigen::Matrix<double, 6, 1>;
using M63 = Eigen::Matrix<double, 6, 3>;
using M62 = Eigen::Matrix<double, 6, 2>;
using M32 = Eigen::Matrix<double, 3, 2>;
using M2 = Eigen::Matrix2d;

inline double rho(double a, double d) { return a <= d ? a * a : 2 * d * a - d * d; }

inline bool resid(const Intrinsics &K, double F, double K1, const Pose &c, const Vec3 &X, const Vec2 &xy, Vec2 &r) {
    Vec3 Y = c.R * X + c.t;
    if (Y.z() <= 1e-6) return false;
    double u = Y.x() / Y.z(), v = Y.y() / Y.z();
    double d = 1 + K1 * (u * u + v * v);
    r = Vec2(F * u * d + K.W / 2 - xy.x(), F * v * d + K.H / 2 - xy.y());
    return true;
}

template <class M>
M inv_spd(const M &A) {
    Eigen::LDLT<M> ldlt(A);
    M I = M::Identity();
    M out = ldlt.solve(I);
    if (!out.allFinite()) out = A.completeOrthogonalDecomposition().pseudoInverse();
    return out;
}

}  // namespace

void bundle_adjust(BAProblem &p, BAResult &out) {
    const int NC = int(p.cams.size()), NP = int(p.pts.size()), NO = int(p.obs.size());
    out = BAResult();
    std::vector<int> cvar(NC, -1), pvar(NP, -1);
    int nc = 0, np = 0;
    for (int c = 0; c < NC; c++)
        if (!(c < int(p.cam_fixed.size()) && p.cam_fixed[c])) cvar[c] = nc++;
    for (int q = 0; q < NP; q++)
        if (!(q < int(p.pt_fixed.size()) && p.pt_fixed[q])) pvar[q] = np++;
    const bool ri = p.refine_intrinsics;
    std::vector<std::vector<int>> cobs(nc), pobs(np);
    for (int o = 0; o < NO; o++) {
        const auto &ob = p.obs[o];
        if (cvar[ob.cam] >= 0) cobs[cvar[ob.cam]].push_back(o);
        if (pvar[ob.pt] >= 0) pobs[pvar[ob.pt]].push_back(o);
    }
    const double hub = p.huber_px;
    double F = p.K.f, K1 = p.K.k1;

    auto total = [&](const std::vector<Pose> &C, const std::vector<Vec3> &P, double Fv, double Kv) {
        double s = 0;
        Vec2 r;
        for (const auto &ob : p.obs) {
            if (!resid(p.K, Fv, Kv, C[ob.cam], P[ob.pt], ob.xy, r)) { s += ob.wt * 1e6; continue; }
            s += ob.wt * rho(r.norm(), hub);
        }
        return 0.5 * s;
    };

    std::vector<M6> U(nc);
    std::vector<V6> gc(nc);
    std::vector<M62> Yc(nc);
    std::vector<Mat3> V(np);
    std::vector<Vec3> gp(np);
    std::vector<M32> Zp(np);
    std::vector<M63> Wo(NO);
    std::vector<char> wvalid(NO, 0);
    M2 Kii;
    Eigen::Vector2d gi;
    // Solver scratch.
    std::vector<Mat3> Vinv(np);
    std::vector<M6> Ud(nc), Mc(nc);
    M2 Kd, Mi;
    const int nx = 6 * nc + (ri ? 2 : 0);
    Eigen::VectorXd bx(nx), x(nx), r(nx), z(nx), d(nx), q(nx);
    std::vector<Vec3> tmp(np);

    // S v (reduced camera system) into outv.
    auto Smul = [&](const Eigen::VectorXd &v, Eigen::VectorXd &outv) {
        for (int pi = 0; pi < np; pi++) {
            Vec3 s = Vec3::Zero();
            for (int o : pobs[pi]) {
                int ci = cvar[p.obs[o].cam];
                if (ci >= 0 && wvalid[o]) s.noalias() += Wo[o].transpose() * v.segment<6>(6 * ci);
            }
            if (ri) s.noalias() += Zp[pi] * v.tail<2>();
            tmp[pi] = Vinv[pi] * s;
        }
        for (int ci = 0; ci < nc; ci++) {
            V6 s = Ud[ci] * v.segment<6>(6 * ci);
            if (ri) s.noalias() += Yc[ci] * v.tail<2>();
            for (int o : cobs[ci]) {
                int pi = pvar[p.obs[o].pt];
                if (pi >= 0 && wvalid[o]) s.noalias() -= Wo[o] * tmp[pi];
            }
            outv.segment<6>(6 * ci) = s;
        }
        if (ri) {
            Eigen::Vector2d s = Kd * v.tail<2>();
            for (int ci = 0; ci < nc; ci++) s.noalias() += Yc[ci].transpose() * v.segment<6>(6 * ci);
            for (int pi = 0; pi < np; pi++) s.noalias() -= Zp[pi].transpose() * tmp[pi];
            outv.tail<2>() = s;
        }
    };
    auto precond = [&](const Eigen::VectorXd &v, Eigen::VectorXd &outv) {
        for (int ci = 0; ci < nc; ci++) outv.segment<6>(6 * ci) = Mc[ci] * v.segment<6>(6 * ci);
        if (ri) outv.tail<2>() = Mi * v.tail<2>();
    };

    double cost = total(p.cams, p.pts, F, K1), lambda = p.lambda0;
    out.cost0 = cost;
    bool built = false;
    std::vector<Pose> C2(NC);
    std::vector<Vec3> P2(NP);
    for (int it = 0; it < p.max_iter; it++) {
        out.iterations++;
        if (!built) {
            for (auto &u : U) u.setZero();
            for (auto &g : gc) g.setZero();
            for (auto &y : Yc) y.setZero();
            for (auto &v : V) v.setZero();
            for (auto &g : gp) g.setZero();
            for (auto &zz : Zp) zz.setZero();
            Kii.setZero();
            gi.setZero();
            for (int o = 0; o < NO; o++) {
                const auto &ob = p.obs[o];
                wvalid[o] = 0;
                const Pose &cam = p.cams[ob.cam];
                Vec3 RX = cam.R * p.pts[ob.pt], Y = RX + cam.t;
                if (Y.z() <= 1e-6) continue;
                double iz = 1 / Y.z(), u = Y.x() * iz, v = Y.y() * iz, r2 = u * u + v * v, dd = 1 + K1 * r2;
                Vec2 res(F * u * dd + p.K.W / 2 - ob.xy.x(), F * v * dd + p.K.H / 2 - ob.xy.y());
                M2 Duv;
                Duv << F * (dd + 2 * K1 * u * u), F * 2 * K1 * u * v, F * 2 * K1 * u * v, F * (dd + 2 * K1 * v * v);
                Eigen::Matrix<double, 2, 3> dz;
                dz << iz, 0, -u * iz, 0, iz, -v * iz;
                Eigen::Matrix<double, 2, 3> dX = Duv * dz;
                double a = res.norm();
                double w = ob.wt * (a <= hub ? 1.0 : hub / a);
                const int ci = cvar[ob.cam], pi = pvar[ob.pt];
                Eigen::Matrix<double, 2, 6> Jc;
                Eigen::Matrix<double, 2, 3> Jp;
                if (ci >= 0) {
                    Jc.leftCols<3>() = -dX * m3d::skew(RX);
                    Jc.rightCols<3>() = dX;
                    U[ci].noalias() += w * Jc.transpose() * Jc;
                    gc[ci].noalias() += w * Jc.transpose() * res;
                }
                if (pi >= 0) {
                    Jp = dX * cam.R;
                    V[pi].noalias() += w * Jp.transpose() * Jp;
                    gp[pi].noalias() += w * Jp.transpose() * res;
                }
                if (ci >= 0 && pi >= 0) {
                    Wo[o].noalias() = w * Jc.transpose() * Jp;
                    wvalid[o] = 1;
                }
                if (ri) {
                    M2 Ji;
                    Ji << u * dd, F * u * r2, v * dd, F * v * r2;
                    Kii.noalias() += w * Ji.transpose() * Ji;
                    gi.noalias() += w * Ji.transpose() * res;
                    if (ci >= 0) Yc[ci].noalias() += w * Jc.transpose() * Ji;
                    if (pi >= 0) Zp[pi].noalias() += w * Jp.transpose() * Ji;
                }
            }
            built = true;
        }
        // Damped blocks.
        for (int pi = 0; pi < np; pi++) {
            Mat3 v = V[pi];
            for (int k = 0; k < 3; k++) v(k, k) += lambda * std::max(v(k, k), 1e-9) + 1e-12;
            Vinv[pi] = inv_spd(v);
        }
        for (int ci = 0; ci < nc; ci++) {
            Ud[ci] = U[ci];
            for (int k = 0; k < 6; k++) Ud[ci](k, k) += lambda * std::max(U[ci](k, k), 1e-9) + 1e-12;
        }
        if (ri) {
            Kd = Kii;
            for (int k = 0; k < 2; k++) Kd(k, k) += lambda * std::max(Kii(k, k), 1e-9) + 1e-12;
        }
        // Reduced right-hand side and the block-Jacobi preconditioner.
        for (int pi = 0; pi < np; pi++) tmp[pi] = Vinv[pi] * gp[pi];
        for (int ci = 0; ci < nc; ci++) {
            V6 b = -gc[ci];
            M6 m = Ud[ci];
            for (int o : cobs[ci]) {
                int pi = pvar[p.obs[o].pt];
                if (pi < 0 || !wvalid[o]) continue;
                b.noalias() += Wo[o] * tmp[pi];
                m.noalias() -= Wo[o] * Vinv[pi] * Wo[o].transpose();
            }
            bx.segment<6>(6 * ci) = b;
            Mc[ci] = inv_spd(m);
        }
        if (ri) {
            Eigen::Vector2d b = -gi;
            M2 m = Kd;
            for (int pi = 0; pi < np; pi++) {
                b.noalias() += Zp[pi].transpose() * tmp[pi];
                m.noalias() -= Zp[pi].transpose() * Vinv[pi] * Zp[pi];
            }
            bx.tail<2>() = b;
            Mi = inv_spd(m);
        }
        // PCG on S dx = bx.
        x.setZero();
        if (nx > 0) {
            r = bx;
            precond(r, z);
            d = z;
            double rz = r.dot(z), bn = bx.norm();
            for (int k = 0; k < p.max_cg && bn > 0; k++) {
                Smul(d, q);
                double dq = d.dot(q);
                if (!(dq > 0)) break;
                double alpha = rz / dq;
                x.noalias() += alpha * d;
                r.noalias() -= alpha * q;
                out.cg_iters++;
                if (r.norm() < p.cg_tol * bn) break;
                precond(r, z);
                double rz2 = r.dot(z);
                d = z + (rz2 / rz) * d;
                rz = rz2;
            }
        }
        // Back-substitution for the points, then the candidate state.
        double F2 = F, K2 = K1;
        if (ri) {
            F2 += x[6 * nc];
            K2 += x[6 * nc + 1];
        }
        for (int c = 0; c < NC; c++) {
            C2[c] = p.cams[c];
            int ci = cvar[c];
            if (ci < 0) continue;
            V6 dc = x.segment<6>(6 * ci);
            C2[c].R = m3d::exp_so3(dc.head<3>()) * p.cams[c].R;
            C2[c].t = p.cams[c].t + dc.tail<3>();
        }
        for (int qn = 0; qn < NP; qn++) {
            P2[qn] = p.pts[qn];
            int pi = pvar[qn];
            if (pi < 0) continue;
            Vec3 s = -gp[pi];
            for (int o : pobs[pi]) {
                int ci = cvar[p.obs[o].cam];
                if (ci >= 0 && wvalid[o]) s.noalias() -= Wo[o].transpose() * x.segment<6>(6 * ci);
            }
            if (ri) s.noalias() -= Zp[pi] * x.tail<2>();
            P2[qn] += Vinv[pi] * s;
        }
        double c2 = total(C2, P2, F2, K2);
        if (std::isfinite(c2) && c2 < cost) {
            bool done = cost - c2 < p.stop_rel * cost;
            p.cams.swap(C2);
            p.pts.swap(P2);
            F = F2;
            K1 = K2;
            cost = c2;
            lambda = std::max(lambda / 3, 1e-9);
            built = false;
            out.accepted++;
            if (done) break;
        } else {
            lambda *= 4;
            if (lambda > 1e10) break;
        }
    }
    if (ri) {
        p.K.f = F;
        p.K.k1 = K1;
    }
    out.cost = cost;
    out.res.resize(NO);
    for (int o = 0; o < NO; o++) {
        Vec2 rr;
        const auto &ob = p.obs[o];
        out.res[o] = resid(p.K, F, K1, p.cams[ob.cam], p.pts[ob.pt], ob.xy, rr) ? rr.norm() : 1e9;
    }
}

double refine_point(const Intrinsics &K, const std::vector<Pose> &cams, const std::vector<Vec2> &xy, Vec3 &X,
                    double huber_px, int iters) {
    const int n = int(cams.size());
    auto cost = [&](const Vec3 &P) {
        double s = 0;
        Vec2 r;
        for (int i = 0; i < n; i++) {
            if (!resid(K, K.f, K.k1, cams[i], P, xy[i], r)) { s += 1e6; continue; }
            s += rho(r.norm(), huber_px);
        }
        return s;
    };
    double c0 = cost(X), lambda = 1e-4;
    for (int it = 0; it < iters; it++) {
        Mat3 H = Mat3::Zero();
        Vec3 g = Vec3::Zero();
        for (int i = 0; i < n; i++) {
            const Pose &c = cams[i];
            Vec3 Y = c.R * X + c.t;
            if (Y.z() <= 1e-6) continue;
            double iz = 1 / Y.z(), u = Y.x() * iz, v = Y.y() * iz, r2 = u * u + v * v, dd = 1 + K.k1 * r2;
            Vec2 res(K.f * u * dd + K.W / 2 - xy[i].x(), K.f * v * dd + K.H / 2 - xy[i].y());
            M2 Duv;
            Duv << K.f * (dd + 2 * K.k1 * u * u), K.f * 2 * K.k1 * u * v, K.f * 2 * K.k1 * u * v,
                K.f * (dd + 2 * K.k1 * v * v);
            Eigen::Matrix<double, 2, 3> dz;
            dz << iz, 0, -u * iz, 0, iz, -v * iz;
            Eigen::Matrix<double, 2, 3> J = Duv * dz * c.R;
            double a = res.norm(), w = a <= huber_px ? 1.0 : huber_px / a;
            H.noalias() += w * J.transpose() * J;
            g.noalias() += w * J.transpose() * res;
        }
        bool acc = false;
        for (int k = 0; k < 6 && !acc; k++) {
            Mat3 Hd = H;
            for (int j = 0; j < 3; j++) Hd(j, j) += lambda * std::max(H(j, j), 1e-12);
            Vec3 dx = Hd.ldlt().solve(-g);
            if (!dx.allFinite()) break;
            double c1 = cost(X + dx);
            if (c1 < c0) {
                X += dx;
                acc = true;
                bool done = c0 - c1 < 1e-9 * (1 + c0);
                c0 = c1;
                lambda = std::max(lambda / 3, 1e-9);
                if (done) it = iters;
            } else {
                lambda *= 8;
            }
        }
        if (!acc) break;
    }
    double s = 0;
    int m = 0;
    Vec2 r;
    for (int i = 0; i < n; i++)
        if (resid(K, K.f, K.k1, cams[i], X, xy[i], r)) { s += r.squaredNorm(); m++; }
    return m ? std::sqrt(s / m) : 1e9;
}

}  // namespace live
