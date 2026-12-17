// Port of mapping/sfm.py. Same steps and thresholds. Differences, none of which make the
// result worse: PnP starts from the poses of cameras that see the same LEDs (and the
// phone's own rotation sensor) instead of EPnP samples, and bundle adjustment is a
// Levenberg-Marquardt with an exact Schur-complement solve (cameras eliminated) instead
// of scipy's trust-region with an iterative solver, so it converges in fewer steps.
#include "sfm.hpp"

#include "pool.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <numeric>
#include <stdexcept>

#include <Eigen/Cholesky>
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

namespace m3d {

namespace {
constexpr double REPROJ_PX = 4.0;
constexpr int MIN_PNP = 12;
constexpr double MIN_TRI_DEG = 2.0;
constexpr double HUBER_PX = 1.5;
constexpr double PI = 3.14159265358979323846;

std::string fmt(const char *f, ...) __attribute__((format(printf, 1, 2)));
std::string fmt(const char *f, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, f);
    vsnprintf(buf, sizeof buf, f, ap);
    va_end(ap);
    return buf;
}

// Runs f(i) for i in [0, n) on all cores, in chunks.
template <class F>
void parallel_for(int n, int chunk, F f) {
    Pool::get().run((n + chunk - 1) / chunk, [&](int c) {
        for (int i = c * chunk; i < std::min(n, (c + 1) * chunk); i++) f(i);
    });
}

// In-place Cholesky A = L L^T (lower triangle), blocked and right-looking, with the panel
// solves and the trailing updates spread over the cores. False if A is not positive definite.
bool cholesky(Eigen::MatrixXd &A) {
    const int n = int(A.rows());
    if (n < 256) {
        Eigen::LLT<Eigen::Ref<Eigen::MatrixXd>, Eigen::Lower> llt(A);
        return llt.info() == Eigen::Success;
    }
    const int B = 64;
    for (int k0 = 0; k0 < n; k0 += B) {
        const int nk = std::min(B, n - k0), k1 = k0 + nk, rest = n - k1;
        auto Akk = A.block(k0, k0, nk, nk);
        Eigen::LLT<Eigen::Ref<Eigen::MatrixXd>, Eigen::Lower> llt(Akk);
        if (llt.info() != Eigen::Success) return false;
        if (rest == 0) break;
        // Panel: A[k1:, k] = A[k1:, k] L_kk^-T, in row chunks.
        const int R = 64;
        Pool::get().run((rest + R - 1) / R, [&](int c) {
            int r0 = k1 + c * R, nr = std::min(R, n - r0);
            auto P = A.block(r0, k0, nr, nk);
            Akk.triangularView<Eigen::Lower>().transpose().solveInPlace<Eigen::OnTheRight>(P);
        });
        // Trailing update of the lower triangle, one block column per task.
        const int nb = (rest + B - 1) / B;
        Pool::get().run(nb, [&](int c) {
            int j0 = k1 + c * B, nj = std::min(B, n - j0);
            A.block(j0, j0, n - j0, nj).noalias() -=
                A.block(j0, k0, n - j0, nk) * A.block(j0, k0, nj, nk).transpose();
        });
    }
    return true;
}

double median(std::vector<double> v) {
    if (v.empty()) return 0;
    size_t h = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + h, v.end());
    double hi = v[h];
    if (v.size() % 2) return hi;
    return (*std::max_element(v.begin(), v.begin() + h) + hi) / 2;
}
}  // namespace

Problem::Problem(double W, double H, double focal, int n_leds)
    : W(W), H(H), f(focal), has(n_leds + 1, 0), pts(n_leds + 1, Vec3::Zero()), views(n_leds + 1) {}

Vec2 Problem::project(const Cam &c, const Vec3 &X, double *z) const {
    Vec3 Y = c.R * X + c.t;
    if (z) *z = Y.z();
    double u = Y.x() / Y.z(), v = Y.y() / Y.z();
    double d = 1 + k1 * (u * u + v * v);
    return Vec2(f * u * d + W / 2, f * v * d + H / 2);
}

Vec2 Problem::normalized(const Vec2 &xy) const {
    double u = (xy.x() - W / 2) / f, v = (xy.y() - H / 2) / f;
    for (int i = 0; i < 3; i++) {
        double d = 1 + k1 * (u * u + v * v);
        u = (xy.x() - W / 2) / f / d;
        v = (xy.y() - H / 2) / f / d;
    }
    return Vec2(u, v);
}

// ---- start pair

void Problem::init_pair(const std::vector<int> &keys) {
    struct Best {
        double score = -1;
        int a = -1, b = -1;
        Mat3 R;
        Vec3 t;
        std::vector<int> ids;
        std::vector<Vec3> X;
    } best;
    const int gaps[] = {8, 12, 18, 25, 35};
    for (size_t a = 0; a < keys.size(); a += 3) {
        for (int gap : gaps) {
            size_t b = a + gap;
            if (b >= keys.size()) continue;
            const Cam &ca = cams[keys[a]], &cb = cams[keys[b]];
            std::vector<int> common;
            std::vector<Vec2> pa, pb;
            for (size_t i = 0, j = 0; i < ca.led.size() && j < cb.led.size();) {
                if (ca.led[i] < cb.led[j]) i++;
                else if (ca.led[i] > cb.led[j]) j++;
                else {
                    common.push_back(ca.led[i]);
                    pa.push_back(normalized(ca.xy[i]));
                    pb.push_back(normalized(cb.xy[j]));
                    i++;
                    j++;
                }
            }
            if (common.size() < 30) continue;
            Mat3 E;
            std::vector<char> mask;
            if (!find_essential(pa, pb, 0.999, 1.5 / f, rng, E, mask)) continue;
            Mat3 R;
            Vec3 t;
            recover_pose(E, pa, pb, R, t, mask);
            int ninl = int(std::count(mask.begin(), mask.end(), 1));
            if (ninl < 25) continue;
            std::vector<int> ids;
            std::vector<Vec3> X;
            std::vector<double> ang;
            Vec3 cb_centre = -R.transpose() * t;
            for (size_t i = 0; i < common.size(); i++) {
                if (!mask[i]) continue;
                Eigen::Vector4d h = triangulate2(R, t, pa[i], pb[i]);
                Vec3 p = h.head<3>() / h[3];
                ids.push_back(common[i]);
                X.push_back(p);
                double c = p.normalized().dot((p - cb_centre).normalized());
                ang.push_back(std::acos(std::min(1.0, std::max(-1.0, c))) * 180 / PI);
            }
            double med = median(ang);
            if (med < 4) continue;
            double score = ninl * std::min(med, 15.0);
            if (score > best.score) best = {score, keys[a], keys[b], R, t, ids, X};
        }
    }
    if (best.a < 0) throw std::runtime_error("no good starting pair of keyframes");
    Cam &A = cams[best.a], &B = cams[best.b];
    A.reg = B.reg = true;
    A.R = Mat3::Identity();
    A.t = Vec3::Zero();
    B.R = best.R;
    B.t = best.t;
    for (size_t i = 0; i < best.ids.size(); i++) {
        has[best.ids[i]] = 1;
        pts[best.ids[i]] = best.X[i];
    }
    add_views(best.a);
    add_views(best.b);
    log("  start pair: " + A.key + " " + B.key + ", " + std::to_string(best.ids.size()) + " LEDs");
}

void Problem::add_views(int k) {
    for (int led : cams[k].led) views[led].push_back(k);
}

void Problem::rebuild_views() {
    for (auto &v : views) v.clear();
    for (size_t k = 0; k < cams.size(); k++)
        if (cams[k].reg) add_views(int(k));
}

// ---- registering a camera

bool Problem::register_cam(int k) {
    Cam &c = cams[k];
    std::vector<Vec3> X;
    std::vector<Vec2> x;
    for (size_t i = 0; i < c.led.size(); i++)
        if (has[c.led[i]]) {
            X.push_back(pts[c.led[i]]);
            x.push_back(normalized(c.xy[i]));
        }
    const int n = int(X.size());
    if (n < MIN_PNP) return false;

    // Starting rotations: registered cameras that see many of the same LEDs, and the time
    // neighbours in the same round; each also carried over by the phone's rotation sensor.
    std::vector<int> shared(cams.size(), 0);
    for (int led : c.led)
        if (has[led])
            for (int j : views[led]) shared[j]++;
    std::vector<int> cand;
    for (size_t j = 0; j < cams.size(); j++)
        if (shared[j] > 0) cand.push_back(int(j));
    std::partial_sort(cand.begin(), cand.begin() + std::min<size_t>(3, cand.size()), cand.end(),
                      [&](int a, int b) { return shared[a] > shared[b] || (shared[a] == shared[b] && a < b); });
    if (cand.size() > 3) cand.resize(3);
    int prev = -1, next = -1;
    for (size_t j = 0; j < cams.size(); j++) {
        if (!cams[j].reg || cams[j].round != c.round) continue;
        if (cams[j].frame < c.frame && (prev < 0 || cams[j].frame > cams[prev].frame)) prev = int(j);
        if (cams[j].frame > c.frame && (next < 0 || cams[j].frame < cams[next].frame)) next = int(j);
    }
    for (int j : {prev, next})
        if (j >= 0 && std::find(cand.begin(), cand.end(), j) == cand.end()) cand.push_back(j);
    std::vector<Mat3> seeds;
    for (int j : cand) {
        seeds.push_back(cams[j].R);
        if (c.hasS && cams[j].hasS) seeds.push_back(c.S.transpose() * cams[j].S * cams[j].R);
    }

    const double th = REPROJ_PX / f, loose = 0.05;
    auto errs = [&](const Mat3 &R, const Vec3 &t, std::vector<double> &e) {
        e.resize(n);
        for (int i = 0; i < n; i++) {
            Vec3 Y = R * X[i] + t;
            e[i] = Y.z() <= 1e-9 ? 1e9 : std::hypot(Y.x() / Y.z() - x[i].x(), Y.y() / Y.z() - x[i].y());
        }
    };
    // t for a fixed R from a set of points: linear least squares.
    auto solve_t = [&](const Mat3 &R, const std::vector<int> &sel, Vec3 &t) {
        Mat3 A = Mat3::Zero();
        Vec3 b = Vec3::Zero();
        for (int i : sel) {
            Vec3 Y = R * X[i];
            Vec3 r1(1, 0, -x[i].x()), r2(0, 1, -x[i].y());
            A += r1 * r1.transpose() + r2 * r2.transpose();
            b += r1 * (x[i].x() * Y.z() - Y.x()) + r2 * (x[i].y() * Y.z() - Y.y());
        }
        if (std::abs(A.determinant()) < 1e-15) return false;
        t = A.ldlt().solve(b);
        return true;
    };

    int best_n = -1;
    double best_err = 1e18;
    Mat3 bestR;
    Vec3 bestT;
    std::vector<double> e;
    for (const Mat3 &R0 : seeds) {
        // RANSAC over t with two points, loose (the seed rotation is only roughly right).
        int top = -1;
        Vec3 t0;
        for (int it = 0; it < 40; it++) {
            int a = rng.below(n), b = rng.below(n);
            if (a == b) continue;
            Vec3 t;
            if (!solve_t(R0, {a, b}, t)) continue;
            errs(R0, t, e);
            int cnt = 0;
            for (double v : e) cnt += v < loose;
            if (cnt > top) { top = cnt; t0 = t; }
        }
        if (top < 4) continue;
        errs(R0, t0, e);
        std::vector<Vec3> Xi;
        std::vector<Vec2> xi;
        for (int i = 0; i < n; i++)
            if (e[i] < loose) { Xi.push_back(X[i]); xi.push_back(x[i]); }
        Mat3 R = R0;
        Vec3 t = t0;
        refine_pose(Xi, xi, R, t, th);
        // Inliers at the final threshold, refined on those (solvePnPRefineLM), twice.
        int cnt = 0;
        for (int pass = 0; pass < 2; pass++) {
            errs(R, t, e);
            Xi.clear();
            xi.clear();
            for (int i = 0; i < n; i++)
                if (e[i] < th) { Xi.push_back(X[i]); xi.push_back(x[i]); }
            if (Xi.size() < 6) break;
            refine_pose(Xi, xi, R, t);
        }
        errs(R, t, e);
        double sum = 0;
        for (double v : e)
            if (v < th) { cnt++; sum += v; }
        if (cnt > best_n || (cnt == best_n && sum < best_err)) {
            best_n = cnt;
            best_err = sum;
            bestR = R;
            bestT = t;
        }
    }
    if (best_n < MIN_PNP * 0.8) return false;
    c.R = bestR;
    c.t = bestT;
    c.reg = true;
    add_views(k);
    return true;
}

// ---- triangulation

int Problem::triangulate_new() {
    int added = 0;
    for (size_t led = 1; led < has.size(); led++) {
        if (has[led] || views[led].size() < 2) continue;
        Vec3 X;
        if (!dlt(int(led), views[led], X)) continue;
        pts[led] = X;
        has[led] = 1;
        added++;
    }
    return added;
}

bool Problem::dlt(int led, const std::vector<int> &ks, Vec3 &X) const {
    Eigen::Matrix4d AtA = Eigen::Matrix4d::Zero();
    std::vector<Vec3> centres;
    std::vector<Vec2> obs;
    for (int k : ks) {
        const Cam &c = cams[k];
        size_t i = std::lower_bound(c.led.begin(), c.led.end(), led) - c.led.begin();
        Vec2 uv = normalized(c.xy[i]);
        obs.push_back(c.xy[i]);
        Eigen::Matrix<double, 3, 4> P;
        P << c.R, c.t;
        Eigen::Matrix<double, 1, 4> r1 = uv.x() * P.row(2) - P.row(0), r2 = uv.y() * P.row(2) - P.row(1);
        AtA.noalias() += r1.transpose() * r1 + r2.transpose() * r2;
        centres.push_back(-c.R.transpose() * c.t);
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> es(AtA);
    Eigen::Vector4d h = es.eigenvectors().col(0);
    if (std::abs(h[3]) < 1e-12) return false;
    X = h.head<3>() / h[3];
    // Wide enough angle, in front of the cameras, small reprojection error in most views.
    std::vector<Vec3> dirs;
    for (const Vec3 &c : centres) dirs.push_back((X - c).normalized());
    double min_dot = 1;
    for (size_t a = 0; a < dirs.size(); a++)
        for (size_t b = a + 1; b < dirs.size(); b++) min_dot = std::min(min_dot, dirs[a].dot(dirs[b]));
    if (std::acos(std::max(-1.0, min_dot)) * 180 / PI < MIN_TRI_DEG) return false;
    int good = 0;
    for (size_t j = 0; j < ks.size(); j++) {
        double z;
        Vec2 p = project(cams[ks[j]], X, &z);
        if (z > 0 && (p - obs[j]).norm() < REPROJ_PX) good++;
    }
    return good >= std::max(2.0, 0.6 * ks.size());
}

// ---- bundle adjustment

Problem::BA Problem::bundle(bool refine, int max_iter, bool verbose) {
    std::vector<int> reg;
    for (size_t k = 0; k < cams.size(); k++)
        if (cams[k].reg) reg.push_back(int(k));
    std::vector<int> pidx(has.size(), -1), ids;
    for (size_t i = 1; i < has.size(); i++)
        if (has[i]) { pidx[i] = int(ids.size()); ids.push_back(int(i)); }
    const int nc = int(reg.size()), np = int(ids.size()), ni = refine ? 2 : 0;
    const int m = 3 * np + ni;
    struct O {
        int c, p;
        Vec2 xy;
    };
    std::vector<O> obs;
    std::vector<int> cstart(nc + 1, 0);
    BA out;
    for (int ci = 0; ci < nc; ci++) {
        const Cam &c = cams[reg[ci]];
        for (size_t i = 0; i < c.led.size(); i++)
            if (pidx[c.led[i]] >= 0) {
                obs.push_back({ci, pidx[c.led[i]], c.xy[i]});
                out.where.push_back({reg[ci], int(i)});
            }
        cstart[ci + 1] = int(obs.size());
    }
    const int no = int(obs.size());

    std::vector<Mat3> R(nc);
    std::vector<Vec3> T(nc), P(np);
    for (int ci = 0; ci < nc; ci++) { R[ci] = cams[reg[ci]].R; T[ci] = cams[reg[ci]].t; }
    for (int p = 0; p < np; p++) P[p] = pts[ids[p]];
    double F = f, K1 = k1;

    auto residual = [&](const Mat3 &Rc, const Vec3 &tc, const Vec3 &X, const Vec2 &xy, double Fv, double Kv) {
        Vec3 Y = Rc * X + tc;
        double u = Y.x() / Y.z(), v = Y.y() / Y.z();
        double d = 1 + Kv * (u * u + v * v);
        return Vec2(Fv * u * d + W / 2 - xy.x(), Fv * v * d + H / 2 - xy.y());
    };
    auto rho = [](double r) {
        double a = std::abs(r);
        return a <= HUBER_PX ? a * a : 2 * HUBER_PX * a - HUBER_PX * HUBER_PX;
    };
    auto total = [&](const std::vector<Mat3> &Rv, const std::vector<Vec3> &Tv, const std::vector<Vec3> &Pv,
                     double Fv, double Kv) {
        double s = 0;
        for (const O &o : obs) {
            Vec2 r = residual(Rv[o.c], Tv[o.c], Pv[o.p], o.xy, Fv, Kv);
            s += rho(r.x()) + rho(r.y());
        }
        return 0.5 * s;
    };

    using M6 = Eigen::Matrix<double, 6, 6>;
    using V6 = Eigen::Matrix<double, 6, 1>;
    using M63 = Eigen::Matrix<double, 6, 3>;
    using M62 = Eigen::Matrix<double, 6, 2>;
    using M32 = Eigen::Matrix<double, 3, 2>;
    std::vector<M6> U(nc);
    std::vector<V6> gc(nc);
    std::vector<M62> Yc(nc);
    std::vector<Mat3> Vp(np);
    std::vector<Vec3> gp(np);
    std::vector<M32> Zp(np);
    std::vector<M63> Wo(no);
    Eigen::Matrix2d Kii;
    Eigen::Vector2d gi;
    Eigen::MatrixXd S(m, m);
    Eigen::VectorXd rhs(m);
    std::vector<M63> Tb(no);
    std::vector<M6> Uinv(nc);
    std::vector<V6> Ug(nc);
    std::vector<M62> Yt(nc);
    std::vector<std::vector<int>> colobs(np);   // observations of each point
    for (int i = 0; i < no; i++) colobs[obs[i].p].push_back(i);

    double cost = total(R, T, P, F, K1), lambda = 1e-3;
    bool built = false;
    int evals = 0;
    while (evals < max_iter) {
        if (!built) {
            for (auto &u : U) u.setZero();
            for (auto &g : gc) g.setZero();
            for (auto &y : Yc) y.setZero();
            for (auto &v : Vp) v.setZero();
            for (auto &g : gp) g.setZero();
            for (auto &z : Zp) z.setZero();
            Kii.setZero();
            gi.setZero();
            for (int oi = 0; oi < no; oi++) {
                const O &o = obs[oi];
                Vec3 RX = R[o.c] * P[o.p], Y = RX + T[o.c];
                double iz = 1 / Y.z(), u = Y.x() * iz, v = Y.y() * iz, r2 = u * u + v * v, d = 1 + K1 * r2;
                Vec2 r(F * u * d + W / 2 - o.xy.x(), F * v * d + H / 2 - o.xy.y());
                Eigen::Matrix2d Duv;
                Duv << F * (d + 2 * K1 * u * u), F * 2 * K1 * u * v, F * 2 * K1 * u * v, F * (d + 2 * K1 * v * v);
                Eigen::Matrix<double, 2, 3> dz;
                dz << iz, 0, -u * iz, 0, iz, -v * iz;
                Eigen::Matrix<double, 2, 3> dX = Duv * dz;
                Eigen::Matrix<double, 2, 6> Jc;
                Jc.leftCols<3>() = -dX * skew(RX);
                Jc.rightCols<3>() = dX;
                Eigen::Matrix<double, 2, 3> Jp = dX * R[o.c];
                Eigen::Matrix<double, 2, 2> Ji;
                Ji << u * d, F * u * r2, v * d, F * v * r2;
                Eigen::Vector2d w;
                for (int k = 0; k < 2; k++) {
                    double a = std::abs(r[k]);
                    w[k] = a <= HUBER_PX ? 1 : HUBER_PX / a;
                }
                Eigen::Matrix<double, 6, 2> JcW = Jc.transpose() * w.asDiagonal();
                Eigen::Matrix<double, 3, 2> JpW = Jp.transpose() * w.asDiagonal();
                U[o.c].noalias() += JcW * Jc;
                gc[o.c].noalias() += JcW * r;
                Vp[o.p].noalias() += JpW * Jp;
                gp[o.p].noalias() += JpW * r;
                Wo[oi].noalias() = JcW * Jp;
                if (refine) {
                    Eigen::Matrix<double, 2, 2> JiW = Ji.transpose() * w.asDiagonal();
                    Yc[o.c].noalias() += JcW * Ji;
                    Zp[o.p].noalias() += JpW * Ji;
                    Kii.noalias() += JiW * Ji;
                    gi.noalias() += JiW * r;
                }
            }
            built = true;
        }
        // Damped normal equations, cameras eliminated (Schur complement on points + intrinsics).
        S.setZero();
        rhs.setZero();
        for (int p = 0; p < np; p++) {
            Mat3 v = Vp[p];
            for (int k = 0; k < 3; k++) v(k, k) += lambda * std::max(v(k, k), 1e-9);
            S.block<3, 3>(3 * p, 3 * p) = v;
            rhs.segment<3>(3 * p) = -gp[p];
            if (refine) S.block<2, 3>(3 * np, 3 * p) = Zp[p].transpose();
        }
        if (refine) {
            Eigen::Matrix2d kk = Kii;
            for (int k = 0; k < 2; k++) kk(k, k) += lambda * std::max(kk(k, k), 1e-9);
            S.block<2, 2>(3 * np, 3 * np) = kk;
            rhs.tail<2>() = -gi;
        }
        // Per camera: U^-1 (damped), U^-1 g, U^-1 Y; per observation: U^-1 W.
        parallel_for(nc, 16, [&](int ci) {
            M6 u = U[ci];
            for (int k = 0; k < 6; k++) u(k, k) += lambda * std::max(u(k, k), 1e-9);
            Uinv[ci] = u.ldlt().solve(M6::Identity());
            Ug[ci].noalias() = Uinv[ci] * gc[ci];
            if (refine) Yt[ci].noalias() = Uinv[ci] * Yc[ci];
            for (int i = cstart[ci]; i < cstart[ci + 1]; i++) Tb[i].noalias() = Uinv[ci] * Wo[i];
        });
        for (int i = 0; i < no; i++) rhs.segment<3>(3 * obs[i].p).noalias() += Wo[i].transpose() * Ug[obs[i].c];
        // S -= W^T U^-1 W, lower triangle; each thread owns whole block columns.
        parallel_for(np, 4, [&](int pj) {
            for (int j : colobs[pj]) {
                const int end = cstart[obs[j].c + 1];
                for (int i = j; i < end; i++)
                    S.block<3, 3>(3 * obs[i].p, 3 * pj).noalias() -= Wo[i].transpose() * Tb[j];
                if (refine) S.block<2, 3>(3 * np, 3 * pj).noalias() -= Yt[obs[j].c].transpose() * Wo[j];
            }
        });
        if (refine)
            for (int ci = 0; ci < nc; ci++) {
                S.block<2, 2>(3 * np, 3 * np).noalias() -= Yc[ci].transpose() * Yt[ci];
                rhs.tail<2>().noalias() += Yc[ci].transpose() * Ug[ci];
            }
        evals++;
        if (!cholesky(S)) {
            lambda *= 4;
            continue;
        }
        Eigen::VectorXd dy = S.triangularView<Eigen::Lower>().solve(rhs);
        S.triangularView<Eigen::Lower>().adjoint().solveInPlace(dy);
        std::vector<Mat3> R2(nc);
        std::vector<Vec3> T2(nc), P2(np);
        double F2 = F, K2 = K1;
        if (refine) { F2 += dy[3 * np]; K2 += dy[3 * np + 1]; }
        for (int p = 0; p < np; p++) P2[p] = P[p] + dy.segment<3>(3 * p);
        for (int ci = 0; ci < nc; ci++) {
            V6 b = -gc[ci];
            for (int i = cstart[ci]; i < cstart[ci + 1]; i++) b.noalias() -= Wo[i] * dy.segment<3>(3 * obs[i].p);
            if (refine) b.noalias() -= Yc[ci] * dy.tail<2>();
            V6 dc = Uinv[ci] * b;
            R2[ci] = exp_so3(dc.head<3>()) * R[ci];
            T2[ci] = T[ci] + dc.tail<3>();
        }
        double c2 = total(R2, T2, P2, F2, K2);
        if (std::isfinite(c2) && c2 < cost) {
            bool done = cost - c2 < 1e-5 * cost;   // the rest moves no LED by more than ~1e-4
            R.swap(R2); T.swap(T2); P.swap(P2);
            F = F2; K1 = K2;
            cost = c2;
            lambda = std::max(lambda / 3, 1e-12);
            built = false;
            if (done) break;
        } else {
            lambda *= 4;
            if (lambda > 1e12) break;
        }
    }
    for (int ci = 0; ci < nc; ci++) { cams[reg[ci]].R = R[ci]; cams[reg[ci]].t = T[ci]; }
    for (int p = 0; p < np; p++) pts[ids[p]] = P[p];
    if (refine) { f = F; k1 = K1; }
    out.res.resize(no);
    for (int oi = 0; oi < no; oi++) out.res[oi] = residual(R[obs[oi].c], T[obs[oi].c], P[obs[oi].p], obs[oi].xy, F, K1).norm();
    if (verbose)
        log(fmt("    BA: %d cameras, %d LEDs, %d obs, median error %.2f px", nc, np, no, median(out.res)) +
            (refine ? fmt(", f %.1f, k1 %.3f", f, k1) : std::string()));
    return out;
}

int Problem::drop_outliers() {
    BA b = bundle(false, 0);
    // Delete from the back so indices stay valid.
    std::vector<std::pair<int, int>> bad;
    for (size_t i = 0; i < b.res.size(); i++)
        if (b.res[i] > REPROJ_PX) bad.push_back(b.where[i]);
    std::sort(bad.begin(), bad.end(), [](auto &x, auto &y) { return x.first != y.first ? x.first < y.first : x.second > y.second; });
    for (auto &w : bad) {
        Cam &c = cams[w.first];
        c.led.erase(c.led.begin() + w.second);
        c.xy.erase(c.xy.begin() + w.second);
    }
    // LEDs left with fewer than 2 views are removed again.
    std::vector<int> count(has.size(), 0);
    for (const Cam &c : cams)
        if (c.reg)
            for (int led : c.led) count[led]++;
    for (size_t i = 1; i < has.size(); i++)
        if (has[i] && count[i] < 2) has[i] = 0;
    rebuild_views();
    return int(bad.size());
}

std::vector<double> Problem::solve() {
    std::vector<int> order(cams.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](int a, int b) {
        return cams[a].round != cams[b].round ? cams[a].round < cams[b].round : cams[a].frame < cams[b].frame;
    });
    if (order.empty()) throw std::runtime_error("no keyframes");
    std::vector<int> first;
    for (int k : order)
        if (cams[k].round == cams[order[0]].round) first.push_back(k);
    init_pair(first);
    bundle(false, 30);
    std::vector<char> pending(cams.size(), 1);
    for (size_t k = 0; k < cams.size(); k++)
        if (cams[k].reg) pending[k] = 0;
    int since_ba = 0, nreg = 2;
    while (true) {
        // Next: the keyframe that sees the most LEDs already in 3D.
        int best = -1, best_n = -1;
        for (int k : order) {
            if (!pending[k]) continue;
            int n = 0;
            for (int led : cams[k].led) n += has[led];
            if (n > best_n) { best_n = n; best = k; }
        }
        if (best < 0 || best_n < MIN_PNP) break;
        pending[best] = 0;
        if (!register_cam(best)) continue;
        nreg++;
        since_ba++;
        triangulate_new();
        if (since_ba >= std::max(10, nreg / 5)) {
            bundle(false, 30);
            since_ba = 0;
        }
    }
    int nled = 0;
    for (char h : has) nled += h;
    log(fmt("  registered %d of %zu keyframes, %d LEDs", nreg, cams.size(), nled));
    bundle(true, 50, true);
    std::vector<double> res;
    for (int pass = 0; pass < 2; pass++) {
        int d = drop_outliers();
        triangulate_new();
        res = bundle(true, 50, true).res;
        log(fmt("  dropped %d outlier observations", d));
    }
    return res;
}

}  // namespace m3d
