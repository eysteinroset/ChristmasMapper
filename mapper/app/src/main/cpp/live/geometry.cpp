#include "geometry.hpp"

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#include "ba.hpp"

namespace live {

bool dlt_point(const std::vector<Pose> &cams, const std::vector<Vec2> &xn, Vec3 &X) {
    Eigen::Matrix4d AtA = Eigen::Matrix4d::Zero();
    for (size_t i = 0; i < cams.size(); i++) {
        Eigen::Matrix<double, 3, 4> P;
        P << cams[i].R, cams[i].t;
        Eigen::Matrix<double, 1, 4> r1 = xn[i].x() * P.row(2) - P.row(0), r2 = xn[i].y() * P.row(2) - P.row(1);
        AtA.noalias() += r1.transpose() * r1 + r2.transpose() * r2;
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> es(AtA);
    Eigen::Vector4d h = es.eigenvectors().col(0);
    if (std::abs(h[3]) < 1e-12) return false;
    X = h.head<3>() / h[3];
    return X.allFinite();
}

// Widest angle between the rays from the camera centres to X (two sweeps: a near-diameter).
static double widest_angle(const std::vector<Vec3> &dirs) {
    if (dirs.size() < 2) return 0;
    size_t a = 0;
    double best = 2;
    for (size_t i = 1; i < dirs.size(); i++) {
        double d = dirs[0].dot(dirs[i]);
        if (d < best) { best = d; a = i; }
    }
    best = 2;
    for (size_t i = 0; i < dirs.size(); i++) best = std::min(best, dirs[a].dot(dirs[i]));
    return std::acos(clampd(best, -1, 1)) / DEG;
}

bool triangulate_led(const Intrinsics &K, const std::vector<Pose> &cams, const std::vector<Vec2> &xy, bool eased,
                     TriOut &out) {
    const int n = int(cams.size());
    out = TriOut();
    if (n < 2) return false;
    std::vector<Vec2> xn(n);
    for (int i = 0; i < n; i++) xn[i] = K.normalized(xy[i].x(), xy[i].y());
    std::vector<char> in(n, 1);
    std::vector<double> err(n);
    std::vector<Pose> sc;
    std::vector<Vec2> sxn, sxy;
    Vec3 X;
    bool have = false;
    const double gates[3] = {4 * LOOSE_PX, 2 * LOOSE_PX, LOOSE_PX};
    for (int pass = 0; pass < 3; pass++) {
        sc.clear();
        sxn.clear();
        sxy.clear();
        for (int i = 0; i < n; i++)
            if (in[i]) {
                sc.push_back(cams[i]);
                sxn.push_back(xn[i]);
                sxy.push_back(xy[i]);
            }
        if (sc.size() < 2) break;
        Vec3 Xd;
        if (!dlt_point(sc, sxn, Xd)) break;
        refine_point(K, sc, sxy, Xd, 2.0, 6);
        X = Xd;
        have = true;
        int changed = 0, kept = 0;
        for (int i = 0; i < n; i++) {
            Vec2 p;
            err[i] = K.project(cams[i].to_cam(X), p) ? (p - xy[i]).norm() : 1e9;
            char ni = err[i] < gates[pass];
            changed += ni != in[i];
            kept += ni;
            in[i] = ni;
        }
        if (kept < 2) return false;
        if (!changed && pass > 0) break;
    }
    if (!have) return false;
    // Final statistics over the views within the loose gate.
    std::vector<Vec3> dirs;
    std::vector<double> e_in;
    double zsum = 0;
    int good_t = 0, good_l = 0, front = 0;
    std::vector<Vec3> centres;
    for (int i = 0; i < n; i++) {
        Vec3 Y = cams[i].to_cam(X);
        if (Y.z() > 0) front++;
        if (err[i] < TIGHT_PX) good_t++;
        if (err[i] < LOOSE_PX) {
            good_l++;
            Vec3 c = cams[i].centre();
            dirs.push_back((X - c).normalized());
            e_in.push_back(err[i]);
            zsum += Y.z();
            centres.push_back(c);
        }
    }
    if (front < std::max(2, n * 8 / 10) || good_l < 2) return false;
    out.X = X;
    out.inlier.resize(n);
    for (int i = 0; i < n; i++) out.inlier[i] = err[i] < LOOSE_PX;
    out.inliers = good_l;
    out.med_err = float(median_of(e_in));
    out.angle = float(widest_angle(dirs));
    out.spread = out.angle;
    // Uncertainty ~ sigma_px * z^2 / (f * baseline), the baseline across the viewing direction.
    double z = zsum / good_l;
    Vec3 dmean = Vec3::Zero();
    for (auto &d : dirs) dmean += d;
    dmean.normalize();
    double base = 0;
    {
        // Spread of the centres perpendicular to the mean viewing direction (two sweeps).
        auto perp = [&](const Vec3 &v) { return v - v.dot(dmean) * dmean; };
        size_t a = 0;
        double b = -1;
        for (size_t i = 0; i < centres.size(); i++) {
            double d = perp(centres[i] - centres[0]).norm();
            if (d > b) { b = d; a = i; }
        }
        for (size_t i = 0; i < centres.size(); i++) base = std::max(base, perp(centres[i] - centres[a]).norm());
    }
    double spx = std::max(0.5, double(out.med_err));
    out.sigma = float(base > 1e-9 ? spx * z * z / (K.f * base) : 1e3);
    const double need = eased ? 0.5 : 0.6;
    const int min_views = eased ? 2 : 3;
    if (n >= 3 && out.angle >= TIGHT_DEG && good_t >= std::max(3, int(std::ceil(need * n))))
        out.status = LedStatus::Mapped;
    else if (n >= min_views && out.angle >= LOOSE_DEG && good_l >= std::max(min_views, int(std::ceil(need * n))))
        out.status = LedStatus::Approx;
    else
        out.status = LedStatus::Seen;
    return true;
}

bool estimate_pose(const Intrinsics &K, const std::vector<PoseCorr> &corr, const Pose *pred,
                   const std::vector<Mat3> &seeds, Rng &rng, PoseOut &out, int min_inliers) {
    const int n = int(corr.size());
    out = PoseOut();
    if (n < min_inliers) return false;
    const double th = TIGHT_PX / K.f, loose = 0.05;
    std::vector<Vec3> X(n);
    std::vector<Vec2> x(n);
    for (int i = 0; i < n; i++) {
        X[i] = corr[i].X;
        x[i] = corr[i].xn;
    }
    std::vector<double> e(n);
    auto errs = [&](const Mat3 &R, const Vec3 &t) {
        for (int i = 0; i < n; i++) {
            Vec3 Y = R * X[i] + t;
            e[i] = Y.z() <= 1e-9 ? 1e9 : std::hypot(Y.x() / Y.z() - x[i].x(), Y.y() / Y.z() - x[i].y());
        }
    };
    std::vector<Vec3> Xi;
    std::vector<Vec2> xi;
    auto refine_inliers = [&](Mat3 &R, Vec3 &t, double thr) {
        for (int pass = 0; pass < 2; pass++) {
            errs(R, t);
            Xi.clear();
            xi.clear();
            for (int i = 0; i < n; i++)
                if (e[i] < thr) {
                    Xi.push_back(X[i]);
                    xi.push_back(x[i]);
                }
            if (int(Xi.size()) < std::max(4, min_inliers / 2)) return;
            m3d::refine_pose(Xi, xi, R, t, 1.5 / K.f);
        }
    };
    auto finish = [&](const Mat3 &R, const Vec3 &t, bool ransac) {
        errs(R, t);
        out.pose.R = R;
        out.pose.t = t;
        out.inlier.assign(n, 0);
        std::vector<double> ein;
        for (int i = 0; i < n; i++)
            if (e[i] < th) {
                out.inlier[i] = 1;
                ein.push_back(e[i] * K.f);
            }
        out.inliers = int(ein.size());
        out.med_err = median_of(ein);
        out.ransac = ransac;
    };
    int best_n = -1;
    double best_sum = 1e18;
    Mat3 bestR = Mat3::Identity();
    Vec3 bestT = Vec3::Zero();
    auto consider = [&](const Mat3 &R, const Vec3 &t) {
        errs(R, t);
        int cnt = 0;
        double sum = 0;
        for (int i = 0; i < n; i++)
            if (e[i] < th) { cnt++; sum += e[i]; }
        if (cnt > best_n || (cnt == best_n && sum < best_sum)) {
            best_n = cnt;
            best_sum = sum;
            bestR = R;
            bestT = t;
        }
        return cnt;
    };
    if (pred) {
        Mat3 R = pred->R;
        Vec3 t = pred->t;
        m3d::refine_pose(X, x, R, t, 2.0 / K.f);
        refine_inliers(R, t, th);
        int cnt = consider(R, t);
        if (cnt >= min_inliers && cnt >= 0.7 * n) {
            finish(R, t, false);
            return true;
        }
    }
    // RANSAC over the translation for seed rotations (sfm.cpp register_cam).
    std::vector<Mat3> all;
    if (pred) all.push_back(pred->R);
    all.insert(all.end(), seeds.begin(), seeds.end());
    auto solve_t = [&](const Mat3 &R, int a, int b, Vec3 &t) {
        Mat3 A = Mat3::Zero();
        Vec3 bb = Vec3::Zero();
        for (int i : {a, b}) {
            Vec3 Y = R * X[i];
            Vec3 r1(1, 0, -x[i].x()), r2(0, 1, -x[i].y());
            A += r1 * r1.transpose() + r2 * r2.transpose();
            bb += r1 * (x[i].x() * Y.z() - Y.x()) + r2 * (x[i].y() * Y.z() - Y.y());
        }
        if (std::abs(A.determinant()) < 1e-15) return false;
        t = A.ldlt().solve(bb);
        return true;
    };
    for (const Mat3 &R0 : all) {
        int top = -1;
        Vec3 t0 = Vec3::Zero();
        for (int it = 0; it < 60; it++) {
            int a = rng.below(n), b = rng.below(n);
            if (a == b) continue;
            Vec3 t;
            if (!solve_t(R0, a, b, t)) continue;
            errs(R0, t);
            int cnt = 0;
            for (double v : e) cnt += v < loose;
            if (cnt > top) { top = cnt; t0 = t; }
        }
        if (top < 4) continue;
        errs(R0, t0);
        Xi.clear();
        xi.clear();
        for (int i = 0; i < n; i++)
            if (e[i] < loose) {
                Xi.push_back(X[i]);
                xi.push_back(x[i]);
            }
        Mat3 R = R0;
        Vec3 t = t0;
        m3d::refine_pose(Xi, xi, R, t, th);
        refine_inliers(R, t, th);
        consider(R, t);
    }
    if (best_n < min_inliers) return false;
    finish(bestR, bestT, true);
    return true;
}

bool two_view_init(const Intrinsics &K, const std::vector<BootTrack> &tracks, int f_now, const std::vector<int> &f_back,
                   Rng &rng, BootOut &out, int min_common, double min_parallax) {
    double best_score = -1;
    for (int fb : f_back) {
        std::vector<int> leds;
        std::vector<Vec2> pa, pb;
        for (const BootTrack &tr : tracks) {
            const Vec2 *a = nullptr, *b = nullptr;
            for (auto &o : tr.obs) {
                if (o.first == fb) a = &o.second;
                if (o.first == f_now) b = &o.second;
            }
            if (!a || !b) continue;
            leds.push_back(tr.led);
            pa.push_back(K.normalized(a->x(), a->y()));
            pb.push_back(K.normalized(b->x(), b->y()));
        }
        if (int(leds.size()) < min_common) continue;
        Mat3 E;
        std::vector<char> mask;
        if (!m3d::find_essential(pa, pb, 0.999, 1.5 / K.f, rng, E, mask)) continue;
        Mat3 R;
        Vec3 t;
        m3d::recover_pose(E, pa, pb, R, t, mask);
        int ninl = int(std::count(mask.begin(), mask.end(), 1));
        if (ninl < std::max(20, min_common * 5 / 6)) continue;
        std::vector<int> ids;
        std::vector<Vec3> X;
        std::vector<double> ang;
        Vec3 cb = -R.transpose() * t;
        for (size_t i = 0; i < leds.size(); i++) {
            if (!mask[i]) continue;
            Eigen::Vector4d h = m3d::triangulate2(R, t, pa[i], pb[i]);
            if (std::abs(h[3]) < 1e-12) continue;
            Vec3 p = h.head<3>() / h[3];
            ids.push_back(leds[i]);
            X.push_back(p);
            ang.push_back(angle_deg(p, p - cb));
        }
        double med = median_of(ang);
        if (med < min_parallax) continue;
        double score = double(ids.size()) * std::min(med, 15.0);
        if (score > best_score) {
            best_score = score;
            out.fa = fb;
            out.fb = f_now;
            out.pa = Pose();
            out.pb.R = R;
            out.pb.t = t;
            out.leds = ids;
            out.X = X;
            out.parallax = med;
            out.inliers = ninl;
        }
    }
    return best_score > 0;
}

}  // namespace live
