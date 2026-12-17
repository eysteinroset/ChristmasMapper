#include "treeframe.hpp"

namespace live {

void Strands::configure(const Config &cfg) {
    n = cfg.n_leds;
    column_len = cfg.column_len;
    chain_of.assign(n + 1, 0);
    first_of_chain.clear();
    std::vector<int> chains = cfg.chains;
    int sum = 0;
    for (int c : chains) sum += c;
    if (chains.empty() || sum != n) chains = {n};
    int id = 1;
    for (size_t c = 0; c < chains.size(); c++) {
        first_of_chain.push_back(id);
        for (int k = 0; k < chains[c] && id <= n; k++) chain_of[id++] = int(c);
    }
}

long Strands::column(int id) const {
    int c = chain_of[id];
    int k = id - first_of_chain[c];
    return column_len > 1 ? long(c) * 100000 + k / column_len : long(c) * 100000;
}

int Strands::row(int id) const {
    int c = chain_of[id];
    int k = id - first_of_chain[c];
    return column_len > 1 ? k % column_len : k;
}

void TreeFrame::pose_to_tree(const Pose &p, double R[9], double t[3]) const {
    Mat3 Rt = p.R * Q.transpose();
    Vec3 tt = Rt * o + s * p.t;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) R[3 * i + j] = Rt(i, j);
        t[i] = tt[i];
    }
}

void update_tree_frame(const TreeFrameIn &in, const Strands &st, double spacing_m, TreeFrame &tf) {
    if (in.ids.size() < 8) return;
    Vec3 up = Vec3::Zero();
    bool grav = in.ups.size() >= 10;
    if (grav) {
        for (const Vec3 &u : in.ups) up += u;
    } else {
        for (const Vec3 &u : in.helds) up += u;
    }
    if (up.norm() < 1e-9) return;
    up.normalize();
    // Tree x: the map axis most perpendicular to up, chosen once so the azimuth stays put.
    if (tf.axis < 0) {
        double best = -1;
        for (int a : {2, 1, 0}) {
            double h = (Vec3::Unit(a) - Vec3::Unit(a).dot(up) * up).norm();
            if (h > best + 0.2) { best = h; tf.axis = a; }
        }
    }
    Vec3 x = Vec3::Unit(tf.axis);
    x = x - x.dot(up) * up;
    if (x.norm() < 1e-6) return;
    x.normalize();
    Vec3 y = up.cross(x);
    Mat3 Q;
    Q.row(0) = x;
    Q.row(1) = y;
    Q.row(2) = up;
    // Scale: consecutive ids in a column are spacing_m apart.
    std::vector<double> d;
    {
        std::vector<int> at(st.n + 2, -1);
        for (size_t k = 0; k < in.ids.size(); k++) at[in.ids[k]] = int(k);
        for (size_t k = 0; k < in.ids.size(); k++) {
            int id = in.ids[k];
            if (id + 1 <= st.n && at[id + 1] >= 0 && st.same_column(id, id + 1))
                d.push_back((in.X[k] - in.X[at[id + 1]]).norm());
        }
    }
    double s = 1;
    bool known = false;
    std::vector<double> zs, xs, ys;
    for (const Vec3 &p : in.X) {
        Vec3 q = Q * p;
        xs.push_back(q.x());
        ys.push_back(q.y());
        zs.push_back(q.z());
    }
    double zmin = *std::min_element(zs.begin(), zs.end()), zmax = *std::max_element(zs.begin(), zs.end());
    if (spacing_m > 0 && d.size() >= 20) {
        s = spacing_m / median_of(d);
        known = true;
    } else if (spacing_m > 0 && d.size() >= 5) {
        s = spacing_m / median_of(d);   // provisional
    } else if (zmax - zmin > 1e-9) {
        s = 1.0 / (zmax - zmin);
    }
    tf.Q = Q;
    tf.s = s;
    tf.o = Vec3(s * median_of(xs), s * median_of(ys), s * zmin);
    tf.scale_known = known;
    tf.scale_pairs = int(d.size());
    tf.from_gravity = grav;
    tf.valid = true;
}

}  // namespace live
