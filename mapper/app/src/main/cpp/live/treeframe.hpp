// The tree frame (z up from the phone's gravity, trunk at x = y = 0, lowest LED at z = 0, metres
// from the strand spacing) and the strand layout (which ids are neighbours along a wire).
#pragma once
#include <vector>

#include "common.hpp"

namespace live {

// ids 1..n in chains; inside a chain, columns of column_len consecutive ids (curtains), or one
// plain strand when column_len <= 1.
struct Strands {
    int n = 0, column_len = 0;
    std::vector<int> chain_of, first_of_chain;   // chain_of[id], first id of each chain
    void configure(const Config &cfg);
    long column(int id) const;                    // a key: same key = same column
    bool same_column(int a, int b) const {
        return a >= 1 && b >= 1 && a <= n && b <= n && column(a) == column(b);
    }
    int row(int id) const;                        // position inside its column
};

struct TreeFrame {
    bool valid = false;
    Mat3 Q = Mat3::Identity();     // rows: tree x, y, z axes in map coordinates
    Vec3 o = Vec3::Zero();         // X_tree = s * Q * X_map - o
    double s = 1;                  // tree units per map unit
    bool scale_known = false;
    int scale_pairs = 0;
    bool from_gravity = false;
    int axis = -1;                 // which map axis gives the tree's x (kept once chosen)

    Vec3 to_tree(const Vec3 &Xm) const { return s * (Q * Xm) - o; }
    Vec3 to_map(const Vec3 &Xt) const { return Q.transpose() * ((Xt + o) / s); }
    Vec3 dir_to_tree(const Vec3 &d) const { return Q * d; }
    // map -> camera (map units)  =>  tree -> camera (tree units)
    void pose_to_tree(const Pose &p, double R[9], double t[3]) const;
};

struct TreeFrameIn {
    std::vector<Vec3> ups;     // gravity up seen through registered keyframes (map coordinates)
    std::vector<Vec3> helds;   // "phone held upright" fallback: -camera x in map coordinates
    std::vector<int> ids;      // well mapped LEDs and their positions
    std::vector<Vec3> X;
};

// Updates tf (keeps its axis choice). spacing_m <= 0: scale unknown (height of the LEDs = 1).
void update_tree_frame(const TreeFrameIn &in, const Strands &st, double spacing_m, TreeFrame &tf);

}  // namespace live
