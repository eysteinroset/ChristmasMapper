// Raw mapper recordings (*.rec): see mapping/rec.py for the format.
#pragma once
#include <array>
#include <string>
#include <vector>

#include "json.hpp"

namespace m3d {

struct Frame {
    double t;        // s
    double exp;      // s
    int iso;
    int first, n;    // spots [first, first + n) in Recording::spots
};

struct Recording {
    std::string path, name;   // name = file name without directory
    Json header;
    std::vector<Frame> frames;
    std::vector<std::array<float, 6>> spots;   // x, y, r, cr, cb, peak
    std::vector<std::array<double, 5>> quat;   // t, w, x, y, z
};

Recording read_rec(const std::string &path);   // throws std::runtime_error

}  // namespace m3d
