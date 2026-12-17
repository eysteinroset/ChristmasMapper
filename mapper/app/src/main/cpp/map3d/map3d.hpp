// From walk-around recordings to a 3D LED map (port of mapping/map3d.py + pick_refs.py).
#pragma once
#include <functional>
#include <string>
#include <vector>

#include "decode.hpp"

namespace m3d {

struct MapResult {
    std::string json;            // the same format as maps/map3d.json
    int mapped = 0, total = 0;
    std::vector<int> missing, refs;
    double median_error_px = 0;
};

// files: the recordings of one map, sorted by name (r1, r2, r3, rX ...).
MapResult build_map(const std::vector<std::string> &files, const Plan &plan,
                    const std::function<void(const std::string &)> &log);

}  // namespace m3d
