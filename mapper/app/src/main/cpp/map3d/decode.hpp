// Decoding a recording: which spot in which frame is which LED (port of mapping/decode.py).
#pragma once
#include <array>
#include <string>
#include <vector>

#include "json.hpp"
#include "rec.hpp"

namespace m3d {

struct Plan {
    std::vector<std::array<unsigned char, 12>> codes;   // codes[id - 1][slot] = 0 R, 1 G, 2 B
    std::vector<int> anchors;
    std::vector<std::vector<int>> batches;
    static Plan from_json(const Json &j);
};

struct Obs {
    int frame, led;
    float x, y, margin;
};

struct DecodeInfo {
    int frames = 0, tracks = 0, chunks = 0, chunks_ok = 0, leds = 0, candidates = 0;
    double spots_per_frame = 0, sync_score = 0, colour_accuracy = 0, readout_ms = 0, drift_ppm = 0;
    std::string line() const;
};

// Observations sorted by frame, then LED; one per (frame, LED).
std::vector<Obs> decode(const Recording &r, const Plan &plan, DecodeInfo &info);

}  // namespace m3d
