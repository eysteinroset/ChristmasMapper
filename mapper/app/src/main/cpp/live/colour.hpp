// Colour evidence per spot. The model comes as Gaussians in (cr, cb) for R, G, B and grey (the
// calibration, decode.cpp's model plus a grey class); it is used as hue rays out of the grey point:
// the real camera's clusters are long streaks along their hue (saturation grows with brightness)
// and dim spots (glow through the foliage) keep the hue but lose saturation, so a bright-spot
// Gaussian would call them grey. A spot gives log P(colour | hue) for R, G, B with the EPS floor
// of the batch decoder, and a weight w from its saturation against the grey noise: w ~ 0 for grey
// spots (noise), ~ 1 for clearly coloured ones.
#pragma once
#include <array>
#include <string>
#include <vector>

#include "common.hpp"

namespace live {

struct SpotColour {
    float l[3];    // log P(R/G/B | chroma), floored
    float w;       // 1 - P(grey)
    int8_t cls;    // argmax R/G/B if confidently coloured (for the timing fit), else -1
    uint8_t off;   // coloured but off every class ray (> 3 sigma): a blend of two colours
};

struct Gauss2 {
    double mx = 128, my = 128, cxx = 25, cxy = 0, cyy = 25;
    double ia = 0, ib = 0, ic = 0, logdet = 0;
    void prepare();
    double mahal(double x, double y) const {
        double dx = x - mx, dy = y - my;
        return dx * (ia * dx + ib * dy) + dy * (ib * dx + ic * dy);
    }
    double loglik(double x, double y) const { return -0.5 * mahal(x, y) - 0.5 * logdet; }
};

class ColourClassifier {
public:
    static constexpr double EPS = 0.04;
    static constexpr double PRIOR_GREY = 0.4;     // vs 0.2 for each colour

    ColourClassifier();                      // defaults learned on the real recordings (2026-10-19)
    void set(const ColourModel &m);
    ColourModel model() const;
    void eval(float cr, float cb, SpotColour &out) const;

    // Refit from clean sync-slot spots: xs[c] = chroma of spots in sync slot c. Spots that look
    // grey under the current model are left out; 3 Mahalanobis-trimmed refits, then a blend with
    // the current model. Returns the number of classes updated.
    int refit(const std::array<std::vector<std::array<float, 2>>, 3> &xs, const std::vector<std::array<float, 2>> &grey);

    Gauss2 g[4];     // R, G, B, grey
    std::string describe() const;    // hue rays, for logs

private:
    // Derived hue model.
    double gx_ = 128, gy_ = 128, sn_ = 5;       // grey point, chroma noise (per axis)
    double hue_[3] = {0, 0, 0}, sh_[3] = {0.1, 0.1, 0.1};   // class hue, angular spread (rad)
    void derive();
};

ColourModel default_colour_model();

}  // namespace live
