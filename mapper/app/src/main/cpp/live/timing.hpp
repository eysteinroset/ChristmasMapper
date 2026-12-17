// Online slot clock: which code slot a spot was exposed in (decode.cpp's Timing, fitted online).
//
// Model: slot k of the code is shown from t0 + k * slot (phone clock); a spot at image row y of a
// frame starting at t with exposure e is exposed at t + readout * y / H + e / 2. The code starts
// on the ESP32 when it gets "K10", so t0 is known to about +-60 ms from the command's reply time:
// a coarse search over +-250 ms (and the whole cycle as a fallback, for a K that did not restart a
// running code), then a refinement every cycle over a 4.5 s window. The slot length (ESP32 clock
// drift) comes from a line fit through the slot boundaries those windows measure over minutes.
#pragma once
#include <deque>
#include <vector>

#include "common.hpp"

namespace live {

constexpr double GUARD_LO = 0.014;   // s after a slot edge before every LED surely shows the new colour
constexpr double GUARD_HI = 0.004;   // s before the next edge

struct TimingModel {
    double t0 = 0, slot = 0.1, readout = 0.02;
    int period = CODE_PERIOD;
    bool valid = false;
    double score = 0;        // hit rate of coloured spots in clean sync slots (0..1)

    double phase(double t, double yr, double e) const { return (t + readout * yr + e / 2 - t0) / slot; }
    bool clean(double ph, double e) const {
        double frac = (ph - std::floor(ph)) * slot;
        return frac > GUARD_LO + e / 2 && slot - frac > GUARD_HI + e / 2;
    }
};

struct TSample {
    double ts;       // t + e/2
    float yr, half;  // y / H, e / 2
    int8_t cls;      // colour class 0..2
};

// Pure fitting functions (thread-free).
struct TimingFit {
    // Hit rate (0..1) and count of coloured spots in clean sync slots.
    static double score(const std::vector<TSample> &S, double t0, double slot, double readout, int period, int *n = nullptr);
    // Best t0 in [t_lo, t_lo + span) over readouts 0..36 ms (difference arrays, 2 ms steps).
    static bool coarse(const std::vector<TSample> &S, double slot, int period, double t_lo, double span, double &t0,
                       double &readout, double &best);
    // Local refinement of t0 and readout (plateau centres, then the edge fit); returns the score.
    static double refine(const std::vector<TSample> &S, double &t0, double slot, double &readout, int period,
                         bool plateau = true);
    // The known R->G and G->B switches of the sync slots: every LED switches within SPREAD after the
    // edge (its place along the chain). Maximum likelihood of that ramp over (mid-row offset,
    // readout); moves t0 to the edge itself. False if too few spots near the edges.
    // cov (optional): covariance of (mid-row edge time, readout) from the likelihood's curvature.
    static bool edge_fit(const std::vector<TSample> &S, double &t0, double slot, double &readout, int period,
                         double *cov = nullptr);
    static constexpr double SPREAD = 0.012;
};

class SlotClock {
public:
    void configure(double hz, double H);
    void code_started(double t_ack);              // a "K" command was acknowledged at t_ack
    void add(double t, double e, double y, int8_t cls) {
        if (cls < 0) return;
        samples_.push_back({t + e / 2, float(y / H_), float(e / 2), cls});
    }
    void prune(double now);                       // keep the last ~6 s (and what the coarse fit needs)

    TimingModel model;                            // current model, read by the camera thread
    double nominal_slot() const { return slot_nom_; }

    // ---- worker: prepare (locked) -> run (unlocked) -> apply (locked)
    struct Job {
        bool coarse = false;
        bool verify = false;   // a K during a session: does a restarted code explain the data better?
        double in_score = 0;
        double now = 0, t_ack = -1;
        std::vector<TSample> S;
        TimingModel in, out;
        int n = 0;
        bool edge = false;     // the edge fit worked
        double cov[3] = {1e-6, 0, 1e-4};   // (mid-row edge, readout) covariance: var_m, cov, var_r
    };
    bool due(double now) const { return now >= next_fit_; }
    bool prepare(double now, Job &job);
    static void run(Job &job, double slot_nom);
    void apply(const Job &job);

    double drift_ppm() const { return model.valid ? (model.slot / slot_nom_ - 1) * 1e6 : 0; }
    int fits() const { return fits_; }
    int steps() const { return steps_; }
    double last_res = 0;   // the latest window's edge vs the model (s), for diagnostics

private:
    double H_ = 1440, slot_nom_ = 0.1;
    double t_ack_ = -1;          // latest K acknowledgement
    double verify_at_ = -1;      // when to check whether that K restarted the code
    double t_first_ = -1;        // first sample time (when no K was seen)
    double next_fit_ = 0;
    int bad_windows_ = 0, fits_ = 0, steps_ = 0, step_run_ = 0;
    std::deque<TSample> samples_;
    struct Boundary {
        long long k;
        double m;          // exposure-time coordinate of slot edge k for the middle image row
        double r;          // the window's readout
        double cov[3];     // var_m, cov_mr, var_r
    };
    void refit_line();
    std::vector<Boundary> bounds_;
};

}  // namespace live
