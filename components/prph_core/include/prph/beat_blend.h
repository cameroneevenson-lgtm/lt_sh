// prph::BeatBlend -- port of tempo.BeatBlend (the superimposed beats; Config::beat_blend). W2 landed the contract and a
// neutral stub; W4 fills the body. It needs only the Kalman clock's state and the tracker's votes (TempoTracker::up/down).
// `now` is the tracker's rebased float clock: rebase_time moves it with the others (Core::rebase_analysis_clock).
#pragma once

#include "prph/features.h"
#include "prph/kalman.h"

namespace prph {

constexpr int kBlendReadings = 5;   // ON, OFF, DOUBLE, HALF_EVEN, HALF_ODD; Features' kMaxBeats (8) holds them
static_assert(kMaxBeats >= kBlendReadings, "Features.beats must hold every blend reading");

struct BeatBlendState {
    float w[kBlendReadings];   // the readings' weights
    bool has_now;              // Python _now is not None
    float now;
    float catch_;              // 1 right after the grid moved, decaying (CLOCK_SLEW_S), floored at 1e-3
};

class BeatBlend {
public:
    void init();
    // One frame (BeatBlend.step(bpm, clock, up, down, now)): fills beats[0..n) with (bpm * MULTIPLE, phase, w / total),
    // only w >= BLEND_MIN, in the Python's order; returns n (0 while bpm <= 0). `beats` has kMaxBeats rows.
    int step(float bpm, const KalmanState& clock, float up, float down, float now, float (*beats)[3]);
    void rebase_time(float s) {
        if (st_.has_now) st_.now -= s;
    }
    const BeatBlendState& state() const { return st_; }

private:
    BeatBlendState st_{};
};

}  // namespace prph
