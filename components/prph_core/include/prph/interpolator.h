// prph::Interpolator -- Features between two analyses: 25 Hz analysis, 50 fps draw. Port of
// prph_strk/interpolator.py (the per-field rules are documented there; this header keeps the same names).
// Also prph::frames_spanning, the port of prph_strk/wled_types.frames_spanning (the frame count a span covers).
#pragma once

#include <cmath>

#include "prph/features.h"
#include "prph_constants.h"

namespace prph {

// wled_types.frames_spanning: the fewest analysis frames, frame_s apart, that cover span_s (at least one).
inline int frames_spanning(float span_s, float frame_s = wled_types::TUNED_DT_S) {
    const float n = std::ceil(span_s / frame_s - 1e-5f);
    return n < 1.0f ? 1 : static_cast<int>(n);
}

class Interpolator {
public:
    // analysis_s and draw_s: the two steps (0.04 and 0.02 on the device). Mirrors Interpolator(analysis_s, draw_s).
    explicit Interpolator(float analysis_s = 0.04f, float draw_s = 0.02f);

    // Each analysis's Features at its time (the same clock as at()).
    void push(float t, const Features& f);

    // The Features to draw at time t (t at or after the latest push). Returns false, and leaves out untouched, before
    // the first push. The first draw on an analysis delivers its events (ticks, echoes, onset, kick, and the wide hit with its
    // sparks); later draws on it leave them empty. swarm and the other STEP fields take the latest analysis as it is.
    bool at(float t, Features& out);

    // Move its clock back by `s` seconds (Core's show-time rebase): the analysis times it holds and their Features.t.
    void rebase(float s);

private:
    float analysis_s_;
    float draw_s_;
    Features prev_;
    Features cur_;
    float cur_t_ = 0.0f;
    bool have_ = false;
    bool delivered_ = false;  // the latest analysis's events have been drawn
};

}  // namespace prph
