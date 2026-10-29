// prph::BarTracker -- port of tempo.BarTracker: a causal guess at the bar from the shown phase wrapping and the onsets
// near each beat (Features.bar_pos / bar_conf). The Python TempoTracker runs it after its loop clock (the Kalman clock
// here), as `if bpm <= 0: bars.reset()` then `bars.step(phase, onset_strength, lock)`; Core does the same right after
// TempoTracker::step, which reads nothing back from it. Header-only, fixed size, no allocation.
#pragma once

#include <cmath>

#include "prph_constants.h"

namespace prph {

class BarTracker {
public:
    static constexpr int kBeats = tempo::BAR_BEATS;

    float pos = 0.0f;   // 0..1 through the guessed bar (0 at the guessed downbeat)
    float conf = 0.0f;  // 0..1, how far the heaviest slot stands over the others, times the clock's lock
    int downbeat = 0;
    int index = 0;      // beats counted (mod kBeats) since the clock started

    void reset() { *this = BarTracker(); }

    void step(float phase, float strength, float lock) {
        if (phase < last_ - 0.5f) {  // the clock wrapped: a new beat
            index = (index + 1) % kBeats;
            const float k = std::pow(tempo::BAR_DECAY, 1.0f / static_cast<float>(kBeats));
            for (float& v : score_) v *= k;
        }
        last_ = phase;
        if (strength > 0.0f && (phase <= tempo::BAR_WINDOW || phase >= 1.0f - tempo::BAR_WINDOW)) {
            const int slot = phase <= tempo::BAR_WINDOW ? index : (index + 1) % kBeats;
            score_[slot] += strength;
        }
        int top = 0;  // max(range(beats), key=score): the first of equal maxima
        for (int i = 1; i < kBeats; ++i)
            if (score_[i] > score_[top]) top = i;
        float total = 0.0f;
        for (float v : score_) total += v;
        const float rest = (total - score_[top]) / static_cast<float>(kBeats - 1);
        downbeat = top;
        float contrast;
        if (rest > 1e-9f) {
            contrast = score_[top] / (rest > 1e-9f ? rest : 1e-9f) - 1.0f;
        } else {
            contrast = total > 0.0f ? tempo::BAR_CONTRAST_FULL : 0.0f;
        }
        float c = contrast / tempo::BAR_CONTRAST_FULL;
        c = c < 0.0f ? 0.0f : (c > 1.0f ? 1.0f : c);
        const float enough = total / 2.0f < 1.0f ? total / 2.0f : 1.0f;
        conf = c * enough * lock;
        const int ahead = ((index - top) % kBeats + kBeats) % kBeats;  // Python's % is never negative here
        pos = (static_cast<float>(ahead) + phase) / static_cast<float>(kBeats);
    }

private:
    float score_[kBeats] = {};
    float last_ = 0.0f;
};

}  // namespace prph
