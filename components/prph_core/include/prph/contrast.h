// prph::Contrast -- port of tempo.Contrast (ESP32 plan task 10), on the Analyzer's 513-bin magnitude spectrum at 22.05 kHz /
// 1024: per band, how far it stands out over its own last ~20 s, 0..1 and smoothed. (Its Crash half went at M3b: a cymbal is
// an event that rings, events.h.) Bands are masks on the bin frequencies.
//
// The state lives in its own struct (ContrastState). Per analysis step, after Analyzer::step:
// contrast.step(spectrum, rms_db, dt). No allocation; expf/sqrtf only.
#pragma once

#include "prph/analyzer.h"

namespace prph {

struct ContrastState {
    int lo[kAnalyzerBands], hi[kAnalyzerBands];   // CONTRAST_BANDS bins [lo, hi)
    bool primed;                                  // _slow is not None
    float slow[kAnalyzerBands];
    float now[kAnalyzerBands];
    float age;
    float lift[kAnalyzerBands];
};

class Contrast {
public:
    void init(float rate);
    // tempo.Contrast.step: per band, how far it stands out over its own last ~20 s, 0..1, smoothed.
    void step(const float* spectrum, float rms_db, float dt);
    const float* lift() const { return s_.lift; }
    const ContrastState& state() const { return s_; }

private:
    ContrastState s_;
};

}  // namespace prph
