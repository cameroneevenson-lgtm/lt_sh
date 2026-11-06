// prph::Contrast -- port of tempo.Contrast (ESP32 plan task 10), on the bank's readout (M4): per band, how far it stands
// out over its own last ~20 s, 0..1 and smoothed. (Its Crash half went at M3b: a cymbal is an event that rings, events.h.)
// Bands are masks on the bank's bin centres; a band's energy is the square root of its bins' mean power.
//
// The state lives in its own struct (ContrastState). Per analysis step: contrast.step(spec, dt), reading the readout's
// mag and rms_db. No allocation; expf/sqrtf only.
#pragma once

#include "prph/analyzer.h"
#include "prph/resonator.h"

namespace prph {

struct ContrastState {
    int lo[kAnalyzerBands], hi[kAnalyzerBands];   // CONTRAST_BANDS bank bins [lo, hi)
    bool primed;                                  // _slow is not None
    float slow[kAnalyzerBands];
    float now[kAnalyzerBands];
    float age;
    float lift[kAnalyzerBands];
};

class Contrast {
public:
    void init(float rate);   // `rate` unused since M4 (the bank's centres are the same at every rate)
    // tempo.Contrast.step: per band, how far it stands out over its own last ~20 s, 0..1, smoothed.
    void step(const ResSpectrum& spec, float dt);
    const float* lift() const { return s_.lift; }
    const ContrastState& state() const { return s_; }

private:
    ContrastState s_;
};

}  // namespace prph
