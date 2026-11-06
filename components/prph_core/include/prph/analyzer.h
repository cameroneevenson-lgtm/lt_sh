// prph::Analyzer -- port of light_show.Analyzer: the 3 band levels and the beat pulse from the hop's bank readout (M4:
// each band the square root of its bins' mean power, over the bins of light_show.BANDS), rms_db the readout's. State lives
// in AnalyzerState (its own struct).
//
// Per analysis step:  step(spec, dt)  ->  read the accessors. The samples go to the bank (Core::feed), never here.
#pragma once

#include "prph/resonator.h"

namespace prph {

constexpr int kAnalyzerBands = 3;  // bass, mid, treble (light_show.BANDS)

struct AnalyzerState {
    int band_lo[kAnalyzerBands];    // first bank bin of each band (centre >= lo) ...
    int band_hi[kAnalyzerBands];    // ... one past its last (centre < hi): bins of ResSpectrum.mag
    float peaks[kAnalyzerBands];
    float levels[kAnalyzerBands];
    float beat;
    float bass_avg;
    float since_beat;
    float rms_db;                   // the readout's (ResSpectrum.rms_db, the last two hops)
};

class Analyzer {
public:
    // rate: sample rate in Hz (22050 on the device). Builds the bands' bank bin ranges, resets the state.
    void init(float rate);

    // Advance dt seconds (light_show.Analyzer.step): the levels and the beat from the hop's bank readout `spec` (its mag
    // and rms_db).
    void step(const ResSpectrum& spec, float dt);

    // Read-only accessors.
    const float* levels() const { return s_.levels; }      // kAnalyzerBands values, 0..1
    float beat() const { return s_.beat; }
    float rms_db() const { return s_.rms_db; }             // the readout's
    float rate() const { return rate_; }
    const AnalyzerState& state() const { return s_; }

private:
    AnalyzerState s_;
    float rate_ = 22050.0f;
};

}  // namespace prph
