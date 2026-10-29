// prph::Crash and prph::Contrast -- ports of tempo.Crash and tempo.Contrast (ESP32 plan task 10), on the Analyzer's
// 513-bin magnitude spectrum at 22.05 kHz / 1024. Bands are masks on the bin frequencies, so the ones that reach past
// the 11.025 kHz Nyquist (CRASH_BAND 6-12 kHz, CRASH_AIR_BAND 10-16 kHz) are clipped to the bins present, as the Python
// profile does at this rate (the air test keeps its 47 bins; no tuning).
//
// Each state lives in its own struct (CrashState, ContrastState); the integration task embeds them in Buffers/Core.
// Per analysis step, after Analyzer::step:  crash.step(spectrum, dt)  and  contrast.step(spectrum, rms_db, dt).
// No allocation; logf/expf/sqrtf only. Timers are float sums of dt where Python's are doubles: a threshold the sum
// reaches exactly in Python (0.1 s = 5 frames at 50 Hz, 0.12 s = 3 frames at 25 Hz) is compared with a small slack, so
// the frame count that trips it is Python's.
#pragma once

#include "prph/analyzer.h"

namespace prph {

constexpr int kCrashRingMax = 160;    // CRASH_BASE_S / dt frames: 75 at 25 Hz, 150 at 50 Hz
constexpr int kCrashBeforeMax = 8;    // CRASH_STRIKE_PRE_S / dt frames: 2 at 25 Hz, 5 at 50 Hz

struct CrashState {
    int mask_lo, mask_hi;             // CRASH_BAND bins [lo, hi)
    int air_lo, air_hi;               // CRASH_AIR_BAND
    int sib_lo, sib_hi;               // CRASH_SIB_BAND
    float ring[kCrashRingMax];        // the band's dB over the last CRASH_BASE_S
    float scratch[kCrashRingMax];     // median workspace
    int keep, filled, at;
    float over;
    float before[kCrashBeforeMax];    // the band's dB over the last CRASH_STRIKE_PRE_S, oldest first (circular)
    int before_n, before_at;
    bool strike_on;                   // a struck crash ringing ...
    float strike[4];                  // ... [its dip, how long it has rung, its excess, its peak dB]
    bool event_seen;                  // _event_peak is not None
    float event_peak;
    int event;                        // 0 not told yet, 1 a cymbal (shows), -1 a drum (never shown)
    float since_peak;
    float level;
};

class Crash {
public:
    void init(float rate);
    // tempo.Crash.step: spectrum = kAnalyzerBins magnitudes. Returns level, 0..1.
    float step(const float* spectrum, float dt);
    float level() const { return s_.level; }
    const CrashState& state() const { return s_; }

private:
    bool cymbal(const float* spectrum) const;
    CrashState s_;
};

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
