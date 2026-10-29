// prph::OnsetDetector -- port of tempo.OnsetDetector (ESP32 plan task 8): spectral flux over 20-2000 Hz with an adaptive
// threshold, one frame late. The tempo tracker (task 16) and the Listener consume it.
// State lives in OnsetState (its own struct, no heap); every constant is from prph_constants.h (prph::tempo).
//
// Per analysis frame:  strength = det.step(analyzer.spectrum(), dt);   // > 0 only on the frame an onset is *reported*
//   if (strength > 0) { det.last_time() = the onset's time (one frame before now()), det.rise() = dB out of the dip }
// The tracker's per-frame feeds map to:  onset = strength;  now = det.now();  last_time = det.last_time() (only meaningful
// when strength > 0);  rise = det.rise() (only when strength > 0; NaN until measurable);  flux = det.flux() (every frame).
//
// Time: the clock is the Python's, a float64 sum of the dt values (pass the Python's dt, 1 / analysis_hz as a double: Core
// does), and the history, the onset times and the window tests are kept and decided in double exactly as the Python does
// them, so a window edge that falls on a frame edge (the 0.54 s history is 27 frames at 50 Hz; the Python's roundoff keeps
// 27 or 28 from one step to the next) goes the Python's way. now(), last_time() and time_at() hand them on as floats, the
// float32 rounding of the Python's values (the tracker's parity regime). dt must be >= ~8 ms (the rings hold 64 and 32).
#pragma once

#include <cstddef>

namespace prph {

constexpr int kOnsetMaxBins = 128;     // bins inside [lo_hz, hi_hz): 92 at 22050 Hz / 1024
constexpr int kOnsetHistCap = 64;      // flux history ring (28 used at 50 Hz); power of two
constexpr int kOnsetTimesCap = 64;     // onsets remembered (WINDOW_S = 8 s at MIN_IOI_S = 0.15 s -> <= 54); power of two
constexpr int kOnsetLevelsCap = 32;    // band-level ring for the rise (8 used at 50 Hz); power of two

struct OnsetState {
    float prev[kOnsetMaxBins];         // previous frame's log1p(FLUX_GAIN * magnitude) over the band
    bool has_prev;
    int bin_lo, bin_hi;                // the band: bins [bin_lo, bin_hi)
    double hist_t[kOnsetHistCap];      // (time, flux) of the last THR_SPAN_S + 2 dt, ring
    float hist_f[kOnsetHistCap];
    int hist_head, hist_n;             // oldest slot, count
    float levels[kOnsetLevelsCap];     // the band's dB per frame, ring
    int lev_head, lev_n;
    double times_t[kOnsetTimesCap];    // (time, strength) of the onsets of the last WINDOW_S, ring
    float times_s[kOnsetTimesCap];
    int times_head, times_n;
    float peak;                        // slow running max of the onsets' flux
    double now;                        // the Python's float64 sum of dt
    double last_time;                  // when the latest onset happened (-inf before the first)
    float rise;                        // dB the latest onset rose out of the dip before it (NaN: none measured)
    float flux;                        // this frame's spectral flux, peak or not
};

class OnsetDetector {
public:
    // rate Hz and window (FFT size) pick the band's bins as np.fft.rfftfreq does; resets the state.
    void init(float rate, int window);
    void init(float rate, int window, float lo_hz, float hi_hz);

    // Advance one frame of dt seconds on a window/2+1 magnitude spectrum; returns the strength (0..1) of an onset found
    // now (stamped with the previous frame's time), else 0. No allocation.
    float step(const float* spectrum, double dt);

    // Move the clock and every time it holds back by `s` seconds (Core's clock rebase; a power of two, so the
    // subtraction is exact). Only differences of times are ever read, so nothing it computes changes.
    void rebase(float s);

    float now() const { return static_cast<float>(s_.now); }
    float last_time() const { return static_cast<float>(s_.last_time); }
    float rise() const { return s_.rise; }
    float flux() const { return s_.flux; }
    // The onsets of the last WINDOW_S, oldest first (tempo.OnsetDetector.times).
    int times_count() const { return s_.times_n; }
    float time_at(int i) const { return static_cast<float>(s_.times_t[(s_.times_head + i) & (kOnsetTimesCap - 1)]); }
    float strength_at(int i) const { return s_.times_s[(s_.times_head + i) & (kOnsetTimesCap - 1)]; }
    const OnsetState& state() const { return s_; }

private:
    OnsetState s_;
};

}  // namespace prph
