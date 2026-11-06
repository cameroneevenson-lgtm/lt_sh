// prph::OnsetDetector -- port of tempo.OnsetDetector (M4; ESP32 plan task 8 was the flux peak-picker it replaces): the tempo's
// onsets, when from the event detector's strikes (events.h), how strong from the bank's spectral flux over the band (the
// mean positive log1p rise of the bank's bins FLUX_LO_HZ..FLUX_HI_HZ, each frame).
//
// A strike times an onset when its span's bottom edge on the strip is under x_of_hz(FLUX_HI_HZ) and it is at least
// ONSET_MIN_STRENGTH strong; it is placed on the frame it peaked in (its age in whole frames back; frames are counted, and a
// frame's time is the one the ring holds for it). The strikes from the first one at least MIN_IOI_S after the last onset to
// MIN_IOI_S after it are one onset, at the frame of the weightiest (strength x width; the first if tied), gathered for
// round(ONSET_GATHER_S / dt) frames from its first or until a later strike passes it, and judged once the frame after its
// last strike's is in: its flux, summed from its first strike's frame to the frame after its last's, must be over the
// threshold at its first frame (FLUX_RATIO x the median flux of the last THR_SPAN_S + FLUX_FLOOR) and its first strike's
// frame number must be at least THR_SPAN_S / dt rounded up; its strength is that flux against the running peak of the
// onsets' flux (PEAK_TAU_S). rise() is the dip at the onset in the band's level, breadth() the detector's breadth on the
// frame after the onset's (the Mood's), flux() this frame's flux. State lives in OnsetState (no heap); every constant is
// from prph_constants.h (prph::tempo).
//
// Per analysis frame, after Events::step on the same readout:
//   strength = det.step(spec, events, dt);   // > 0 only on the frame an onset is *reported*
//   if (strength > 0) { det.last_time() = the onset's time, det.rise() = its dip in dB }
// The tracker's per-frame feeds map to:  onset = strength;  now = det.now();  last_time = det.last_time() (only meaningful
// when strength > 0);  rise = det.rise() (only when strength > 0; NaN until measurable);  flux = det.flux() (every frame).
//
// Time: the clock is the Python's, a float64 sum of the dt values (pass the Python's dt, 1 / analysis_hz as a double: Core
// does), and the onset times, the rings and the window tests are kept and decided in double exactly as the Python does
// them. now(), last_time() and time_at() hand them on as floats. dt must be >= ~8 ms (the rings hold 64).
#pragma once

#include <cstddef>
#include <cstdint>

#include "prph/events.h"
#include "prph/resonator.h"

namespace prph {

constexpr int kOnsetMaxBins = kResBins;    // bank bins inside [lo_hz, hi_hz): 67 at FLUX_LO_HZ..FLUX_HI_HZ
constexpr int kOnsetHistCap = 64;          // flux history (THR_SPAN_S + 2 dt: 28 at 50 Hz); power of two
constexpr int kOnsetTimesCap = 64;         // onsets remembered (WINDOW_S = 8 s at MIN_IOI_S = 0.15 s -> <= 54); power of two
constexpr int kOnsetFramesCap = 64;        // per-frame ring (2 MIN_IOI_S + ARTIC_DIP_S + 2 dt: 23 at 50 Hz); power of two
constexpr int kOnsetDoneCap = 8;           // onsets gathered, waiting for the frame after theirs

struct OnsetState {
    float prev[kOnsetMaxBins];         // previous frame's log1p(FLUX_GAIN * magnitude) over the band
    bool has_prev;
    int bin_lo, bin_hi;                // the band: bank bins [bin_lo, bin_hi)
    float x_hi;                        // x_of_hz(hi_hz): a strike counts when its span's bottom edge is under it
    double sub_s;                      // the event detector's sub-block (s): the grid its strikes' ages are on
    double hist_t[kOnsetHistCap];      // (time, flux) of the last THR_SPAN_S + 2 dt, ring
    float hist_f[kOnsetHistCap];
    int hist_head, hist_n;
    double fr_t[kOnsetFramesCap];      // per frame: time, the band's dB, the detector's breadth, flux, the threshold; ring
    float fr_level[kOnsetFramesCap];
    float fr_breadth[kOnsetFramesCap];
    float fr_flux[kOnsetFramesCap];
    float fr_thr[kOnsetFramesCap];
    int fr_head, fr_n;
    double times_t[kOnsetTimesCap];    // (time, strength) of the onsets of the last WINDOW_S, ring
    float times_s[kOnsetTimesCap];
    int times_head, times_n;
    bool open;                         // the onset being gathered: its first strike's frame and time, the weightiest's
    int64_t open_first, open_best, open_last;   // frame and time, its weight, its last strike's frame
    double open_first_t, open_best_t;
    float open_top;
    int64_t done_first[kOnsetDoneCap];  // the onsets gathered (first, weightiest, last frames), oldest first
    int64_t done_best[kOnsetDoneCap];
    int64_t done_last[kOnsetDoneCap];
    int done_n;
    int64_t n;                         // frames taken (the newest frame's number; frames count from 1)
    double dt;                         // the last frame's dt
    float peak;                        // slow running max of the onsets' flux
    double now;                        // the Python's float64 sum of dt
    double last_time;                  // when the latest onset happened (-inf before the first)
    float rise;                        // the dip at the latest onset, dB (NaN: none measured)
    float breadth;                     // the detector's breadth on the frame after the latest onset's
    float flux;                        // this frame's spectral flux over the band
};

class OnsetDetector {
public:
    // The band's bank bins (centres in [lo_hz, hi_hz), the same at every rate) and the strikes' grid at `rate`; resets the
    // state. False for a rate the bank refuses (resonator.design raises).
    bool init(float rate);
    bool init(float rate, float lo_hz, float hi_hz);

    // One frame of dt seconds: the readout (its mag), the frame's events with their spans' bottom edges (Events::span_lo, in
    // the events' order; top-ups are skipped) and its breadth. Returns the strength (0..1) of an onset reported now, else 0.
    // No allocation.
    float step(const ResSpectrum& spec, const Event* events, const float* span_lo, int n_events, float breadth, double dt);
    float step(const ResSpectrum& spec, const Events& ev, double dt) {
        return step(spec, ev.state().out, ev.state().span_lo, ev.n_events(), ev.breadth(), dt);
    }

    // Move the clock and every time it holds back by `s` seconds (Core's clock rebase; a power of two, so the
    // subtraction is exact). Only differences of times are ever read, so nothing it computes changes.
    void rebase(float s);

    float now() const { return static_cast<float>(s_.now); }
    float last_time() const { return static_cast<float>(s_.last_time); }
    float rise() const { return s_.rise; }
    float breadth() const { return s_.breadth; }
    float flux() const { return s_.flux; }
    // The onsets of the last WINDOW_S, oldest first (tempo.OnsetDetector.times).
    int times_count() const { return s_.times_n; }
    float time_at(int i) const { return static_cast<float>(s_.times_t[(s_.times_head + i) & (kOnsetTimesCap - 1)]); }
    float strength_at(int i) const { return s_.times_s[(s_.times_head + i) & (kOnsetTimesCap - 1)]; }
    const OnsetState& state() const { return s_; }

private:
    float judge();
    float dip(double t1) const;
    void push_done();
    double frame_time(int64_t f) const;     // frame f's time as the ring holds it (-inf for a frame no longer held)
    OnsetState s_;
};

}  // namespace prph
