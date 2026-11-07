// prph::TimbreMeter -- port of timbre.TimbreMeter (what kind of sound it is): the harmonic/percussive split by median
// filtering, perc_share, the bass/mid/treble pulses and perceived levels, the key chroma and its tonal (clarity) on the circle
// of fifths, the spectral centroid, and chroma_now from the harmonic part's spectral peaks.
//
// On the resonator bank's readout (ResSpectrum: `mag` and `ifreq` over the kResBins bins, M5): the two medians run on the
// bins, a bin is percussive only as far as it rose over its own recent floor, a band far under the loudest draws no level
// or pulse (LEVEL_FLOOR_DB, PULSE_FLOOR_DB), each chroma bin is placed on the class of its instantaneous frequency where it has one (else its centre's), and the
// centroid weighs each bin by its width in Hz. Under HARMONY_LO_HZ chroma_now takes only the held low notes: a low
// bin's peak counts once it has held, harmonic (LOW_HARMONIC) and steady (its level within LOW_STEP_DB_S x frame_s dB
// a frame), for LOW_HOLD_S (timbre_low_hold_frames), at LOW_WEIGHT, ramped in by their share of the power
// (LOW_SHARE_LO .. LOW_SHARE_HI).
//
// The harmonic median's history (hpss_frames x kTimbreBins floats) is the caller's: history_capacity() says how many floats
// to give init(). Nothing allocates; step() touches only the state.
#pragma once

#include <cstddef>

#include "prph/resonator.h"

namespace prph {

constexpr int kTimbreBins = kResBins;       // 96: the bank's bins the meter reads
constexpr int kTimbreMaxFrames = 32;        // the harmonic median's history (17 at 50 Hz, 9 at 25 Hz)
constexpr int kTimbreLevelBands = 3;
constexpr int kTimbreMaxLowHold = 255;      // the held low notes' runs saturate at low_hold (an unsigned char)

// TimbreMeter's default `level_bands` argument (a default argument, so not in prph_constants.h): bass, mid, treble, Hz.
inline constexpr float kTimbreLevelBandsHz[kTimbreLevelBands][2] = {{20.0f, 150.0f}, {150.0f, 2000.0f}, {2000.0f, 12000.0f}};

// wled_types.frames_spanning(timbre.HPSS_TIME_S, frame_s): the harmonic median's frame count at this analysis step.
int timbre_hpss_frames(float frame_s);
// wled_types.frames_spanning(timbre.LOW_HOLD_S, frame_s): the frames a low note must hold to count in chroma_now.
int timbre_low_hold_frames(float frame_s);

// One frame's Timbre tuple. `percussive` points into the meter (kTimbreBins floats, valid until the next step()).
struct TimbreFrame {
    const float* percussive;
    float perc_share;
    float pulse[kTimbreLevelBands];
    float tonal;           // how clearly there is a harmonic centre on the circle of fifths (HarmonyTracker's input)
    float centroid;
    float levels[kTimbreLevelBands];
    float chroma[12];      // the eased chroma `tonal` is drawn from, chromatic order (C = 0)
    float chroma_now[12];  // this frame's peak chroma from HARMONY_LO_HZ up and the held low notes, sums to 1
                           // (zeros when silent)
};

struct TimbreState {
    // layout (init)
    int top;                             // bins below HPSS_MAX_HZ (all of them)
    int hpss_frames;
    int level_lo[kTimbreLevelBands];     // each level band's bins: lo .. hi - 1
    int level_hi[kTimbreLevelBands];
    int chroma_lo, chroma_hi;            // the key chroma's bins: chroma_lo .. chroma_hi - 1
    signed char pitch_class[kTimbreBins];  // each bin's centre class (where it has no instantaneous frequency)
    int hz_lo, hz_hi;                    // chroma_now's bins: hz_lo .. hz_hi (inclusive) ...
                                         // ... and its held low notes': chroma_lo .. hz_lo - 1
    int low_hold;                        // timbre_low_hold_frames at this step
    float low_step_ratio;                // the steadiness test's level ratio a frame (LOW_STEP_DB_S x frame_s dB)
    float log_f[kTimbreBins];            // the centroid's log frequency per bin ...
    float span[kTimbreBins];             // ... and its weight, the bin's width in Hz (resonator.design's span)
    float unit[12][2];                   // each pitch class's place on the circle of fifths
    // the harmonic median's history: hpss_frames rows of kTimbreBins, a ring (the caller's memory)
    float* history;
    int hist_count, hist_next;
    // scratch, per step
    float harmonic[kTimbreBins];
    float percussive[kTimbreBins];
    float floor[kTimbreBins];            // each bin's HPSS_FLOOR_Q quantile over the history (at most this frame's)
    unsigned char steady[kTimbreBins];   // the low bins: harmonic mask >= LOW_HARMONIC, level within the step ratio
    // the held low notes
    unsigned char low_run[kTimbreBins];  // frames each low bin has been a steady peak in a row, at most low_hold
    float prev_mag[kTimbreBins];         // the last frame's mag
    // eased state
    float chroma[12];
    float centroid;
    float perc_share;
    float pulse[kTimbreLevelBands];
    float pulse_peak[kTimbreLevelBands];
    float level_peak_db[kTimbreLevelBands];
    float levels[kTimbreLevelBands];
};

class TimbreMeter {
public:
    // Floats of history init() needs at this step.
    static size_t history_capacity(int hpss_frames);

    // rate: sample rate (22050 on the device: the bank's design at it); frame_s: the analysis step (hpss_frames derived
    // from it unless hpss_frames > 0). history: >= history_capacity() floats, kept alive by the caller. level_bands: kTimbreLevelBands {lo, hi} Hz. Returns false (and leaves the meter unusable) on a bad
    // configuration: a rate the bank refuses, too long a history, too small a history buffer.
    bool init(float rate, float frame_s, int hpss_frames, float* history, size_t history_floats,
              const float (*level_bands)[2] = kTimbreLevelBandsHz);

    // timbre.TimbreMeter.step: one frame's readout (`mag`, `ifreq`), dt seconds after the last.
    void step(const ResSpectrum& spec, float dt, TimbreFrame& out);

    int hpss_frames() const { return s_.hpss_frames; }
    const TimbreState& state() const { return s_; }

private:
    void masks(const float* mag);
    int bin_class(const float* ifreq, int k) const;
    void peak_chroma(const float* ifreq, float* out);
    TimbreState s_;
};

}  // namespace prph
