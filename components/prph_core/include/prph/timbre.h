// prph::TimbreMeter -- port of timbre.TimbreMeter (what kind of sound it is): the harmonic/percussive split by median
// filtering, perc_share, the bass/mid/treble pulses and perceived levels, the key chroma and its tonal (clarity) on the circle
// of fifths, the spectral centroid, and chroma_now from the harmonic part's spectral peaks.
//
// On the 513-bin spectrum of the 1024-point FFT (prph::Analyzer::spectrum()). `bands` is the same dial as the Python's:
// N > 0 runs the two medians on N log-spaced bands from HPSS_BANDS_LO_HZ to the top (the empty ones dropped: 77 of 96
// remain at 22.05 kHz) with the masks interpolated back to the bins on log frequency; 0 runs them on every bin (the
// Python's bands=None). Everything after the masks reads bins either way.
//
// The harmonic median's history (hpss_frames x width floats; width = the bands that hold a bin, or the bins) is the
// caller's: history_capacity() says how many floats to give init(). Nothing allocates; step() touches only the state.
#pragma once

#include <cstddef>

#include "prph/analyzer.h"

namespace prph {

constexpr int kTimbreBins = kAnalyzerBins;  // 513: the spectrum the meter reads (window 1024)
constexpr int kTimbreMaxBands = 128;        // the plan's dial range is 64-128
constexpr int kTimbreMaxFrames = 32;        // the harmonic median's history (17 at 50 Hz, 9 at 25 Hz)
constexpr int kTimbreLevelBands = 3;

// TimbreMeter's default `level_bands` argument (a default argument, so not in prph_constants.h): bass, mid, treble, Hz.
inline constexpr float kTimbreLevelBandsHz[kTimbreLevelBands][2] = {{20.0f, 150.0f}, {150.0f, 2000.0f}, {2000.0f, 12000.0f}};

// wled_types.frames_spanning(timbre.HPSS_TIME_S, frame_s): the harmonic median's frame count at this analysis step.
int timbre_hpss_frames(float frame_s);

// One frame's Timbre tuple. `percussive` points into the meter (kTimbreBins floats, valid until the next step()).
struct TimbreFrame {
    const float* percussive;
    float perc_share;
    float pulse[kTimbreLevelBands];
    float tonal;           // how clearly there is a harmonic centre on the circle of fifths (HarmonyTracker's input)
    float centroid;
    float levels[kTimbreLevelBands];
    float chroma[12];      // the eased chroma `tonal` is drawn from, chromatic order (C = 0)
    float chroma_now[12];  // this frame's peak chroma from HARMONY_LO_HZ up, sums to 1 (zeros when silent)
};

struct TimbreState {
    // layout (init)
    int bands;                        // 0 = bins
    int n_bands;                      // the bands that hold a bin (bands > 0)
    int width;                        // the history's row: n_bands or top
    int top;                          // bins below HPSS_MAX_HZ
    int hpss_frames;
    unsigned char band_of[kTimbreBins];  // the band each bin averages into (renumbered 0 .. n_bands - 1)
    float band_bins[kTimbreMaxBands];    // bins per band
    short mask_lo[kTimbreBins];          // each bin's lower band centre ...
    float mask_w[kTimbreBins];           // ... and its place towards the next one, 0..1
    int level_lo[kTimbreLevelBands];     // each level band's bins: lo .. hi - 1
    int level_hi[kTimbreLevelBands];
    int chroma_lo, chroma_hi;            // the key chroma's bins: chroma_lo .. chroma_hi - 1
    signed char pitch_class[kTimbreBins];
    int hz_lo, hz_hi;                    // chroma_now's bins: hz_lo .. hz_hi (inclusive)
    float bin_hz;
    float log_f[kTimbreBins];            // the centroid's log frequency per bin
    float unit[12][2];                   // each pitch class's place on the circle of fifths
    // the harmonic median's history: hpss_frames rows of `width`, a ring (the caller's memory)
    float* history;
    int hist_count, hist_next;
    // scratch, per step
    float band[kTimbreMaxBands];
    float mh[kTimbreMaxBands], mp[kTimbreMaxBands];
    float harmonic[kTimbreBins];
    float percussive[kTimbreBins];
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
    // Floats of history init() needs at this step and dial (an upper bound before the empty bands are dropped).
    static size_t history_capacity(int hpss_frames, int bands);

    // rate: sample rate (22050 on the device); frame_s: the analysis step (hpss_frames derived from it unless
    // hpss_frames > 0); bands: 0 = bins, else >= 2 log bands. history: >= history_capacity() floats, kept alive by the
    // caller. level_bands: kTimbreLevelBands {lo, hi} Hz. Returns false (and leaves the meter unusable) on a bad
    // configuration: too few/many bands, too long a history, too small a history buffer.
    bool init(float rate, float frame_s, int hpss_frames, int bands, float* history, size_t history_floats,
              const float (*level_bands)[2] = kTimbreLevelBandsHz);

    // timbre.TimbreMeter.step: one frame's magnitude spectrum (kTimbreBins), dt seconds after the last.
    void step(const float* spectrum, float dt, TimbreFrame& out);

    int hpss_frames() const { return s_.hpss_frames; }
    int n_bands() const { return s_.n_bands; }
    const TimbreState& state() const { return s_; }

private:
    void masks(const float* mag);
    void peak_chroma(float* out) const;
    TimbreState s_;
};

}  // namespace prph
