// prph::Analyzer -- port of light_show.Analyzer (the 3 band levels, the beat pulse, the magnitude spectrum, rms_db),
// on a 1024-point FFT at 22.05 kHz, with the optional mic-curve multiply the device applies to the spectrum.
// State lives in AnalyzerState (its own struct); the FFT scratch is the caller's (Buffers.fft_out in place, or Buffers.frame + fft_out).
//
// Per analysis step:  feed(hop samples, already times MIC_GAIN)  ->  step(dt, scratch)  ->  read the accessors.
// spectrum() is the shared, read-only view for the Listener, Contrast and the other consumers: kAnalyzerBins
// magnitudes (|rfft| after the curve), left unchanged by a silent step (Python keeps the last non-silent spectrum).
#pragma once

#include <cstddef>

#include "prph/fft.h"

namespace prph {

constexpr int kAnalyzerWindow = 1024;
constexpr int kAnalyzerBins = RealFft<kAnalyzerWindow>::kBins;  // 513
constexpr int kAnalyzerBands = 3;                               // bass, mid, treble (light_show.BANDS)

// The multiplier at each bin of an fft_size-point FFT at `rate` Hz, from a prph_mic_curve.h-style table: n_bands
// linear multipliers on log-spaced bands lo_hz..hi_hz, interpolated in dB against log frequency between the band
// centres (geometric means) and held flat beyond them. out: fft_size / 2 + 1 floats. Serves the 1024 spectrum (here)
// and the 2048 pitch spectrum (BassWalk / Melody) alike. Run once at init: it calls logf/powf.
void build_mic_curve_bins(const float* curve, int n_bands, float lo_hz, float hi_hz, int fft_size, float rate,
                          float* out);

// FFT scratch, pointing into the caller's buffers (frame >= 1024 floats, work >= RealFft<1024>::kScratchFloats,
// out >= 2 * kAnalyzerBins). May alias Buffers.fft_out in place, or Buffers.frame + fft_out; used only inside step().
struct AnalyzerScratch {
    float* frame;
    float* work;
    float* out;
};

struct AnalyzerState {
    float buf[kAnalyzerWindow];     // the latest 1024 samples, oldest first
    float hann[kAnalyzerWindow];    // np.hanning(1024): the SYMMETRIC window (n / 1023), not Core's periodic one
    float spectrum[kAnalyzerBins];  // |rfft(buf * hann)| x curve, as of the last non-silent step
    const float* curve;             // kAnalyzerBins multipliers, or nullptr for unity (the caller keeps it alive)
    int band_lo[kAnalyzerBands];    // first bin of each band (freq >= lo)
    int band_hi[kAnalyzerBands];    // one past its last bin (freq < hi)
    float peaks[kAnalyzerBands];
    float levels[kAnalyzerBands];
    float beat;
    float bass_avg;
    float since_beat;
    float rms_db;
};

class Analyzer {
public:
    // rate: sample rate in Hz (22050 on the device). Builds the window and band bin ranges, resets the state.
    void init(float rate);
    // Per-bin multipliers applied to the spectrum before the bands read it; nullptr = unity (the default).
    void set_curve(const float* bins513) { s_.curve = bins513; }

    // light_show.Analyzer.feed: n new samples (already scaled by the mic gain); keeps the latest 1024.
    void feed(const float* samples, size_t n);
    // Advance dt seconds from the latest window (light_show.Analyzer.step).
    void step(float dt, const AnalyzerScratch& scratch);

    // Read-only accessors.
    const float* spectrum() const { return s_.spectrum; }  // kAnalyzerBins magnitudes
    const float* levels() const { return s_.levels; }      // kAnalyzerBands values, 0..1
    float beat() const { return s_.beat; }
    float rms_db() const { return s_.rms_db; }
    float rate() const { return rate_; }
    const AnalyzerState& state() const { return s_; }
    // Its FFT (the twiddles), for another 1024-point spectrum on the same scratch (Core's silence gate).
    const RealFft<kAnalyzerWindow>& fft() const { return fft_; }

private:
    AnalyzerState s_;
    RealFft<kAnalyzerWindow> fft_;
    float rate_ = 22050.0f;
};

}  // namespace prph
