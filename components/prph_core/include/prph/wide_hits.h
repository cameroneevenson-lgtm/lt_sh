// prph::WideHits -- port of wide_hits.WideHits (docs/WIDEBAND_HITS_PLAN.md): a hit that lifts the whole spectrum at once,
// heard on its own short Hann window beside the Analyzer and handed to the effects as its centre and partials. The ESP32
// profile runs it at 22.05 kHz on a 512-point window (a power of two: RealFft is radix-2; 43 Hz bins), as
// tools/esp_profile.py builds it (WideHits(22050, 512), or CurvedWideHits with the curve at the 512-point bins).
//
// Per analysis frame:  hits.step(mono chunk, n, scratch, hit)   (the chunk already times MIC_GAIN, any length). One
// sub-step runs for each 10 ms (220 samples) of new samples, the remainder carried, so 0..n/220+1 of them a call; the
// strongest hit among them comes back (true), as the Python returns a WideHit or None. No heap after init; the FFT
// scratch is the caller's (Buffers.fft_out in place, or Buffers.frame + fft_out may be passed: used only inside step()).
#pragma once

#include <cstddef>
#include <cstdint>

#include "prph/fft.h"
#include "prph_constants.h"

namespace prph {

constexpr int kWideWindow = 512;
constexpr int kWideBins = RealFft<kWideWindow>::kBins;       // 257
constexpr int kWideMaxSel = kWideBins - 1;                   // bins 40 Hz .. 16 kHz: 1..256 at 22.05 kHz
constexpr int kWideMaxBands = wide_hits::WIDE_BANDS;         // the populated bands never exceed the 24 geomspace bands
constexpr int kWideMaxSpan = 128;                            // energies kept: frames_spanning(1 s, 220 / 22050) = 101
constexpr int kWideMaxPartials = wide_hits::WIDE_MAX_PARTIALS;

// FFT scratch, pointing into the caller's buffers (frame >= 512 floats, work >= RealFft<512>::kScratchFloats,
// out >= 2 * kWideBins).
struct WideScratch {
    float* frame;
    float* work;
    float* out;
};

// One wideband hit: strength 0..1, its centre along the strip, its partials as (x, strength) strongest first, the
// centre in Hz and the share of bands that rose.
struct WideHit {
    float strength;
    float x_centre;
    int n_partials;
    float partial_x[kWideMaxPartials];
    float partial_strength[kWideMaxPartials];
    float fc_hz;
    float share;
};

// One sub-step's reading, kept for the two after it (an event is judged a sub-step late).
struct WideSub {
    int n;                            // the sub-step's number
    float energy;                     // the populated bands' mean log rise
    float share;                      // the share of the populated bands rising
    float span;                       // octaves from the lowest rising band to the highest
    float top;                        // the highest rising band's centre, Hz (0 when none rise)
    int n_rising;
    float bands[kWideMaxBands];       // each populated band's mean log rise ...
    uint8_t rising[kWideMaxBands];    // ... and whether it rose (past WIDE_BAND_RISE, not masked)
    float lin_rise[kWideMaxSel];      // the bins' linear rise
};

struct WideHitsState {
    int window, hop;                  // 512, round(rate x WIDE_HOP_S) = 220
    int n_sel;                        // bins in WIDE_LO_HZ .. WIDE_HI_HZ (256)
    int first_bin;                    // the first of them (1)
    int n_bands;                      // populated bands (21)
    int span_steps, gap_steps;        // frames_spanning(WIDE_SPAN_S / WIDE_GAP_S, hop / rate): 101 and 10
    float peak_decay;                 // exp(-hop_s / WIDE_PEAK_TAU_S)
    const float* curve;               // kWideBins multipliers (build_mic_curve_bins at 512), or nullptr for unity

    float buf[kWideWindow];           // the latest 512 samples, a ring ...
    int head;                         // ... whose oldest sample is at head
    float hann[kWideWindow];          // np.hanning(512): SYMMETRIC (n / 511)
    float freqs[kWideMaxSel];         // the selected bins' frequencies
    int start[kWideMaxBands];         // each populated band's first selected bin ...
    int end[kWideMaxBands];           // ... and one past its last
    float count[kWideMaxBands];
    float centres[kWideMaxBands];     // exp(mean(log(freqs))) of the band's bins
    float log_centres[kWideMaxBands];

    float prev[kWideMaxSel];          // the previous sub-step's log1p(FLUX_GAIN x magnitude) ...
    float prev_mag[kWideMaxSel];      // ... and magnitude
    bool has_prev;
    float energies[kWideMaxSpan];     // the last span_steps sub-step energies: a ring (oldest at e_head)
    int e_head, e_count;
    WideSub subs[3];                  // the last three readings, a ring (oldest at s_head)
    int s_head, s_count;
    int carry;                        // samples since the last sub-step
    int last;                         // the sub-step of the last counted event
    float peak;                       // the running peak (lifts only on a counted event)
    int steps;                        // sub-steps run so far
    int events;                       // counted events so far
};

class WideHits {
public:
    // rate: the sample rate in Hz (22050). Builds the window, the bins and the bands, and resets the state. The mic
    // curve survives an init only through set_curve() afterwards.
    void init(float rate);
    // Per-bin multipliers applied to the magnitude before the bands read it; nullptr = unity (the caller keeps it alive).
    void set_curve(const float* bins257) { s_.curve = bins257; }

    // wide_hits.WideHits.step: n new samples (already times the mic gain). True with the strongest hit of this chunk's
    // sub-steps (the first of equals), false when there was none.
    bool step(const float* samples, size_t n, const WideScratch& scratch, WideHit& out);

    int populated() const { return s_.n_bands; }
    int steps() const { return s_.steps; }
    int events() const { return s_.events; }
    float peak() const { return s_.peak; }
    const WideHitsState& state() const { return s_; }
    // The latest sub-step's reading (energy, share, span), or nullptr before the first.
    const WideSub* last_sub() const;

private:
    bool sub_step(const WideScratch& scratch, WideHit& out);
    void read(const WideScratch& scratch, WideSub& sub);
    void build_hit(const WideSub& cand, float strength, WideHit& out) const;

    WideHitsState s_;
    RealFft<kWideWindow> fft_;
};

}  // namespace prph
