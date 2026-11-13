// prph::Resonators -- port of prph_strk/resonator.py's Resonators (docs/RESONATOR_PLAN.md 1.1-1.7): the multirate c2z
// resonator bank that replaces the show's three FFTs. float32 throughout; the design is computed in double at init and
// rounded once to float, as the Python rounds its float64 design once to float32.
//
// The bank (resonator.py's module docstring, both sides exactly this):
//  - a counter of input samples since restart(); stage m's sample j is made when input sample j 2^m arrives. The
//    decimator from stage m-1 runs stage m-1's odd-indexed samples through its branch 1 (held) and on each even-indexed
//    one runs branch 0 and outputs (branch 0 + the held branch 1) / 2. A branch is two allpass sections in turn, each
//    y = c (x - y_prev) + x_prev at the output rate (RES_HALFBAND: branch 0 the 1st and 3rd, branch 1 the 2nd and 4th);
//  - a bin at stage m: a = p a + g u, y = p y + a, u the stage's sample (or on the DC-zero bins its difference from the
//    stage's previous sample, g then carrying the zero's gain at the centre);
//  - read() covers every stage sample made since the previous read: mag = RES_MAG_SCALE x gain x curve x sqrt(mean |y|^2)
//    (a bin with none keeps its last), ifreq = atan2(Im s (1 + rho), Re s (1 - rho)) fs_m / 2 pi on the IF bins with
//    s = sum y[n] conj(y[n-1]) (0 when s is exactly 0; NaN off the IF bins), rms_db from the raw samples' power over
//    this read and the one before, times gain; sub = every sub-block (sub_len input samples on a grid from restart())
//    completed since the previous read, each band the mean of its bins' mag-scaled mean power;
//  - the flush at the end of each read: a bin whose a and y both have |.|^2 under RES_FLUSH is zeroed, and so is every
//    decimator value (a section's previous input or output, a held branch output) whose square is under it.
//
// Per hop:  feed(raw samples, any chunking; the gain and the curve live in the readout)  ->  read(out).
// The cost is in feed(): one update per bin per sample of its stage (Core times it as kStFeedBank).
//
// RAM: the bank holds only what its loop and readout read (the design table is built bin by bin at init and dropped; the
// IF state is sized to the IF bins), and a read's sub-blocks stay in the bank's ring, which ResSpectrum points at.
#pragma once

#include <cstddef>
#include <cstdint>

#include "prph_constants.h"

namespace prph {

constexpr int kResBins = resonator::RES_BINS;                                   // what the consumers read
constexpr int kResAirBins = resonator::RES_AIR_BINS;
constexpr int kResMaxBins = resonator::RES_BINS + resonator::RES_AIR_BINS;      // with the air bins (44.1 / 48 kHz)
constexpr int kResMaxStages = 5;                                                // 48 kHz: four decimators
constexpr int kResSubBands = resonator::RES_SUB_BANDS;
constexpr int kResMaxSub = 18;  // sub-blocks one read hands on (a 25 Hz analysis at 22.05 kHz); past it, the latest
// The IF bins (RES_IF_LO_HZ..RES_IF_HI_HZ) are one run of bins, the same at every rate (the centres do not depend on
// it); Resonators::init refuses a design with more.
constexpr int kResIfBins = 56;

// The design table at one rate (resonator.design), float. Bins are in frequency order; stage m's are [stage_lo, stage_hi).
// The tests and tools hold one; the bank does not (see RAM above).
struct ResDesign {
    int rate = 0, hop = 0, n_stages = 0, n_sub = 0, sub_len = 0, n_air = 0, n_bins = 0;
    float f[kResMaxBins];
    int stage[kResMaxBins];
    float fs[kResMaxBins];          // the stage's rate
    float p_re[kResMaxBins];        // the pole (both of the cascade's)
    float p_im[kResMaxBins];
    float g[kResMaxBins];           // the cascade's input gain: (1 - r)^2, times the DC zero's 1 / |1 - e^{-iw}| on its bins
    float rho[kResMaxBins];         // the IF's real-input image correction at the centre
    bool dc_zero[kResMaxBins];
    bool if_bin[kResMaxBins];
    int sub_band[kResMaxBins];      // -1 for none
    int stage_lo[kResMaxStages];
    int stage_hi[kResMaxStages];
    float halfband[4];              // RES_HALFBAND
};

// resonator.design(rate): false for a rate it refuses (the hop not whole samples, or the Nyquist at or under RES_HI_HZ).
bool res_design(int rate, ResDesign& d);
// Bin k's centre in Hz, ResDesign.f[k] (the same at every rate).
float res_bin_hz(int k);

// What the event detector's band table reads of the design, without the whole ResDesign table (4 kB) on a stack: the
// design's integers at one rate (resonator.design's hop, n_stages, n_sub, sub_len, n_air, bins) ...
struct ResLayout {
    int hop = 0, n_stages = 0, n_sub = 0, sub_len = 0, n_air = 0, n_bins = 0;
};
bool res_layout(int rate, ResLayout& out);
// ... and one bin's numbers in double (Design.f, .stage, .sub_band, .delay_s); false for a refused rate or a bin out of range.
struct ResBinInfo {
    double hz, delay_s;
    int stage, sub_band;
};
bool res_bin_info(int rate, int k, ResBinInfo& out);

// A prph_mic_curve.h-style table (n_bands linear multipliers on log bands lo..hi) at the n frequencies hz: in dB against
// log frequency between the band centres, flat beyond them. Run once at init.
void mic_curve_at(const float* curve, int n_bands, float lo_hz, float hi_hz, const float* hz, int n, float* out);

// One read (resonator.Spectrum).
struct ResSpectrum {
    float mag[kResBins];
    float ifreq[kResBins];                  // Hz on the IF bins, NaN elsewhere
    float rms_db;
    // n_sub sub-blocks in time order. They stay in the bank's ring (held once, not copied): valid, and writable, until
    // the bank's next feed() or restart().
    float (*sub)[kResSubBands];
    int n_sub;
    float air[kResAirBins];                 // n_air of them (0 at 22.05 kHz)
    int n_air;
};

class Resonators {
public:
    // The bank at `rate` with `curve` (n_bins() readout multipliers, or nullptr for unity) and the mic `gain`, both on the
    // readout only; then restart(). False for a rate res_design refuses.
    bool init(int rate, const float* curve, float gain);
    // The readout's curve (at res_bin_hz(0 .. n_bins() - 1)) and gain anew; the state is kept.
    void set_readout(const float* curve, float gain);
    // The mic gain alone anew (the curve and the state are kept): the readout's magnitudes, band weights and rms move
    // with it; the raw powers (the silence gate's) do not.
    void set_gain(float gain);
    // Every state, the counter and the readouts zero.
    void restart();
    // Raw samples (-1..1, before the gain), any chunking.
    void feed(const float* x, size_t n);
    // The readout of everything fed since the last read (see above); then the flush.
    void read(ResSpectrum& out);
    // Bin k's (k < kResBins) mean |y|^2 over the latest read, before the scale, the gain and the curve (a bin with no stage
    // sample in it keeps its last): what Core's silence gate sums. A centred sine of amplitude A reads A^2 / 4.
    float raw_power(int k) const { return raw_pow_[k]; }
    // Bin k's equivalent noise bandwidth in Hz: its stage rate times the energy of its impulse response (the differenced
    // impulse on the DC-zero bins), run on the loop's own float coefficients until the tail is under 1e-7 of the sum. The
    // response is 1 at the centre, so white noise of two-sided density S per Hz reads raw_power(k) = S x enbw_hz(k). Numeric
    // (no closed form for the DC-zero bins), a few thousand loop steps per bin: for init, never per hop.
    double enbw_hz(int k) const;

    int rate() const { return rate_; }
    int n_bins() const { return n_bins_; }          // kResBins, and the air bins at 44.1 / 48 kHz
    int64_t samples() const { return n_; }          // fed since restart()
    int64_t dropped_subs() const { return dropped_; }  // sub-blocks past kResMaxSub in one read, since restart()

private:
    struct Branch {
        float in, s0, s1;   // the previous input, section 0's previous output, section 1's
    };
    struct Segment {
        uint8_t lo, hi;     // bins [lo, hi) of one stage with the same input and IF
        bool dc, ifb;
    };
    void stage_in(int m, float v);
    void close_sub();
    template <bool kIF>
    void update(int lo, int hi, float u);

    // resonator.design's integers
    int rate_ = 0, n_stages_ = 0, sub_len_ = 0, n_air_ = 0, n_bins_ = 0;
    int if_lo_ = 0, if_hi_ = 0;     // the IF bins [if_lo, if_hi); the IF arrays are indexed k - if_lo
    float gain_ = 1.0f;
    // per bin: the loop's coefficients and the readout's factors ...
    float p_re_[kResMaxBins], p_im_[kResMaxBins], g_[kResMaxBins];
    float rg_[kResMaxBins];         // RES_MAG_SCALE x gain x curve
    float band_w_[kResMaxBins];     // rg^2 / the bins in its sub-block band (0: none)
    int8_t stage_[kResMaxBins];
    int8_t sub_band_[kResMaxBins];  // -1 for none
    // ... and the state
    float a_re_[kResMaxBins], a_im_[kResMaxBins], y_re_[kResMaxBins], y_im_[kResMaxBins];
    float hop_acc_[kResMaxBins], sub_acc_[kResMaxBins];
    float mag_[kResMaxBins];        // the latest (a bin with no sample in a read keeps it)
    float raw_pow_[kResBins];       // ... and its mean |y|^2 before rg (the silence gate's)
    // per IF bin
    float rho_p_[kResIfBins];       // 1 + rho
    float rho_m_[kResIfBins];       // 1 - rho
    float xc_re_[kResIfBins], xc_im_[kResIfBins];
    float ifreq_[kResIfBins];
    // per stage
    float fs_2pi_[kResMaxStages];   // the stage's rate / 2 pi
    Segment seg_[kResMaxStages][6];
    int n_seg_[kResMaxStages];
    float x_prev_[kResMaxStages];   // the stage's previous sample (the DC zero's x[n-1])
    int hop_cnt_[kResMaxStages];
    int sub_cnt_[kResMaxStages];
    Branch hb_[kResMaxStages - 1][2];
    float held_[kResMaxStages - 1];
    // the counter, the sub-block grid, the raw power
    int64_t n_ = 0;
    int sub_pos_ = 0;
    float sq_ = 0.0f, sq_prev_ = 0.0f;
    int sq_n_ = 0, sq_prev_n_ = 0;
    float subs_[kResMaxSub][kResSubBands];
    int n_subs_ = 0;
    int64_t dropped_ = 0;
};

}  // namespace prph
