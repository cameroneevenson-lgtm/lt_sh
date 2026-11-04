// prph::Ticks -- port of tempo.Ticks: each hit heard in each of the 36 narrow log-spaced bands, as (x, strength),
// x being 0..1 along the strip at the band's own pitch within its third; plus `breadth` (the share of the bank's bins from
// BREADTH_LO_HZ up rising this frame) and `kick` (the strongest bass-third tick). It reads the resonator bank's `mag` (kResBins bins,
// docs/RESONATOR_PLAN.md M3): the bands are laid over the bins' centres (the bass third's over 40-150 Hz, the bank's
// lowest bin up), 1-6 bins each, the same at every rate. State lives in TicksState (own struct, no allocation after
// init); the per-frame work is log1pf over the bins, per-band sums, the crosstalk, a median and MAD per band
// over the last ~0.5 s of flux, a sliding max (TICK_REACH) and the masks.
//
// Time: the Python judges it with a float64 clock it adds dt to, and so does the port (pass the Python's dt, 1 /
// analysis_hz as a double: Core does): the history's times, each band's last tick and both tests (the 0.5 s + 2 dt
// history, the 0.06 s gap) are doubles, evaluated as the Python writes them. At 25 Hz neither boundary sits on a frame
// edge; at 50 Hz both do (0.54 s = 27 frames, 0.06 s = 3 frames) and the answer is the one the float64 sum gives that
// frame, the Python's own (history 27 or 28 entries, a 3-frame gap passing or not).
#pragma once

#include <cstdint>

#include "prph/features.h"
#include "prph/resonator.h"
#include "prph_constants.h"

namespace prph {

constexpr int kTicksMaxBands =
    tempo::TICK_SPLIT[0] + tempo::TICK_SPLIT[1] + tempo::TICK_SPLIT[2];  // 36
static_assert(kTicksMaxBands <= kMaxTicks, "Features.ticks must hold one tick per band");
// History capacity: (TICK_SPAN_S + 2 dt) / dt + 1 entries: 15 at 25 Hz, 28 at 50 Hz. 30 covers dt down to ~19 ms;
// a smaller dt keeps the newest 30 frames (a shorter median window than the Python's).
constexpr int kTicksHistMax = 30;

// numpy.median over n float values (n <= 64): sorts `values` in place; the middle element, or for an even n the mean
// of the two middle ones (numpy's semantics). n == 0 gives 0.
float tick_median(float* values, int n);

struct TicksState {
    int n_bands;                         // bands that hold at least one bin (36)
    int start[kTicksMaxBands];           // first bin of each band
    int end[kTicksMaxBands];             // one past its last bin
    int third[kTicksMaxBands];           // 0 bass, 1 mid, 2 treble
    float count[kTicksMaxBands];         // end - start, as float
    float xs[kTicksMaxBands];            // the band's place along the strip, 0..1
    int8_t band_of[kResBins];            // the band a bin sums into, -1 for none
    int breadth_lo;                      // the first bin the breadth counts (BREADTH_LO_HZ and up)

    float prev_mag[kResBins];            // log1p(FLUX_GAIN * mag) of the previous frame
    float prev_lin[kResBins];            // the previous mag
    bool has_prev;

    float hist_flux[kTicksHistMax][kTicksMaxBands];  // per-band crosstalk flux, oldest first from hist_head
    double hist_t[kTicksHistMax];                    // when each entry was added (the clock below)
    int hist_head;
    int hist_count;
    float e_prev[kTicksMaxBands];        // the previous frame's per-band linear rise (the "onset frame" energy)
    double last[kTicksMaxBands];         // when each band last ticked (its t1; -inf: never)
    double now;                          // the Python's float64 sum of dt
    float peak[kTicksMaxBands];          // each band's running peak flux

    float breadth;                       // share of the bins from BREADTH_LO_HZ up rising this frame
    float kick;                          // strongest bass-third tick this frame
    int n_ticks;
    float tick_x[kTicksMaxBands];        // this frame's ticks, in band order
    float tick_strength[kTicksMaxBands];
};

class Ticks {
public:
    // Builds the band table from the bank's bin centres (the same at every rate) and resets the state.
    void init();

    // tempo.Ticks.step: mag is the bank's kResBins magnitudes (ResSpectrum.mag: gain and mic curve in), dt the analysis
    // step in seconds.
    // Afterwards n_ticks() / tick_x() / tick_strength() hold the ticks, breadth() and kick() their scalars. A tick is
    // known (and reported) one frame after its peak, as in the Python.
    void step(const float* mag, double dt);

    int n_ticks() const { return s_.n_ticks; }
    float tick_x(int i) const { return s_.tick_x[i]; }
    float tick_strength(int i) const { return s_.tick_strength[i]; }
    float breadth() const { return s_.breadth; }
    float kick() const { return s_.kick; }
    const TicksState& state() const { return s_; }

private:
    TicksState s_;
};

}  // namespace prph
