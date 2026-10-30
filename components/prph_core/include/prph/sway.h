// prph::BusyMeter and prph::ChangeClock -- port of prph_strk/sway.py (the chord-change clock for the calm sway; Config::sway_clock).
// W2 landed the contract and neutral stubs; W3 fills the bodies (docs: the ESP32 port plan, section 1).
//
// Time: both keep their own clocks summed from dt in double (like Mood/Entrance/Ticks): their spans (CHANGE_MIN_S,
// CHANGE_AGE_S, BUSY_LAG_S ...) compare against them, nothing compares them with the analysis clock, so they are never
// rebased. No allocation: every table and ring below is fixed size.
#pragma once

#include <cstdint>

#include "prph/harmony.h"
#include "prph_constants.h"

namespace prph {

// sway.Changes. state: 0 off, 1 free (no pace), 2 locked, 3 coast. count -1 = the clock is off.
struct Changes {
    int count = -1;
    float period = 0.0f;
    float age = 0.0f;
    float weight = 1.0f;
    uint8_t state = 0;
    bool double_time = false;
    float busy = 0.0f;
};

constexpr int kBusyBands = 40;   // bands of BUSY_GRID centred in 500..4000 Hz (init checks the map yields no more)
constexpr int kBusyHist = 16;    // frames >= BUSY_LAG_S old at 50 Hz is 11; a ring of (t, x[kBusyBands])
constexpr int kChangeKeep = sway::CHANGE_KEEP;   // 16

// How fast the mids are changing (BusyMeter in sway.py): built for rate 22050 / window 1024 from rfftfreq.
class BusyMeter {
public:
    void init(int rate, int window);
    // One analysis frame (the Analyzer's spectrum, kAnalyzerBins magnitudes, its rms_db, the Python's dt); returns value().
    float step(const float* spectrum, float rms_db, double dt);
    float value() const { return value_; }

private:
    // the band map (init): bins [lo_, hi_) of the spectrum, each band the cumulative-sum span starts_[k]..ends_[k] (relative to lo_)
    int lo_ = 0, hi_ = 0, n_bands_ = 0;
    int starts_[kBusyBands] = {};
    int ends_[kBusyBands] = {};
    float counts_[kBusyBands] = {};
    // the ring of past unit vectors, oldest first from head_
    double hist_t_[kBusyHist] = {};
    float hist_x_[kBusyHist][kBusyBands] = {};
    int head_ = 0, n_hist_ = 0;
    double t_ = 0.0;
    float value_ = 0.0f;
};

// The grid of chord changes (ChangeClock in sway.py). Every state member the Python holds is here; W3 may add scratch.
class ChangeClock {
public:
    void init();
    // `h` null = the Python's None (no harmony); busy: the BusyMeter's reading this frame.
    Changes step(const Harmony* h, double dt, float busy);

private:
    // the last chord held (has_chord_: Python _chord is not None)
    bool has_chord_ = false;
    int chord_root_ = 0, chord_quality_ = 0;
    double t_ = 0.0;
    double times_[kChangeKeep] = {};   // changes (on the grid, once locked), a ring, oldest first from times_head_
    int times_head_ = 0, times_n_ = 0;
    double last_change_ = -1e9;
    bool locked_ = false;
    double period_ = 0.0;
    double t0_ = 0.0;                  // time of grid point 0
    double phi_ = 0.0;                 // the output phase: grid points passed (never goes back)
    double off_ = 0.0;                 // output = grid phase + this; a hand-over slews it to off_target_ ...
    int off_target_ = 0;
    double off_rate_ = 0.0;            // ... at this many points a second
    bool has_coast_ = false;           // Python _coast is not None
    double coast_ = 0.0;               // seconds the unlocked grid has run on
    bool busy_hi_ = false;             // double time as decided ...
    bool double_ = false;              // ... and as applied (at a grid point)
    double decided_at_ = -1e9;
    int whole_ = 0;                    // the whole grid point the output was on last frame
    double shift_ = 0.0;               // turn phase = (2 if double else 1) x output phase + this
    double busy_v_ = 0.0;
    int close_ = 0;                    // the next grid point whose window is yet to close
    int hit_ = -1;                     // the last grid point a change landed on
    double rate_ = 1.0;                // share of grid points with a change, smoothed
};

}  // namespace prph
