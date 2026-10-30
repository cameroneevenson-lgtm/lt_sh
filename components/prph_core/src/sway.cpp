// prph::BusyMeter and prph::ChangeClock -- port of prph_strk/sway.py (the chord-change clock for the calm sway).
//
// The Python is the reference and its order of operations is kept. The clocks (_t, the grid, the output phase) are
// double: they are summed from dt, compared against spans and their edges fall on frames (see sway.h). The spectrum
// path is float. Python's round() is half-to-even, so round_half_even below, never std::round.
#include "prph/sway.h"

#include <cmath>


namespace prph {

namespace {

namespace S = prph::sway;

constexpr double kTwoPiD = 6.283185307179586476925286766559;   // 2.0 * math.pi

// Python's round(x) for a double: halves go to the even integer.
inline int round_half_even(double x) {
    const double fl = std::floor(x);
    const double d = x - fl;
    int r = static_cast<int>(fl);
    if (d > 0.5 || (d == 0.5 && (r & 1) != 0)) ++r;
    return r;
}

inline int floor_int(double x) { return static_cast<int>(std::floor(x)); }

// Python's x % 1.0 for a double.
inline double frac1(double x) { return x - std::floor(x); }

// sway._fit's result: the best period of the grid tried, the phase (seconds of a grid point) and R, z.
struct Fit {
    double period = 0.0, phase = 0.0, r = 0.0, z = 0.0;
};

// np.arange(lo, hi + 1e-9, CHANGE_PERIOD_STEP_S)'s element i (numpy fills i >= 2 as start + i * (next - start)).
inline double arange_at(double lo, double step, double delta, int i) {
    if (i == 0) return lo;
    if (i == 1) return lo + step;
    return lo + static_cast<double>(i) * delta;
}

// sway._fit over the n change times held in `rel` (each taken relative to `t0`: the Rayleigh resultant is the same for any
// shift, and the angle stays small). The Python builds the whole (n x periods) table; only the argmax is wanted here, so
// the periods are looped over keeping the best (the first of equals, as np.argmax does). The phase is moved back to the
// absolute clock: a shift of t0 seconds is t0 / period of a turn.
Fit fit_periods(const double* rel, int n, double t0, double lo, double hi) {
    const double step = S::CHANGE_PERIOD_STEP_S_F64;
    const double delta = (lo + step) - lo;
    const double stop = hi + 1e-9;
    const int count = static_cast<int>(std::ceil((stop - lo) / step));
    Fit best;
    double best_c = 0.0, best_s = 0.0;
    int best_i = -1;
    for (int i = 0; i < count; ++i) {
        const double period = arange_at(lo, step, delta, i);
        const double w = kTwoPiD / period;
        double c = 0.0, s = 0.0;
        for (int k = 0; k < n; ++k) {
            const double a = w * rel[k];
            c += std::cos(a);
            s += std::sin(a);
        }
        c /= static_cast<double>(n);
        s /= static_cast<double>(n);
        const double r = std::hypot(c, s);
        if (best_i < 0 || r > best.r) {
            best_i = i;
            best.period = period;
            best.r = r;
            best_c = c;
            best_s = s;
        }
    }
    if (best_i < 0) return best;
    double turns = std::atan2(best_s, best_c) / kTwoPiD;
    turns = frac1(turns);
    turns = frac1(turns + frac1(t0 / best.period));
    best.phase = turns * best.period;
    best.z = static_cast<double>(n) * best.r * best.r;
    return best;
}

}  // namespace

// ---- BusyMeter ----

void BusyMeter::init(int rate, int window) {
    *this = BusyMeter{};
    // np.fft.rfftfreq(window, 1 / rate)
    const double d = 1.0 / static_cast<double>(rate);
    const double val = 1.0 / (static_cast<double>(window) * d);
    const int bins = window / 2 + 1;
    // np.geomspace(60, 10000, 97): 10 ** linspace(log10(60), log10(10000), 97), ends set to the arguments
    const int edges_n = static_cast<int>(S::BUSY_GRID[2]) + 1;
    const double lg_lo = std::log10(static_cast<double>(S::BUSY_GRID[0]));
    const double lg_hi = std::log10(static_cast<double>(S::BUSY_GRID[1]));
    const double lg_step = (lg_hi - lg_lo) / static_cast<double>(edges_n - 1);
    // edges are consumed two at a time (a band's edges); keep the previous one and its searchsorted index
    double prev_edge = 0.0;
    int prev_idx = 0;
    int lo_bin = bins, hi_bin = 0;
    int abs_starts[kBusyBands] = {}, abs_ends[kBusyBands] = {};
    int n = 0;
    for (int k = 0; k < edges_n; ++k) {
        double edge;
        if (k == 0) edge = static_cast<double>(S::BUSY_GRID[0]);
        else if (k == edges_n - 1) edge = static_cast<double>(S::BUSY_GRID[1]);
        else edge = std::pow(10.0, static_cast<double>(k) * lg_step + lg_lo);
        // np.searchsorted(freqs, edge): the first bin whose frequency is >= edge (left)
        int idx = 0;
        while (idx < bins && static_cast<double>(idx) * val < edge) ++idx;
        if (k > 0) {
            const double centre = std::sqrt(prev_edge * edge);
            if (centre >= static_cast<double>(S::BUSY_LO_HZ) && centre < static_cast<double>(S::BUSY_HI_HZ) && n < kBusyBands) {
                const int start = prev_idx;
                const int end = idx > start + 1 ? idx : start + 1;
                abs_starts[n] = start;
                abs_ends[n] = end;
                if (start < lo_bin) lo_bin = start;
                if (end > hi_bin) hi_bin = end;
                ++n;
            }
        }
        prev_edge = edge;
        prev_idx = idx;
    }
    if (n == 0) return;
    lo_ = lo_bin;
    hi_ = hi_bin;
    n_bands_ = n;
    for (int k = 0; k < n; ++k) {
        starts_[k] = abs_starts[k] - lo_;
        ends_[k] = abs_ends[k] - lo_;
        counts_[k] = static_cast<float>(ends_[k] - starts_[k]);
    }
}

float BusyMeter::step(const float* spectrum, float rms_db, double dt) {
    t_ += dt;
    if (rms_db < S::BUSY_FLOOR_DB || n_bands_ == 0) return value_;
    // band means of the magnitudes (the Python takes them from a double cumulative sum; a direct float sum of a band
    // is as exact), square-rooted and made a unit vector so the level does not matter
    const float* mag = spectrum + lo_;
    float x[kBusyBands];
    float norm2 = 0.0f;
    for (int k = 0; k < n_bands_; ++k) {
        float sum = 0.0f;
        for (int b = starts_[k]; b < ends_[k]; ++b) sum += mag[b];
        x[k] = std::sqrt(sum / counts_[k]);
        norm2 += x[k] * x[k];
    }
    float norm = std::sqrt(norm2);
    if (!(norm > 1e-9f)) norm = 1e-9f;
    for (int k = 0; k < n_bands_; ++k) x[k] /= norm;
    // push (a full ring drops its oldest: only at an analysis step under ~12 ms does the lag need more than the ring)
    if (n_hist_ == kBusyHist) {
        head_ = (head_ + 1) % kBusyHist;
        --n_hist_;
    }
    const int slot = (head_ + n_hist_) % kBusyHist;
    hist_t_[slot] = t_;
    for (int k = 0; k < n_bands_; ++k) hist_x_[slot][k] = x[k];
    ++n_hist_;
    const double reach = t_ - static_cast<double>(S::BUSY_LAG_S_F64) + 0.5 * dt;   // frames at least about BUSY_LAG_S old; the newest is compared
    while (n_hist_ > 1 && hist_t_[(head_ + 1) % kBusyHist] <= reach) {
        head_ = (head_ + 1) % kBusyHist;
        --n_hist_;
    }
    if (hist_t_[head_] <= reach) {
        const float* old = hist_x_[head_];
        float dot = 0.0f;
        for (int k = 0; k < n_bands_; ++k) dot += x[k] * old[k];
        const float distance = 1.0f - dot;
        const float ease = static_cast<float>(1.0 - std::exp(-dt / static_cast<double>(S::BUSY_TAU_S_F64)));
        value_ += (distance - value_) * ease;
    }
    return value_;
}

// ---- ChangeClock ----
//
// The Python's helper methods (_output, _unlock, _change, _lock and the times deque) are lambdas inside step(): the class
// in sway.h is the fixed contract and has no room for private helpers. Each is the Python method, line for line.

void ChangeClock::init() { *this = ChangeClock{}; }

Changes ChangeClock::step(const Harmony* h, double dt, float busy) {
    const auto time_at = [this](int i) { return times_[(times_head_ + i) % kChangeKeep]; };

    // deque.append(t) with maxlen=CHANGE_KEEP, then the changes older than CHANGE_AGE_S go
    const auto push_time = [this](double t) {
        if (times_n_ == kChangeKeep) {
            times_head_ = (times_head_ + 1) % kChangeKeep;
            --times_n_;
        }
        times_[(times_head_ + times_n_) % kChangeKeep] = t;
        ++times_n_;
        while (times_[times_head_] < t - S::CHANGE_AGE_S_F64) {
            times_head_ = (times_head_ + 1) % kChangeKeep;
            --times_n_;
        }
    };

    const auto fit_times = [this, &time_at](double lo, double hi) {
        double rel[kChangeKeep];
        const double t0 = time_at(0);
        for (int i = 0; i < times_n_; ++i) rel[i] = time_at(i) - t0;
        return fit_periods(rel, times_n_, t0, lo, hi);
    };

    const auto lock = [this](double t, double period, double phase) {
        const double flywheel = has_coast_ ? (t_ - t0_) / period_ + off_ : 0.0;   // where the coast is now
        locked_ = true;
        period_ = period;
        t0_ = phase + std::floor((t - phase) / period) * period;
        const double phi = (t_ - t0_) / period;
        if (has_coast_) {                             // found again while the old grid coasts: slew onto this one, count carries on
            const int target = round_half_even(flywheel - phi);
            const double gap = flywheel - (phi + static_cast<double>(target));   // the flywheel's phase against the new grid's
            off_ = static_cast<double>(target) + gap;
            off_target_ = target;
            off_rate_ = std::fabs(gap) / S::RELOCK_S_F64;
            has_coast_ = false;
        } else {                                      // a first lock (or after a coast ran out): count from here
            double_ = busy_hi_;
            off_ = 0.0;
            off_target_ = 0;
            off_rate_ = 0.0;
            phi_ = phi;
            whole_ = floor_int(phi);
            shift_ = -(double_ ? 2.0 : 1.0) * static_cast<double>(floor_int(phi));   // the count starts at 0 (never -1: that reads as "switch off")
        }
        close_ = floor_int(phi - S::CHANGE_WINDOW_F64) + 1;
        hit_ = -1;
        rate_ = 0.7;
    };

    const auto change = [this, &time_at, &push_time, &fit_times, &lock](double t) {
        last_change_ = t;
        if (!locked_) {
            if (times_n_ > 0 && t - time_at(times_n_ - 1) < S::CHANGE_MIN_S_F64) return;
            push_time(t);
            if (times_n_ >= S::CHANGE_MIN_N) {
                const Fit f = fit_times(static_cast<double>(S::CHANGE_PERIOD_RANGE_S[0]), static_cast<double>(S::CHANGE_PERIOD_RANGE_S[1]));
                if (f.z >= S::CHANGE_LOCK_Z_F64) lock(t, f.period, f.phase);
            }
            return;
        }
        const double phi = (t - t0_) / period_;
        const int k = round_half_even(phi);
        const double err = (phi - static_cast<double>(k)) * period_;   // seconds late (+) or early (-) against the grid
        if (std::fabs(phi - static_cast<double>(k)) > S::CHANGE_WINDOW_F64 || k == hit_) return;   // off the grid, or a second on a point
        hit_ = k;
        push_time(t);
        t0_ += S::CHANGE_PHASE_GAIN_F64 * err;
        if (times_n_ >= S::CHANGE_MIN_N) {
            const double width = S::CHANGE_PERIOD_WIDTH_F64 * period_;
            const Fit f = fit_times(period_ - width, period_ + width);
            const double next = period_ + S::CHANGE_PERIOD_GAIN_F64 * (f.period - period_);
            t0_ = t - ((t - t0_) / period_) * next;   // the grid point count carries on unbroken
            period_ = next;
        }
    };

    const auto unlock = [this]() {
        locked_ = false;
        has_coast_ = true;
        coast_ = 0.0;                                 // the grid runs on at its last pace (period and t0 stay)
        times_head_ = 0;
        times_n_ = 0;
    };

    // the grid as the effects read it: the grid phase plus the hand-over offset, never going back
    const auto output = [this, dt](double phi, float weight, uint8_t state) {
        if (off_ != static_cast<double>(off_target_)) {
            const double step = off_rate_ * dt;
            const double gap = static_cast<double>(off_target_) - off_;
            off_ = std::fabs(gap) <= step ? static_cast<double>(off_target_) : off_ + std::copysign(step, gap);
        }
        const double target = phi + off_;
        if (target > phi_) phi_ = target;             // max(self._phi, phi + self._off)
        const int whole = floor_int(phi_);
        if (whole != whole_) {                        // a grid point passed: the moment to change the factor
            whole_ = whole;
            if (double_ != busy_hi_) {
                const double before = (double_ ? 2.0 : 1.0) * phi_ + shift_;
                double_ = busy_hi_;
                decided_at_ = t_;                     // the dwell counts from the switch itself
                shift_ = before - (double_ ? 2.0 : 1.0) * phi_;   // the turn phase carries on unbroken
            }
        }
        const double turn = (double_ ? 2.0 : 1.0) * phi_ + shift_;
        const double period = period_ / (double_ ? 2.0 : 1.0);
        const double whole_turn = std::floor(turn);
        Changes c;
        c.count = static_cast<int>(whole_turn);
        c.period = static_cast<float>(period);
        c.age = static_cast<float>((turn - whole_turn) * period);
        c.weight = weight;
        c.state = state;
        c.double_time = double_;
        c.busy = static_cast<float>(busy_v_);
        return c;
    };

    t_ += dt;
    busy_v_ = static_cast<double>(busy);
    if (S::DOUBLE_TIME && t_ - decided_at_ >= S::DOUBLE_DWELL_S_F64 && double_ == busy_hi_   // none pending
        && (!busy_hi_ ? busy_v_ >= S::BUSY_ON_F64 : busy_v_ <= S::BUSY_OFF_F64))
        busy_hi_ = !busy_hi_;
    if (h != nullptr && h->chord.root != harmony::NO_ROOT) {
        if (!has_chord_) {
            has_chord_ = true;
            chord_root_ = h->chord.root;
            chord_quality_ = h->chord.quality;
        } else if (h->chord.root != chord_root_ || h->chord.quality != chord_quality_) {
            chord_root_ = h->chord.root;
            chord_quality_ = h->chord.quality;
            change(t_);
        }
    }
    if (locked_) {
        const double phi = (t_ - t0_) / period_;
        while (phi > static_cast<double>(close_) + S::CHANGE_WINDOW_F64) {   // the window of a grid point has closed: did a change land?
            rate_ += S::CHANGE_RATE_GAIN_F64 * ((hit_ == close_ ? 1.0 : 0.0) - rate_);
            ++close_;
        }
        const double stale_for = S::CHANGE_STALE_F64 * period_;
        const double stale = S::CHANGE_STALE_MIN_S_F64 > stale_for ? S::CHANGE_STALE_MIN_S_F64 : stale_for;   // max(a, b)
        if (rate_ < S::CHANGE_UNLOCK_RATE_F64 || t_ - last_change_ > stale) unlock();
        else return output(phi, 1.0f, 2);
    }
    if (has_coast_) {
        coast_ += dt;
        if (coast_ >= S::COAST_HOLD_S_F64 + S::COAST_FADE_S_F64) {
            has_coast_ = false;                       // the flywheel has run out: the free sway, as before
            period_ = 0.0;
        } else {
            const double weight = coast_ <= S::COAST_HOLD_S_F64 ? 1.0 : 1.0 - (coast_ - S::COAST_HOLD_S_F64) / S::COAST_FADE_S_F64;
            return output((t_ - t0_) / period_, static_cast<float>(weight), 3);
        }
    }
    if (double_ != busy_hi_) {                        // no grid to keep continuous: the factor is applied at once
        double_ = busy_hi_;
        decided_at_ = t_;
    }
    Changes c;
    c.count = 0;
    c.state = 1;
    c.double_time = double_;
    c.busy = static_cast<float>(busy_v_);
    return c;
}

}  // namespace prph
