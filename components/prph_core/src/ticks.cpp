#include "prph/ticks.h"

#include <cmath>
#include <cstring>
#include <limits>

namespace prph {

namespace {
namespace tp = tempo;


void sort_small(float* a, int n) {
    for (int i = 1; i < n; ++i) {
        const float v = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > v) {
            a[j + 1] = a[j];
            --j;
        }
        a[j + 1] = v;
    }
}

inline int hist_slot(const TicksState& s, int i) { return (s.hist_head + i) % kTicksHistMax; }
}  // namespace

float tick_median(float* values, int n) {
    if (n <= 0) return 0.0f;
    sort_small(values, n);
    if (n % 2 == 1) return values[n / 2];
    return (values[n / 2 - 1] + values[n / 2]) * 0.5f;
}

void Ticks::init(float rate) {
    TicksState& s = s_;
    std::memset(&s, 0, sizeof(s));
    for (int i = 0; i < kAnalyzerBins; ++i) s.band_of[i] = -1;
    // freqs = np.fft.rfftfreq(window, 1 / rate)
    auto freq = [rate](int k) { return static_cast<float>(k) * rate / static_cast<float>(kAnalyzerWindow); };
    int n = 0;
    for (int third = 0; third < 3; ++third) {
        const float lo = tp::TICK_BANDS[third][0];
        const float hi = tp::TICK_BANDS[third][1];
        const int count = tp::TICK_SPLIT[third];
        const float log_lo = std::log(lo);
        const float log_hi = std::log(hi);
        for (int k = 0; k < count; ++k) {
            // np.geomspace(lo, hi, count + 1): endpoints exact, the rest on the log line
            const float edge_lo = k == 0 ? lo : std::exp(log_lo + (log_hi - log_lo) * static_cast<float>(k) / static_cast<float>(count));
            const float edge_hi = k + 1 == count
                                      ? hi
                                      : std::exp(log_lo + (log_hi - log_lo) * static_cast<float>(k + 1) / static_cast<float>(count));
            int first = -1, last = -1;
            float log_sum = 0.0f;
            for (int b = 0; b < kAnalyzerBins; ++b) {
                const float f = freq(b);
                if (f >= edge_lo && f < edge_hi) {
                    if (first < 0) first = b;
                    last = b;
                    log_sum += std::log(std::fmax(f, lo));
                }
            }
            if (first < 0) continue;  // narrower than a bin: that stretch's bin counts in its neighbour
            const int bins = last - first + 1;
            const float centre = std::exp(log_sum / static_cast<float>(bins));
            s.start[n] = first;
            s.end[n] = last + 1;
            s.third[n] = third;
            s.count[n] = static_cast<float>(bins);
            s.xs[n] = (static_cast<float>(third) + std::log(centre / lo) / std::log(hi / lo)) / 3.0f;
            for (int b = first; b <= last; ++b) s.band_of[b] = static_cast<int8_t>(n);
            ++n;
        }
    }
    s.n_bands = n;
    for (int b = 0; b < kAnalyzerBins; ++b) {
        if (freq(b) < 12000.0f) ++s.n_below;
    }
    for (int b = 0; b < kTicksMaxBands; ++b) s.last[b] = -std::numeric_limits<double>::infinity();
}

void Ticks::step(const float* spectrum, double dt_d) {
    TicksState& s = s_;
    const int nb = s.n_bands;
    const float dt = static_cast<float>(dt_d);
    s.now += dt_d;  // self._now += dt, in float64

    // mag = log1p(FLUX_GAIN * spectrum); the rises (log and linear) against the previous frame, summed into the bands
    float own[kTicksMaxBands] = {};
    float lin_own[kTicksMaxBands] = {};
    int rising = 0;
    for (int i = 0; i < kAnalyzerBins; ++i) {
        const float lin = spectrum[i];
        const float mag = std::log1p(tp::FLUX_GAIN * lin);
        float rise = 0.0f;
        float lin_rise = 0.0f;
        if (s.has_prev) {
            rise = std::fmax(0.0f, mag - s.prev_mag[i]);
            lin_rise = std::fmax(0.0f, lin - s.prev_lin[i]);
        }
        s.prev_mag[i] = mag;
        s.prev_lin[i] = lin;
        if (i < s.n_below && rise > tp::BREADTH_RISE) ++rising;
        const int band = s.band_of[i];
        if (band >= 0) {
            own[band] += rise;
            lin_own[band] += lin_rise;
        }
    }
    s.has_prev = true;
    s.breadth = static_cast<float>(rising) / static_cast<float>(s.n_below);
    for (int b = 0; b < nb; ++b) {
        own[b] /= s.count[b];
        lin_own[b] /= s.count[b];
    }

    // peak decay
    const float decay = std::exp(-dt / tp::TICK_PEAK_TAU_S);
    for (int b = 0; b < nb; ++b) s.peak[b] *= decay;

    // _flux: own + crosstalk share of both neighbours, renormalised
    float flux[kTicksMaxBands];
    for (int b = 0; b < nb; ++b) {
        float side = 0.0f;
        if (b > 0) side += own[b - 1];
        if (b + 1 < nb) side += own[b + 1];
        flux[b] = (own[b] + tp::TICK_CROSSTALK * side) / (1.0f + 2.0f * tp::TICK_CROSSTALK);
    }

    // append to the history and drop what has aged out (the newest, age 0, always stays)
    if (s.hist_count == kTicksHistMax) {
        s.hist_head = (s.hist_head + 1) % kTicksHistMax;
        --s.hist_count;
    }
    const int slot = hist_slot(s, s.hist_count);
    std::memcpy(s.hist_flux[slot], flux, sizeof(float) * static_cast<size_t>(nb));
    s.hist_t[slot] = s.now;
    ++s.hist_count;
    while (s.hist_count > 1 && s.hist_t[s.hist_head] < s.now - tp::TICK_SPAN_S_F64 - 2.0 * dt_d) {
        s.hist_head = (s.hist_head + 1) % kTicksHistMax;
        --s.hist_count;
    }

    s.kick = 0.0f;
    s.n_ticks = 0;
    float e_prev[kTicksMaxBands];
    std::memcpy(e_prev, s.e_prev, sizeof(e_prev));
    std::memcpy(s.e_prev, lin_own, sizeof(float) * static_cast<size_t>(nb));
    if (s.hist_count < 3) return;

    // an onset is a peak, so it is known (and reported) a frame late
    const float* f0 = s.hist_flux[hist_slot(s, s.hist_count - 3)];
    const float* f1 = s.hist_flux[hist_slot(s, s.hist_count - 2)];
    const float* f2 = s.hist_flux[hist_slot(s, s.hist_count - 1)];
    const double t1 = s.hist_t[hist_slot(s, s.hist_count - 2)];

    float energy[kTicksMaxBands];
    float emax = 0.0f;
    for (int b = 0; b < nb; ++b) {
        energy[b] = std::fmax(e_prev[b], lin_own[b]);
        emax = std::fmax(emax, energy[b]);
    }

    // Everything below is the Python's mask arithmetic, evaluated per band and only as far as a band can still hit:
    // the median/MAD of a band that already fails the cheap tests cannot change the result.
    bool hit[kTicksMaxBands] = {};
    float thr[kTicksMaxBands] = {};
    bool any = false;
    float column[kTicksHistMax];
    for (int b = 0; b < nb; ++b) {
        if (!(f1[b] >= f0[b] && f1[b] >= f2[b])) continue;
        if (!(t1 - s.last[b] >= tp::TICK_GAP_S_F64)) continue;
        if (!(energy[b] >= tp::TICK_MASK * emax)) continue;
        float near = 0.0f;
        for (int j = b - tp::TICK_REACH; j <= b + tp::TICK_REACH; ++j) {
            if (j >= 0 && j < nb) near = std::fmax(near, energy[j]);
        }
        if (!(energy[b] >= tp::TICK_GROUP_SHARE * near)) continue;
        for (int i = 0; i < s.hist_count; ++i) column[i] = s.hist_flux[hist_slot(s, i)][b];
        const float median = tick_median(column, s.hist_count);
        for (int i = 0; i < s.hist_count; ++i) column[i] = std::fabs(s.hist_flux[hist_slot(s, i)][b] - median);
        const float jitter = tick_median(column, s.hist_count);
        thr[b] = std::fmax(tp::TICK_RATIO * median, median + tp::TICK_JITTER * jitter) + tp::TICK_FLOOR;
        if (f1[b] > thr[b]) {
            hit[b] = true;
            any = true;
        }
    }
    if (!any) return;

    float strength[kTicksMaxBands] = {};
    float new_peak[kTicksMaxBands];
    for (int b = 0; b < nb; ++b) {
        if (!hit[b]) continue;
        new_peak[b] = std::fmax(s.peak[b], f1[b]);
        const float v = (f1[b] - thr[b]) / std::fmax(new_peak[b] - thr[b], tp::TICK_MIN_SPAN * thr[b]);
        strength[b] = std::fmin(std::fmax(v, 0.0f), 1.0f);
        if (!(strength[b] >= tp::TICK_MIN_STRENGTH)) hit[b] = false;  // only a tick that counts starts its gap or lifts its peak
    }
    for (int b = 0; b < nb; ++b) {
        if (!hit[b]) continue;
        s.last[b] = t1;
        s.peak[b] = new_peak[b];
        s.tick_x[s.n_ticks] = s.xs[b];
        s.tick_strength[s.n_ticks] = strength[b];
        ++s.n_ticks;
        if (s.third[b] == 0) s.kick = std::fmax(s.kick, strength[b]);
    }
}

}  // namespace prph
