// prph::OnsetDetector -- see onset.h. Reproduces tempo.OnsetDetector.step line for line.
#include "prph/onset.h"

#include <cmath>
#include <cstring>
#include <limits>

#include "prph_constants.h"

namespace prph {

namespace {

using namespace prph::tempo;

constexpr int kHistMask = kOnsetHistCap - 1;
constexpr int kLevelsMask = kOnsetLevelsCap - 1;
constexpr int kTimesMask = kOnsetTimesCap - 1;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

}  // namespace

void OnsetDetector::init(float rate, int window) { init(rate, window, FLUX_LO_HZ, FLUX_HI_HZ); }

void OnsetDetector::init(float rate, int window, float lo_hz, float hi_hz) {
    std::memset(&s_, 0, sizeof(s_));
    // np.fft.rfftfreq(window, 1 / rate)[k] = k * rate / window; the mask lo <= f < hi is a contiguous run of bins.
    const float bin_hz = rate / static_cast<float>(window);
    const int bins = window / 2 + 1;
    int lo = bins, hi = bins;
    for (int k = 0; k < bins; ++k) {
        const float f = static_cast<float>(k) * bin_hz;
        if (lo == bins && f >= lo_hz) lo = k;
        if (f >= hi_hz) {
            hi = k;
            break;
        }
    }
    if (hi - lo > kOnsetMaxBins) hi = lo + kOnsetMaxBins;
    s_.bin_lo = lo;
    s_.bin_hi = hi > lo ? hi : lo;
    s_.last_time = -std::numeric_limits<double>::infinity();
    s_.rise = kNaN;
}

float OnsetDetector::step(const float* spectrum, double dt_d) {
    OnsetState& s = s_;
    const float dt = static_cast<float>(dt_d);
    s.now += dt_d;  // self.now += dt, in float64
    s.peak *= std::exp(-dt / PEAK_TAU_S);

    // mag = log1p(FLUX_GAIN * spectrum[mask]); flux = mean(max(0, mag - prev)) (0 on the first frame)
    const int n = s.bin_hi - s.bin_lo;
    float mag[kOnsetMaxBins];
    float sum = 0.0f;
    float power = 0.0f;
    for (int i = 0; i < n; ++i) {
        const float x = spectrum[s.bin_lo + i];
        mag[i] = std::log1p(FLUX_GAIN * x);
        power += x * x;
        if (s.has_prev) {
            const float d = mag[i] - s.prev[i];
            if (d > 0.0f) sum += d;
        }
    }
    const float flux = (s.has_prev && n > 0) ? sum / static_cast<float>(n) : 0.0f;
    if (n > 0) std::memcpy(s.prev, mag, sizeof(float) * static_cast<size_t>(n));   // guard: GCC 14 (IDF) maybe-uninitialized
    s.has_prev = true;
    s.flux = flux;

    // the band's dB, for the dip before an onset (ring of the last lev_keep)
    const float mean_power = n > 0 ? power / static_cast<float>(n) : 0.0f;
    const float db = 10.0f * std::log10(mean_power + 1e-12f);
    if (s.lev_n == kOnsetLevelsCap) {
        s.lev_head = (s.lev_head + 1) & kLevelsMask;
        --s.lev_n;
    }
    s.levels[(s.lev_head + s.lev_n) & kLevelsMask] = db;
    ++s.lev_n;
    {   // while len(levels) > max(4, int(ARTIC_DIP_S / max(dt, 1e-3)) + 2): popleft
        const int keep_lev = static_cast<int>(ARTIC_DIP_S_F64 / (dt_d > 1e-3 ? dt_d : 1e-3)) + 2;
        const int keep = keep_lev > 4 ? (keep_lev < kOnsetLevelsCap ? keep_lev : kOnsetLevelsCap) : 4;
        while (s.lev_n > keep) {
            s.lev_head = (s.lev_head + 1) & kLevelsMask;
            --s.lev_n;
        }
    }

    // _hist.append((now, flux)); drop what is older than THR_SPAN_S + 2 dt, as the Python decides it
    if (s.hist_n == kOnsetHistCap) {  // dt under 8 ms only: never write past the ring
        s.hist_head = (s.hist_head + 1) & kHistMask;
        --s.hist_n;
    }
    {
        const int slot = (s.hist_head + s.hist_n) & kHistMask;
        s.hist_t[slot] = s.now;
        s.hist_f[slot] = flux;
        ++s.hist_n;
    }
    while (s.hist_n > 0 && s.hist_t[s.hist_head] < s.now - THR_SPAN_S_F64 - 2.0 * dt_d) {
        s.hist_head = (s.hist_head + 1) & kHistMask;
        --s.hist_n;
    }
    // times: drop onsets older than WINDOW_S
    while (s.times_n > 0 && s.times_t[s.times_head] < s.now - WINDOW_S_F64) {
        s.times_head = (s.times_head + 1) & kTimesMask;
        --s.times_n;
    }
    if (s.hist_n < 3) return 0.0f;

    const int i0 = (s.hist_head + s.hist_n - 3) & kHistMask;
    const int i1 = (s.hist_head + s.hist_n - 2) & kHistMask;
    const int i2 = (s.hist_head + s.hist_n - 1) & kHistMask;
    const float f0 = s.hist_f[i0], f1 = s.hist_f[i1], f2 = s.hist_f[i2];
    const double t1 = s.hist_t[i1];

    // thr = FLUX_RATIO * median(flux history) + FLUX_FLOOR
    float sorted[kOnsetHistCap];
    for (int i = 0; i < s.hist_n; ++i) {
        const float v = s.hist_f[(s.hist_head + i) & kHistMask];
        int j = i;
        while (j > 0 && sorted[j - 1] > v) {
            sorted[j] = sorted[j - 1];
            --j;
        }
        sorted[j] = v;
    }
    const int h = s.hist_n / 2;
    const float med = (s.hist_n & 1) ? sorted[h] : 0.5f * (sorted[h - 1] + sorted[h]);
    const float thr = FLUX_RATIO * med + FLUX_FLOOR;
    if (!(f1 > thr && f1 >= f0 && f1 >= f2) || t1 - s.last_time < MIN_IOI_S_F64) return 0.0f;

    s.peak = f1 > s.peak ? f1 : s.peak;
    float denom = s.peak - thr;
    const float floor_span = STRENGTH_MIN_SPAN * thr;
    denom = denom > floor_span ? denom : floor_span;
    float strength = (f1 - thr) / denom;
    strength = strength < 0.0f ? 0.0f : (strength > 1.0f ? 1.0f : strength);
    s.last_time = t1;
    if (s.times_n == kOnsetTimesCap) {  // cannot happen at dt >= 8 ms; never write past the ring
        s.times_head = (s.times_head + 1) & kTimesMask;
        --s.times_n;
    }
    {
        const int slot = (s.times_head + s.times_n) & kTimesMask;
        s.times_t[slot] = t1;
        s.times_s[slot] = strength;
        ++s.times_n;
    }
    // rise = max(levels[-2:]) - min(levels[:-2]) when more than 3 levels are held
    if (s.lev_n > 3) {
        const int last = s.lev_head + s.lev_n;
        const float a = s.levels[(last - 1) & kLevelsMask], b = s.levels[(last - 2) & kLevelsMask];
        float lo = s.levels[s.lev_head & kLevelsMask];
        for (int i = 1; i < s.lev_n - 2; ++i) {
            const float v = s.levels[(s.lev_head + i) & kLevelsMask];
            lo = v < lo ? v : lo;
        }
        s.rise = (a > b ? a : b) - lo;
    } else {
        s.rise = kNaN;
    }
    return strength;
}

void OnsetDetector::rebase(float shift) {
    OnsetState& s = s_;
    const double d = static_cast<double>(shift);
    s.now -= d;
    s.last_time -= d;  // -inf stays -inf
    for (double& t : s.hist_t) t -= d;
    for (double& t : s.times_t) t -= d;
}

}  // namespace prph
