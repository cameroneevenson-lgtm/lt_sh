// prph::OnsetDetector -- see onset.h. Reproduces tempo.OnsetDetector.take line for line.
#include "prph/onset.h"

#include <cmath>
#include <cstring>
#include <limits>

#include "prph_constants.h"

namespace prph {

namespace {

using namespace prph::tempo;

constexpr int kHistMask = kOnsetHistCap - 1;
constexpr int kFramesMask = kOnsetFramesCap - 1;
constexpr int kTimesMask = kOnsetTimesCap - 1;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();


}  // namespace

bool OnsetDetector::init(float rate) { return init(rate, FLUX_LO_HZ, FLUX_HI_HZ); }

bool OnsetDetector::init(float rate, float lo_hz, float hi_hz) {
    std::memset(&s_, 0, sizeof(s_));
    ResLayout lay;
    const int r = static_cast<int>(std::lround(rate));
    if (!res_layout(r, lay)) return false;  // a rate the bank refuses (resonator.design raises)
    // The bank's centres rise with k, so the mask lo <= f < hi is a contiguous run of bins.
    const int bins = kResBins;
    int lo = bins, hi = bins;
    for (int k = 0; k < bins; ++k) {
        const float f = res_bin_hz(k);
        if (lo == bins && f >= lo_hz) lo = k;
        if (f >= hi_hz) {
            hi = k;
            break;
        }
    }
    if (hi - lo > kOnsetMaxBins) hi = lo + kOnsetMaxBins;
    s_.bin_lo = lo;
    s_.bin_hi = hi > lo ? hi : lo;
    s_.x_hi = static_cast<float>(x_of_hz(static_cast<double>(hi_hz)));
    s_.sub_s = static_cast<double>(lay.sub_len) / static_cast<double>(r);
    s_.dt = static_cast<double>(wled_types::TUNED_DT_S);   // replaced on the first step (the Python starts at TUNED_DT_S)
    s_.last_time = -std::numeric_limits<double>::infinity();
    s_.rise = kNaN;
    return true;
}

double OnsetDetector::frame_time(int64_t f) const {
    const int64_t i = static_cast<int64_t>(s_.fr_n) - 1 - (s_.n - f);
    if (i < 0 || i >= s_.fr_n) return -std::numeric_limits<double>::infinity();
    return s_.fr_t[(s_.fr_head + static_cast<int>(i)) & kFramesMask];
}

float OnsetDetector::dip(double t1) const {
    // held = the frames from t1 - ARTIC_DIP_S on; the loudest at or after t1; the quietest up to it (NaN with none before t1)
    const OnsetState& s = s_;
    float v[kOnsetFramesCap];
    double t[kOnsetFramesCap];
    int n = 0;
    for (int i = 0; i < s.fr_n; ++i) {
        const int k = (s.fr_head + i) & kFramesMask;
        if (s.fr_t[k] >= t1 - ARTIC_DIP_S_F64) {
            v[n] = s.fr_level[k];
            t[n] = s.fr_t[k];
            ++n;
        }
    }
    int first_after = -1;
    for (int i = 0; i < n; ++i) {
        if (t[i] >= t1) {
            first_after = i;
            break;
        }
    }
    if (first_after <= 0) return kNaN;
    int top = first_after;                       // the first loudest at or after t1
    for (int i = first_after + 1; i < n; ++i)
        if (v[i] > v[top]) top = i;
    int k = 0;                                   // the first quietest up to it
    for (int i = 1; i <= top; ++i)
        if (v[i] < v[k]) k = i;
    const float up = v[top] - v[k];
    float before = 0.0f;
    if (k > 0) {
        float m = v[0];
        for (int i = 1; i < k; ++i) m = v[i] > m ? v[i] : m;
        before = m - v[k];
    }
    return up > before ? up : before;
}

void OnsetDetector::push_done() {
    OnsetState& s = s_;
    if (s.done_n == kOnsetDoneCap) {    // cannot happen at dt >= 8 ms; never write past the queue
        for (int i = 1; i < s.done_n; ++i) {
            s.done_first[i - 1] = s.done_first[i];
            s.done_best[i - 1] = s.done_best[i];
            s.done_last[i - 1] = s.done_last[i];
        }
        --s.done_n;
    }
    s.done_first[s.done_n] = s.open_first;
    s.done_best[s.done_n] = s.open_best;
    s.done_last[s.done_n] = s.open_last;
    ++s.done_n;
    s.open = false;
}

float OnsetDetector::judge() {
    OnsetState& s = s_;
    const int64_t warm = static_cast<int64_t>(std::ceil(THR_SPAN_S_F64 / s.dt - 1e-9));   // THR_SPAN_S of frames, rounded up
    while (s.done_n > 0) {
        const int64_t first = s.done_first[0], best = s.done_best[0], last = s.done_last[0];
        if (last >= s.n) return 0.0f;   // the frame after its last strike's is not in yet
        for (int i = 1; i < s.done_n; ++i) {
            s.done_first[i - 1] = s.done_first[i];
            s.done_best[i - 1] = s.done_best[i];
            s.done_last[i - 1] = s.done_last[i];
        }
        --s.done_n;
        const int64_t k0 = static_cast<int64_t>(s.fr_n) - 1 - (s.n - first);   // ring indices
        const int64_t k1 = static_cast<int64_t>(s.fr_n) - 1 - (s.n - last);
        const int64_t k = static_cast<int64_t>(s.fr_n) - 1 - (s.n - best);
        if (k0 < 0 || first < warm) continue;   // not held any more, or THR_SPAN_S not yet heard before it
        float flux = 0.0f;
        for (int64_t i = k0; i <= k1 + 1; ++i) flux += s.fr_flux[(s.fr_head + static_cast<int>(i)) & kFramesMask];
        if (flux <= s.fr_thr[(s.fr_head + static_cast<int>(k0)) & kFramesMask]) continue;
        s.peak = flux > s.peak ? flux : s.peak;
        const float strength = s.peak > 0.0f ? (flux / s.peak < 1.0f ? flux / s.peak : 1.0f) : 0.0f;
        const double t1 = s.fr_t[(s.fr_head + static_cast<int>(k)) & kFramesMask];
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
        s.rise = dip(t1);
        s.breadth = s.fr_breadth[(s.fr_head + static_cast<int>(k) + 1) & kFramesMask];
        return strength;
    }
    return 0.0f;
}

float OnsetDetector::step(const ResSpectrum& spec, const Event* events, const float* span_lo, int n_events, float breadth,
                          double dt_d) {
    OnsetState& s = s_;
    const float dt = static_cast<float>(dt_d);
    s.now += dt_d;  // self.now += dt, in float64
    s.dt = dt_d;
    ++s.n;
    s.peak *= std::exp(-dt / PEAK_TAU_S);

    // flux = mean(max(0, log1p(FLUX_GAIN * mag[band]) - prev)) (0 on the first frame); the band's dB
    const int n = s.bin_hi - s.bin_lo;
    float mag[kOnsetMaxBins];
    float sum = 0.0f;
    float power = 0.0f;
    for (int i = 0; i < n; ++i) {
        const float x = spec.mag[s.bin_lo + i];
        mag[i] = std::log1p(FLUX_GAIN * x);
        power += x * x;
        if (s.has_prev) {
            const float d = mag[i] - s.prev[i];
            if (d > 0.0f) sum += d;
        }
    }
    s.flux = (s.has_prev && n > 0) ? sum / static_cast<float>(n) : 0.0f;
    if (n > 0) std::memcpy(s.prev, mag, sizeof(float) * static_cast<size_t>(n));   // guard: GCC 14 (IDF) maybe-uninitialized
    s.has_prev = true;

    // the flux history of the last THR_SPAN_S + 2 dt, decided in double as the Python does; its threshold
    if (s.hist_n == kOnsetHistCap) {  // dt under 8 ms only: never write past the ring
        s.hist_head = (s.hist_head + 1) & kHistMask;
        --s.hist_n;
    }
    {
        const int slot = (s.hist_head + s.hist_n) & kHistMask;
        s.hist_t[slot] = s.now;
        s.hist_f[slot] = s.flux;
        ++s.hist_n;
    }
    while (s.hist_n > 0 && s.hist_t[s.hist_head] < s.now - THR_SPAN_S_F64 - 2.0 * dt_d) {
        s.hist_head = (s.hist_head + 1) & kHistMask;
        --s.hist_n;
    }
    float sorted[kOnsetHistCap] = {};  // (zeroed: GCC cannot see hist_n >= 1 here)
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

    // the frame ring: time, level, breadth, flux, threshold
    const float mean_power = n > 0 ? power / static_cast<float>(n) : 0.0f;
    if (s.fr_n == kOnsetFramesCap) {  // dt under 8 ms only: never write past the ring
        s.fr_head = (s.fr_head + 1) & kFramesMask;
        --s.fr_n;
    }
    {
        const int slot = (s.fr_head + s.fr_n) & kFramesMask;
        s.fr_t[slot] = s.now;
        s.fr_level[slot] = 10.0f * std::log10(mean_power + 1e-12f);
        s.fr_breadth[slot] = breadth;
        s.fr_flux[slot] = s.flux;
        s.fr_thr[slot] = thr;
        ++s.fr_n;
    }
    while (s.fr_n > 0 && s.fr_t[s.fr_head] < s.now - 2.0 * MIN_IOI_S_F64 - ARTIC_DIP_S_F64 - 2.0 * dt_d) {
        s.fr_head = (s.fr_head + 1) & kFramesMask;
        --s.fr_n;
    }
    while (s.times_n > 0 && s.times_t[s.times_head] < s.now - WINDOW_S_F64) {
        s.times_head = (s.times_head + 1) & kTimesMask;
        --s.times_n;
    }

    // the frame's strikes that count, by (frames back, weight): the oldest frame first, then the lighter
    long long per_frame = static_cast<long long>(std::nearbyint(dt_d / s.sub_s));
    if (per_frame < 1) per_frame = 1;
    int64_t hm[kMaxEvents];
    float hw[kMaxEvents];
    int nh = 0;
    for (int i = 0; i < n_events && i < kMaxEvents; ++i) {
        const Event& e = events[i];
        if (e.ring_s != 0.0f || !(span_lo[i] < s.x_hi) || e.strength < ONSET_MIN_STRENGTH) continue;
        const long long subs = static_cast<long long>(std::nearbyint(static_cast<double>(e.age_s) / s.sub_s));
        const int64_t m = static_cast<int64_t>(subs / per_frame);
        const float w = e.strength * e.width;   // its weight
        int j = nh++;
        while (j > 0 && (hm[j - 1] < m || (hm[j - 1] == m && hw[j - 1] > w))) {
            hm[j] = hm[j - 1];
            hw[j] = hw[j - 1];
            --j;
        }
        hm[j] = m;
        hw[j] = w;
    }
    for (int i = 0; i < nh; ++i) {
        if (hm[i] >= s.fr_n) continue;
        const int64_t f = s.n - hm[i];          // its frame and that frame's time (the ring's own)
        const double t = s.fr_t[(s.fr_head + s.fr_n - 1 - static_cast<int>(hm[i])) & kFramesMask];
        if (s.open && t - s.open_first_t < MIN_IOI_S_F64) {
            if (hw[i] > s.open_top) {
                s.open_best = f;
                s.open_best_t = t;
                s.open_top = hw[i];
            }
            s.open_last = f > s.open_last ? f : s.open_last;
            continue;
        }
        if (s.open) push_done();  // past the gathered onset's span: it is complete
        if (t - (s.done_n > 0 ? frame_time(s.done_best[s.done_n - 1]) : s.last_time) >= MIN_IOI_S_F64) {
            s.open = true;
            s.open_first = s.open_best = s.open_last = f;
            s.open_first_t = s.open_best_t = t;
            s.open_top = hw[i];
        }
    }
    int64_t gather = static_cast<int64_t>(std::nearbyint(ONSET_GATHER_S_F64 / dt_d));   // half to even, as round()
    if (gather < 1) gather = 1;
    if (s.open && s.n - s.open_first >= gather) push_done();
    return judge();
}

void OnsetDetector::rebase(float shift) {
    OnsetState& s = s_;
    const double d = static_cast<double>(shift);
    s.now -= d;
    s.last_time -= d;  // -inf stays -inf
    s.open_first_t -= d;
    s.open_best_t -= d;
    for (double& t : s.hist_t) t -= d;
    for (double& t : s.fr_t) t -= d;
    for (double& t : s.times_t) t -= d;
}

}  // namespace prph
