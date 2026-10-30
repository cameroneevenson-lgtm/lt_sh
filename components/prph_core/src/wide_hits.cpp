#include "prph/wide_hits.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace prph {

namespace {
namespace wh = wide_hits;
constexpr double kPi = 3.14159265358979323846;
constexpr int kNever = -1000000000;  // the Python's _last = -(10 ** 9)

// tempo.x_of_hz: where a pitch sits along the strip, 0..1 (the ticks' layout, low to high, a third of the strip per TICK_BANDS).
float x_of_hz(float hz) {
    for (int third = 0; third < 3; ++third) {
        const float lo = tempo::TICK_BANDS[third][0];
        const float hi = tempo::TICK_BANDS[third][1];
        if (hz < hi || third == 2) {
            const float x = (static_cast<float>(third) + std::log(std::fmax(hz, lo) / lo) / std::log(hi / lo)) / 3.0f;
            return std::fmin(1.0f, std::fmax(0.0f, x));
        }
    }
    return 1.0f;
}

// numpy.median of n floats (n <= kWideMaxSpan): sorts `v` in place.
float median(float* v, int n) {
    for (int i = 1; i < n; ++i) {
        const float x = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > x) {
            v[j + 1] = v[j];
            --j;
        }
        v[j + 1] = x;
    }
    if (n % 2 == 1) return v[n / 2];
    return (v[n / 2 - 1] + v[n / 2]) * 0.5f;
}

// The bins within WIDE_PARTIAL_REACH_OCT of hz, as [a, b]; the count (0 when none).
int reach(const WideHitsState& s, float hz, int& a, int& b) {
    const float k = std::exp2(wh::WIDE_PARTIAL_REACH_OCT);
    const float lo = hz / k;
    const float hi = hz * k;
    a = -1;
    b = -2;
    for (int i = 0; i < s.n_sel; ++i) {
        if (s.freqs[i] >= lo && s.freqs[i] <= hi) {
            if (a < 0) a = i;
            b = i;
        }
    }
    return a < 0 ? 0 : b - a + 1;
}

}  // namespace

void WideHits::init(float rate) {
    WideHitsState& s = s_;
    std::memset(&s, 0, sizeof(s));
    const double r = static_cast<double>(rate);
    s.window = kWideWindow;
    s.hop = static_cast<int>(std::nearbyint(r * static_cast<double>(wh::WIDE_HOP_S)));  // round(): half to even, as Python
    const double hop_s = static_cast<double>(s.hop) / r;
    // wled_types.frames_spanning in float64
    auto spanning = [hop_s](double span_s) {
        const double n = std::ceil(span_s / hop_s - 1e-9);
        return n < 1.0 ? 1 : static_cast<int>(n);
    };
    s.span_steps = std::min(spanning(static_cast<double>(wh::WIDE_SPAN_S)), kWideMaxSpan);
    s.gap_steps = spanning(static_cast<double>(wh::WIDE_GAP_S));
    s.peak_decay = static_cast<float>(std::exp(-hop_s / static_cast<double>(wh::WIDE_PEAK_TAU_S)));
    s.curve = nullptr;
    // np.hanning(N): 0.5 + 0.5 cos(pi n / (N - 1)) for n = 1 - N, 3 - N .. N - 1
    for (int i = 0; i < kWideWindow; ++i) {
        const double n = static_cast<double>(1 - kWideWindow + 2 * i);
        s.hann[i] = static_cast<float>(0.5 + 0.5 * std::cos(kPi * n / static_cast<double>(kWideWindow - 1)));
    }
    // np.fft.rfftfreq(N, 1 / rate), the bins in WIDE_LO_HZ .. WIDE_HI_HZ
    const double val = 1.0 / (static_cast<double>(kWideWindow) * (1.0 / r));
    double freqs[kWideMaxSel];
    s.n_sel = 0;
    s.first_bin = -1;
    for (int k = 0; k < kWideBins; ++k) {
        const double f = static_cast<double>(k) * val;
        if (f >= static_cast<double>(wh::WIDE_LO_HZ) && f <= static_cast<double>(wh::WIDE_HI_HZ)) {
            if (s.first_bin < 0) s.first_bin = k;
            if (s.n_sel < kWideMaxSel) {
                freqs[s.n_sel] = f;
                s.freqs[s.n_sel] = static_cast<float>(f);
                ++s.n_sel;
            }
        }
    }
    // np.geomspace(WIDE_LO_HZ, WIDE_HI_HZ, WIDE_BANDS + 1): 10 ** linspace(log10 lo, log10 hi), the ends exact
    double edges[wh::WIDE_BANDS + 1];
    const double log_lo = std::log10(static_cast<double>(wh::WIDE_LO_HZ));
    const double log_hi = std::log10(static_cast<double>(wh::WIDE_HI_HZ));
    const double step = (log_hi - log_lo) / static_cast<double>(wh::WIDE_BANDS);
    for (int k = 0; k <= wh::WIDE_BANDS; ++k) {
        edges[k] = std::pow(10.0, k == wh::WIDE_BANDS ? log_hi : static_cast<double>(k) * step + log_lo);
    }
    edges[0] = static_cast<double>(wh::WIDE_LO_HZ);
    edges[wh::WIDE_BANDS] = static_cast<double>(wh::WIDE_HI_HZ);
    int n = 0;
    for (int k = 0; k < wh::WIDE_BANDS; ++k) {
        int first = -1, last = -1;
        double log_sum = 0.0;
        for (int i = 0; i < s.n_sel; ++i) {
            if (freqs[i] >= edges[k] && freqs[i] < edges[k + 1]) {
                if (first < 0) first = i;
                last = i;
                log_sum += std::log(freqs[i]);
            }
        }
        if (first < 0) continue;  // narrower than a bin: dropped
        const double centre = std::exp(log_sum / static_cast<double>(last - first + 1));
        s.start[n] = first;
        s.end[n] = last + 1;
        s.count[n] = static_cast<float>(last - first + 1);
        s.centres[n] = static_cast<float>(centre);
        s.log_centres[n] = static_cast<float>(std::log(centre));
        ++n;
    }
    s.n_bands = n;
    s.last = kNever;
}

const WideSub* WideHits::last_sub() const {
    if (s_.s_count == 0) return nullptr;
    return &s_.subs[(s_.s_head + s_.s_count - 1) % 3];
}

bool WideHits::step(const float* samples, size_t n, const WideScratch& scratch, WideHit& out) {
    WideHitsState& s = s_;
    bool found = false;
    for (size_t i = 0; i < n; ++i) {
        s.buf[s.head] = samples[i];
        s.head = (s.head + 1) % kWideWindow;
        if (++s.carry == s.hop) {
            s.carry = 0;
            WideHit hit;
            if (sub_step(scratch, hit) && (!found || hit.strength > out.strength)) {
                out = hit;
                found = true;
            }
        }
    }
    return found;
}

// WideHits._read: this sub-step's reading into `sub`.
void WideHits::read(const WideScratch& scratch, WideSub& sub) {
    WideHitsState& s = s_;
    for (int i = 0; i < kWideWindow; ++i) scratch.frame[i] = s.buf[(s.head + i) % kWideWindow] * s.hann[i];
    fft_.forward(scratch.frame, scratch.work, scratch.out);
    // The rise of log1p(FLUX_GAIN x magnitude) goes into frame (the windowed samples are done), the linear rise into sub.
    float* rise = scratch.frame;
    for (int j = 0; j < s.n_sel; ++j) {
        const int k = s.first_bin + j;
        float re = scratch.out[2 * k];
        float im = scratch.out[2 * k + 1];
        if (s.curve != nullptr) {  // the complex spectrum scaled by a real curve, then |.|
            re *= s.curve[k];
            im *= s.curve[k];
        }
        const float mag = std::sqrt(re * re + im * im);
        const float lmag = std::log1p(tempo::FLUX_GAIN * mag);
        if (s.has_prev) {
            rise[j] = std::fmax(0.0f, lmag - s.prev[j]);
            sub.lin_rise[j] = std::fmax(0.0f, mag - s.prev_mag[j]);
        } else {
            rise[j] = 0.0f;
            sub.lin_rise[j] = 0.0f;
        }
        s.prev[j] = lmag;
        s.prev_mag[j] = mag;
    }
    s.has_prev = true;
    float lin[kWideMaxBands];
    float lin_max = 0.0f, energy_sum = 0.0f;
    for (int b = 0; b < s.n_bands; ++b) {
        float r = 0.0f, l = 0.0f;
        for (int j = s.start[b]; j < s.end[b]; ++j) {
            r += rise[j];
            l += sub.lin_rise[j];
        }
        sub.bands[b] = r / s.count[b];
        lin[b] = l / s.count[b];
        lin_max = std::fmax(lin_max, lin[b]);
        energy_sum += sub.bands[b];
    }
    sub.n_rising = 0;
    float top = 0.0f, low = 0.0f;
    for (int b = 0; b < s.n_bands; ++b) {
        const bool audible = lin_max > 0.0f && lin[b] >= wh::WIDE_MASK * lin_max;
        const bool up = sub.bands[b] > wh::WIDE_BAND_RISE && audible;
        sub.rising[b] = up ? 1 : 0;
        if (!up) continue;
        if (sub.n_rising == 0) {
            top = low = s.centres[b];
        } else {
            top = std::fmax(top, s.centres[b]);
            low = std::fmin(low, s.centres[b]);
        }
        ++sub.n_rising;
    }
    sub.top = top;
    sub.span = sub.n_rising > 0 ? std::log2(top / low) : 0.0f;
    sub.energy = energy_sum / static_cast<float>(s.n_bands);
    sub.share = static_cast<float>(sub.n_rising) / static_cast<float>(s.n_bands);
    sub.n = s.steps;
}

bool WideHits::sub_step(const WideScratch& scratch, WideHit& out) {
    WideHitsState& s = s_;
    // subs is a ring of three: the new reading takes the next free slot, or the oldest one's
    int slot;
    if (s.s_count < 3) {
        slot = (s.s_head + s.s_count) % 3;
        ++s.s_count;
    } else {
        slot = s.s_head;
        s.s_head = (s.s_head + 1) % 3;
    }
    WideSub& sub = s.subs[slot];
    read(scratch, sub);
    ++s.steps;
    // energies is a ring of span_steps
    if (s.e_count < s.span_steps) {
        s.energies[(s.e_head + s.e_count) % s.span_steps] = sub.energy;
        ++s.e_count;
    } else {
        s.energies[s.e_head] = sub.energy;
        s.e_head = (s.e_head + 1) % s.span_steps;
    }
    s.peak *= s.peak_decay;
    if (s.s_count < 3) return false;
    const float e0 = s.subs[s.s_head].energy;
    const WideSub& cand = s.subs[(s.s_head + 1) % 3];
    const float e2 = s.subs[(s.s_head + 2) % 3].energy;
    if (!(cand.energy >= e0 && cand.energy >= e2 && cand.share >= wh::WIDE_MIN_SHARE && cand.span >= wh::WIDE_MIN_OCTAVES &&
          cand.top >= wh::WIDE_TOP_HZ && cand.n - s.last >= s.gap_steps)) {
        return false;
    }
    float recent[kWideMaxSpan];
    for (int i = 0; i < s.e_count; ++i) recent[i] = s.energies[i];  // the order does not matter to a median
    const float med = median(recent, s.e_count);
    for (int i = 0; i < s.e_count; ++i) recent[i] = std::fabs(s.energies[i] - med);
    const float mad = median(recent, s.e_count);
    const float thr = std::fmax(wh::WIDE_RATIO * med, med + wh::WIDE_JITTER * mad) + wh::WIDE_FLOOR * s.peak;
    if (cand.energy <= thr) return false;
    // the gate is the margin over the threshold itself, not over the running peak
    if ((cand.energy - thr) / std::fmax(wh::WIDE_MIN_SPAN * thr, 1e-12f) < wh::WIDE_MIN_STRENGTH) return false;
    const float peak = std::fmax(s.peak, cand.energy);
    const float strength = std::fmin(
        1.0f, std::fmax(0.0f, (cand.energy - thr) / std::fmax(std::fmax(peak - thr, wh::WIDE_MIN_SPAN * thr), 1e-12f)));
    s.last = cand.n;
    s.peak = peak;
    ++s.events;
    build_hit(cand, strength, out);
    return true;
}

// WideHits._hit and partials(): the centre (the rising bands' log-mean weighted by their rise) and the partials.
void WideHits::build_hit(const WideSub& sub, float strength, WideHit& out) const {
    const WideHitsState& s = s_;
    float wsum = 0.0f, lsum = 0.0f;
    for (int b = 0; b < s.n_bands; ++b) {
        if (!sub.rising[b]) continue;
        wsum += sub.bands[b];
        lsum += sub.bands[b] * s.log_centres[b];
    }
    const float fc = std::exp(lsum / wsum);
    out.strength = strength;
    out.x_centre = x_of_hz(fc);
    out.fc_hz = fc;
    out.share = sub.share;
    out.n_partials = 0;
    for (int i = 0; i < kWideMaxPartials; ++i) out.partial_x[i] = out.partial_strength[i] = 0.0f;

    int ca = 0, cb = 0;
    if (reach(s, fc, ca, cb) == 0) return;
    float total = 0.0f;
    for (int i = ca; i <= cb; ++i) total += sub.lin_rise[i];
    if (!(total > 0.0f)) return;
    float fx[6], fs[6];
    int nf = 0;
    for (float k : wh::WIDE_PARTIAL_OCTAVES) {
        const float hz = fc * std::exp2(k);
        if (!(wh::WIDE_LO_HZ <= hz && hz <= wh::WIDE_PARTIAL_HI_HZ)) continue;
        int na = 0, nb = 0;
        const int cnt = reach(s, hz, na, nb);
        if (cnt < wh::WIDE_PARTIAL_MIN_BINS) continue;
        if (!(na - cb > wh::WIDE_PARTIAL_GAP_BINS || ca - nb > wh::WIDE_PARTIAL_GAP_BINS)) continue;  // _apart
        float near_sum = 0.0f;
        for (int i = na; i <= nb; ++i) near_sum += sub.lin_rise[i];
        const float share = near_sum / total;
        if (share >= wh::WIDE_PARTIAL_SHARE) {
            fx[nf] = x_of_hz(hz);
            fs[nf] = strength * std::fmin(wh::WIDE_PARTIAL_CAP, share);
            ++nf;
        }
    }
    // strongest first; a stable insertion sort keeps WIDE_PARTIAL_OCTAVES' order among equals
    for (int i = 1; i < nf; ++i) {
        const float x = fx[i], v = fs[i];
        int j = i - 1;
        while (j >= 0 && fs[j] < v) {
            fx[j + 1] = fx[j];
            fs[j + 1] = fs[j];
            --j;
        }
        fx[j + 1] = x;
        fs[j + 1] = v;
    }
    out.n_partials = std::min(nf, kWideMaxPartials);
    for (int i = 0; i < out.n_partials; ++i) {
        out.partial_x[i] = fx[i];
        out.partial_strength[i] = fs[i];
    }
}

}  // namespace prph
