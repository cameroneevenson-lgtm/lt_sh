#include "prph/timbre.h"

#include <cmath>
#include <cstring>

#include "prph_constants.h"

namespace prph {

namespace {
namespace tb = timbre;
constexpr float kTwoPi = 6.28318530717958647692f;
constexpr int kWindow = kAnalyzerWindow;
constexpr int max3(int a, int b, int c) { return a > b ? (a > c ? a : c) : (b > c ? b : c); }
constexpr int kMedianMax = max3(kTimbreMaxFrames, tb::HPSS_FREQ_BINS, tb::HPSS_FREQ_BANDS);  // the longest median

// np.median of n values (sorts v in place): the middle one, or the mean of the two middle ones when n is even.
float median(float* v, int n) {
    for (int i = 1; i < n; ++i) {  // insertion sort: n <= kMedianMax
        const float x = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > x) {
            v[j + 1] = v[j];
            --j;
        }
        v[j + 1] = x;
    }
    const int h = n / 2;
    return (n & 1) ? v[h] : (v[h - 1] + v[h]) * 0.5f;
}

// The median over `span` neighbours of row[i] (np.pad(row, span // 2, mode="edge") then a sliding window).
float sliding_median(const float* row, int n, int i, int span) {
    float v[kMedianMax];
    const int half = span / 2;
    for (int j = 0; j < span; ++j) {
        int k = i - half + j;
        k = k < 0 ? 0 : (k >= n ? n - 1 : k);
        v[j] = row[k];
    }
    return median(v, span);
}

// np.round: half to even (the default rounding mode), then a non-negative mod 12.
int pitch_class_of(float midi) {
    const int r = static_cast<int>(std::nearbyint(midi));
    return ((r % 12) + 12) % 12;
}

float clamp01(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }

}  // namespace

int timbre_hpss_frames(float frame_s) {
    // max(1, ceil(span / frame - 1e-9)) in double; the float quotient carries ~1e-6 relative error (0.34f / 0.02f is
    // 17.0000006 exactly), so the guard is 1e-4: still far below one frame.
    const int n = static_cast<int>(std::ceil(tb::HPSS_TIME_S / frame_s - 1e-4f));
    return n < 1 ? 1 : n;
}

size_t TimbreMeter::history_capacity(int hpss_frames, int bands) {
    const int width = (bands > 0 && bands < kTimbreBins) ? bands : kTimbreBins;
    return static_cast<size_t>(hpss_frames) * static_cast<size_t>(width);
}

bool TimbreMeter::init(float rate, float frame_s, int hpss_frames, int bands, float* history, size_t history_floats,
                       const float (*level_bands)[2]) {
    std::memset(&s_, 0, sizeof(s_));
    TimbreState& s = s_;
    float freqs[kTimbreBins];
    for (int k = 0; k < kTimbreBins; ++k) freqs[k] = static_cast<float>(k) * rate / static_cast<float>(kWindow);
    s.top = 0;
    while (s.top < kTimbreBins && freqs[s.top] < tb::HPSS_MAX_HZ) ++s.top;  // np.searchsorted(freqs, HPSS_MAX_HZ)
    s.hpss_frames = hpss_frames > 0 ? hpss_frames : timbre_hpss_frames(frame_s);
    if (s.hpss_frames > kTimbreMaxFrames || bands < 0 || bands == 1 || bands > kTimbreMaxBands) return false;
    s.bands = bands;
    const int top = s.top;

    for (int b = 0; b < kTimbreLevelBands; ++b) {  // (freqs >= lo) & (freqs < hi): a contiguous range
        int lo = 0;
        while (lo < top && freqs[lo] < level_bands[b][0]) ++lo;
        int hi = lo;
        while (hi < top && freqs[hi] < level_bands[b][1]) ++hi;
        s.level_lo[b] = lo;
        s.level_hi[b] = hi;
    }

    if (bands > 0) {
        // edges = np.geomspace(lo, top_hz, bands + 1) (its ends exact); slot = searchsorted(edges, f, "right") - 1,
        // clipped; the slots that hold a bin renumbered 0.. in order (they rise with the bin).
        const float top_hz = std::fmin(tb::HPSS_MAX_HZ, rate / 2.0f);
        const float log_lo = std::log(tb::HPSS_BANDS_LO_HZ);
        const float log_span = std::log(top_hz) - log_lo;
        float edges[kTimbreMaxBands + 1];
        for (int i = 0; i <= bands; ++i) {
            edges[i] = std::exp(log_lo + log_span * static_cast<float>(i) / static_cast<float>(bands));
        }
        edges[0] = tb::HPSS_BANDS_LO_HZ;
        edges[bands] = top_hz;
        int prev_slot = -1, n = -1;
        for (int k = 0; k < top; ++k) {
            int slot = 0;
            while (slot <= bands && edges[slot] <= freqs[k]) ++slot;
            slot -= 1;
            slot = slot < 0 ? 0 : (slot > bands - 1 ? bands - 1 : slot);
            if (slot != prev_slot) {
                ++n;
                prev_slot = slot;
            }
            s.band_of[k] = static_cast<unsigned char>(n);
            s.band_bins[n] += 1.0f;
        }
        s.n_bands = n + 1;
        if (s.n_bands < 2) return false;
        // each band's centre: the mean log frequency of its bins (from HPSS_BANDS_LO_HZ up). Taken as log(f / lo), not
        // log(f): the weights below divide differences of ~0.05 between centres, and log(f) near 8 would cost them
        // float32's absolute ~5e-7 (2e-5 relative); log(f / lo) is the same quantity offset by a constant.
        float log_f[kTimbreBins];
        float centres[kTimbreMaxBands] = {};
        for (int k = 0; k < top; ++k) {
            log_f[k] = std::log(std::fmax(freqs[k], tb::HPSS_BANDS_LO_HZ) / tb::HPSS_BANDS_LO_HZ);
            centres[s.band_of[k]] += log_f[k];
        }
        for (int b = 0; b < s.n_bands; ++b) centres[b] /= s.band_bins[b];
        for (int k = 0; k < top; ++k) {
            int lower = 0;
            while (lower < s.n_bands && centres[lower] <= log_f[k]) ++lower;  // searchsorted(..., "right")
            lower -= 1;
            lower = lower < 0 ? 0 : (lower > s.n_bands - 2 ? s.n_bands - 2 : lower);
            s.mask_lo[k] = static_cast<short>(lower);
            s.mask_w[k] = clamp01((log_f[k] - centres[lower]) / (centres[lower + 1] - centres[lower]));
        }
        s.width = s.n_bands;
    } else {
        s.width = top;
    }
    if (history == nullptr || history_floats < static_cast<size_t>(s.hpss_frames) * static_cast<size_t>(s.width)) {
        return false;
    }
    s.history = history;

    s.chroma_lo = 0;
    while (s.chroma_lo < top && freqs[s.chroma_lo] < tb::CHROMA_LO_HZ) ++s.chroma_lo;
    s.chroma_hi = s.chroma_lo;
    while (s.chroma_hi < top && freqs[s.chroma_hi] < tb::CHROMA_HI_HZ) ++s.chroma_hi;
    for (int k = s.chroma_lo; k < s.chroma_hi; ++k) {
        s.pitch_class[k] = static_cast<signed char>(pitch_class_of(69.0f + 12.0f * std::log2(freqs[k] / 440.0f)));
    }
    s.bin_hz = freqs[1];
    s.hz_lo = 0;
    while (s.hz_lo < top && freqs[s.hz_lo] < tb::HARMONY_LO_HZ) ++s.hz_lo;
    s.hz_hi = s.chroma_hi - 1;
    for (int i = 0; i < 12; ++i) {
        const float angle = kTwoPi * static_cast<float>((i * 7) % 12) / 12.0f;
        s.unit[i][0] = std::cos(angle);
        s.unit[i][1] = std::sin(angle);
    }
    for (int k = 0; k < top; ++k) {
        s.log_f[k] = std::log(std::fmin(std::fmax(freqs[k], tb::CENTROID_LO_HZ), tb::CENTROID_HI_HZ));
    }
    s.centroid = 0.5f;
    for (int b = 0; b < kTimbreLevelBands; ++b) {
        s.pulse_peak[b] = tb::SILENT;
        s.level_peak_db[b] = -120.0f;
    }
    return true;
}

void TimbreMeter::masks(const float* mag) {
    // Leaves the harmonic mask in s_.harmonic and the percussive one in s_.percussive.
    TimbreState& s = s_;
    const int w = s.width;
    const float* row = mag;
    if (s.bands > 0) {
        for (int b = 0; b < s.n_bands; ++b) s.band[b] = 0.0f;
        for (int k = 0; k < s.top; ++k) s.band[s.band_of[k]] += mag[k];
        for (int b = 0; b < s.n_bands; ++b) s.band[b] /= s.band_bins[b];
        row = s.band;
    }
    std::memcpy(s.history + static_cast<size_t>(s.hist_next) * static_cast<size_t>(w), row,
                static_cast<size_t>(w) * sizeof(float));
    s.hist_next = (s.hist_next + 1) % s.hpss_frames;
    if (s.hist_count < s.hpss_frames) ++s.hist_count;
    const int span = s.bands > 0 ? tb::HPSS_FREQ_BANDS : tb::HPSS_FREQ_BINS;
    float* mh = s.bands > 0 ? s.mh : s.harmonic;
    float* mp = s.bands > 0 ? s.mp : s.percussive;
    float v[kMedianMax];
    for (int j = 0; j < w; ++j) {
        for (int r = 0; r < s.hist_count; ++r) v[r] = s.history[static_cast<size_t>(r) * static_cast<size_t>(w) + static_cast<size_t>(j)];
        const float harm_ref = median(v, s.hist_count);
        const float perc_ref = sliding_median(row, w, j, span);
        const float h2 = harm_ref * harm_ref, p2 = perc_ref * perc_ref;
        const float total = h2 + p2 + 1e-18f;
        mh[j] = h2 / total;
        mp[j] = p2 / total;
    }
    if (s.bands > 0) {
        for (int k = 0; k < s.top; ++k) {
            const int lo = s.mask_lo[k];
            const float wt = s.mask_w[k];
            s.harmonic[k] = s.mh[lo] * (1.0f - wt) + s.mh[lo + 1] * wt;
            s.percussive[k] = s.mp[lo] * (1.0f - wt) + s.mp[lo + 1] * wt;
        }
    }
}

void TimbreMeter::peak_chroma(float* out) const {
    // timbre._peak_chroma: the harmonic part's local maxima in hz_lo .. hz_hi over PEAK_FLOOR of the strongest, each on
    // the class of its parabola-interpolated frequency, weighted by power, normalised.
    const TimbreState& s = s_;
    const float* h = s.harmonic;
    for (int c = 0; c < 12; ++c) out[c] = 0.0f;
    float top = h[s.hz_lo];
    for (int k = s.hz_lo + 1; k <= s.hz_hi; ++k) top = std::fmax(top, h[k]);
    if (top <= 0.0f) return;
    float total = 0.0f;
    for (int k = s.hz_lo; k <= s.hz_hi; ++k) {
        const float b0 = h[k];
        if (!(b0 > h[k - 1] && b0 >= h[k + 1] && b0 > tb::PEAK_FLOOR * top)) continue;
        const float a = std::log(h[k - 1] + 1e-12f), b = std::log(b0 + 1e-12f), c = std::log(h[k + 1] + 1e-12f);
        const float delta = std::fmax(-0.5f, std::fmin(0.5f, 0.5f * (a - c) / std::fmin(a - 2.0f * b + c, -1e-12f)));
        const float midi = 69.0f + 12.0f * std::log2((static_cast<float>(k) + delta) * s.bin_hz / 440.0f);
        out[pitch_class_of(midi)] += b0 * b0;
    }
    for (int c = 0; c < 12; ++c) total += out[c];
    if (total > 0.0f) {
        for (int c = 0; c < 12; ++c) out[c] /= total;
    } else {
        for (int c = 0; c < 12; ++c) out[c] = 0.0f;
    }
}

void TimbreMeter::step(const float* spectrum, float dt, TimbreFrame& out) {
    TimbreState& s = s_;
    const int top = s.top;
    const float* mag = spectrum;
    masks(mag);
    float energy = 0.0f, h_e = 0.0f, p_e = 0.0f;
    for (int k = 0; k < top; ++k) {
        s.harmonic[k] *= mag[k];
        s.percussive[k] *= mag[k];
        energy += mag[k] * mag[k];
        h_e += s.harmonic[k] * s.harmonic[k];
        p_e += s.percussive[k] * s.percussive[k];
    }
    for (int k = top; k < kTimbreBins; ++k) s.percussive[k] = 0.0f;
    const bool loud = energy > tb::SILENT;
    const float attack = 1.0f - std::exp(-dt / tb::LEVEL_ATTACK_TAU_S);
    const float release = 1.0f - std::exp(-dt / tb::LEVEL_RELEASE_TAU_S);

    if (loud) {
        const float share = p_e / (h_e + p_e + 1e-18f);
        s.perc_share += (share - s.perc_share) * std::fmin(1.0f, dt / tb::PERC_TAU_S);
    }

    for (int i = 0; i < kTimbreLevelBands; ++i) {
        const int lo = s.level_lo[i], hi = s.level_hi[i];
        float whole = 0.0f, pe = 0.0f;
        if (hi > lo) {
            float sm = 0.0f, sp = 0.0f;
            for (int k = lo; k < hi; ++k) {
                sm += mag[k] * mag[k];
                sp += s.percussive[k] * s.percussive[k];
            }
            const float n = static_cast<float>(hi - lo);
            whole = std::sqrt(sm / n);
            pe = std::sqrt(sp / n);
        }
        const float db = 20.0f * std::log10(whole + 1e-12f);
        s.level_peak_db[i] = std::fmax(db, s.level_peak_db[i] - tb::LEVEL_PEAK_FALL_DB_S * dt);
        const float target =
            loud ? std::fmin(1.0f, std::pow(10.0f, tb::LEVEL_POWER * (db - s.level_peak_db[i]) / 20.0f)) : 0.0f;
        const float rate = target > s.levels[i] ? attack : release;
        s.levels[i] += (target - s.levels[i]) * rate;
        s.pulse_peak[i] = std::fmax(std::fmax(pe, s.pulse_peak[i] * std::exp(-dt / tb::PULSE_PEAK_TAU_S)), tb::SILENT);
        s.pulse[i] = std::fmax(s.pulse[i] * std::exp(-dt / tb::PULSE_DECAY_S), pe / s.pulse_peak[i]);
    }

    for (int c = 0; c < 12; ++c) out.chroma_now[c] = 0.0f;
    if (loud) {
        float chroma[12] = {};
        for (int k = s.chroma_lo; k < s.chroma_hi; ++k) chroma[s.pitch_class[k]] += s.harmonic[k] * s.harmonic[k];
        float sum = 0.0f;
        for (float c : chroma) sum += c;
        if (sum > 0.0f) {
            const float ease = std::fmin(1.0f, dt / tb::CHROMA_TAU_S);
            for (int c = 0; c < 12; ++c) s.chroma[c] += (chroma[c] / sum - s.chroma[c]) * ease;
        }
        peak_chroma(out.chroma_now);
        float wsum = 0.0f, wlog = 0.0f;
        for (int k = 0; k < top; ++k) {
            wsum += mag[k];
            wlog += mag[k] * s.log_f[k];
        }
        const float centroid_log = wlog / std::fmax(wsum, 1e-18f);
        const float log_lo = std::log(tb::CENTROID_LO_HZ);
        const float centroid = (centroid_log - log_lo) / (std::log(tb::CENTROID_HI_HZ) - log_lo);
        s.centroid += (centroid - s.centroid) * std::fmin(1.0f, dt / tb::CENTROID_TAU_S);
    }

    float vx = 0.0f, vy = 0.0f, csum = 0.0f;
    for (int c = 0; c < 12; ++c) {
        vx += s.chroma[c] * s.unit[c][0];
        vy += s.chroma[c] * s.unit[c][1];
        csum += s.chroma[c];
    }
    float hue = std::fmod(std::atan2(vy, vx) / kTwoPi, 1.0f);  // Python's % 1.0: into [0, 1)
    if (hue < 0.0f) hue += 1.0f;
    out.key_hue = hue;
    out.tonal = std::fmin(1.0f, std::hypot(vx, vy) / std::fmax(csum, 1e-9f) * 2.0f);
    out.percussive = s.percussive;
    out.perc_share = s.perc_share;
    out.centroid = clamp01(s.centroid);
    for (int i = 0; i < kTimbreLevelBands; ++i) {
        out.pulse[i] = s.pulse[i];
        out.levels[i] = s.levels[i];
    }
    for (int c = 0; c < 12; ++c) out.chroma[c] = s.chroma[c];
}

}  // namespace prph
