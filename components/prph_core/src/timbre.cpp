#include "prph/timbre.h"

#include <cmath>
#include <cstring>

#include "prph_constants.h"

namespace prph {

namespace {
namespace tb = timbre;
constexpr float kTwoPi = 6.28318530717958647692f;
constexpr int kMedianMax = kTimbreMaxFrames > tb::HPSS_FREQ_BINS ? kTimbreMaxFrames : tb::HPSS_FREQ_BINS;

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
int pitch_class_of(double midi) {
    const long r = std::lrint(midi);
    return static_cast<int>(((r % 12) + 12) % 12);
}

float clamp01(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }

// np.quantile(v, q) ('linear') of n sorted values, numpy's lerp included (b - (b - a) (1 - t) from t = 0.5 on).
float sorted_quantile(const float* v, int n, float q) {
    const float pos = q * static_cast<float>(n - 1);
    int lo = static_cast<int>(pos);
    if (lo >= n - 1) return v[n - 1];
    const float t = pos - static_cast<float>(lo);
    const float a = v[lo], b = v[lo + 1], diff = b - a;
    return t >= 0.5f ? b - diff * (1.0f - t) : a + diff * t;
}

// timbre.reach: how far a band this many dB under the loudest band counts, `floor_db` under it reading 0.
float reach(float below_loudest_db, float floor_db) {
    return clamp01((below_loudest_db + floor_db) / tb::LEVEL_FLOOR_SPAN_DB);
}

}  // namespace

int timbre_hpss_frames(float frame_s) {
    // max(1, ceil(span / frame - 1e-9)) in double; the float quotient carries ~1e-6 relative error (0.34f / 0.02f is
    // 17.0000006 exactly), so the guard is 1e-4: still far below one frame.
    const int n = static_cast<int>(std::ceil(tb::HPSS_TIME_S / frame_s - 1e-4f));
    return n < 1 ? 1 : n;
}

int timbre_low_hold_frames(float frame_s) {
    // as timbre_hpss_frames: max(1, ceil(LOW_HOLD_S / frame - 1e-9)), the guard widened for the float quotient
    const int n = static_cast<int>(std::ceil(tb::LOW_HOLD_S / frame_s - 1e-4f));
    return n < 1 ? 1 : n;
}

size_t TimbreMeter::history_capacity(int hpss_frames) {
    return static_cast<size_t>(hpss_frames) * static_cast<size_t>(kTimbreBins);
}

bool TimbreMeter::init(float rate, float frame_s, int hpss_frames, float* history, size_t history_floats,
                       const float (*level_bands)[2]) {
    std::memset(&s_, 0, sizeof(s_));
    TimbreState& s = s_;
    // the bin centres in double (resonator.design's f): the masks below compare them as the Python does
    double f[kTimbreBins];
    const int irate = static_cast<int>(std::lround(rate));
    for (int k = 0; k < kTimbreBins; ++k) {
        ResBinInfo info{};
        if (!res_bin_info(irate, k, info)) return false;
        f[k] = info.hz;
    }
    s.top = 0;
    while (s.top < kTimbreBins && f[s.top] < static_cast<double>(tb::HPSS_MAX_HZ)) ++s.top;  // searchsorted
    s.hpss_frames = hpss_frames > 0 ? hpss_frames : timbre_hpss_frames(frame_s);
    if (s.hpss_frames > kTimbreMaxFrames) return false;
    const int top = s.top;
    if (top < 2 || history == nullptr ||
        history_floats < static_cast<size_t>(s.hpss_frames) * static_cast<size_t>(kTimbreBins)) {
        return false;
    }
    s.history = history;

    for (int b = 0; b < kTimbreLevelBands; ++b) {  // (f >= lo) & (f < hi): a contiguous range
        int lo = 0;
        while (lo < top && f[lo] < static_cast<double>(level_bands[b][0])) ++lo;
        int hi = lo;
        while (hi < top && f[hi] < static_cast<double>(level_bands[b][1])) ++hi;
        s.level_lo[b] = lo;
        s.level_hi[b] = hi;
    }
    s.chroma_lo = 0;
    while (s.chroma_lo < top && f[s.chroma_lo] < static_cast<double>(tb::CHROMA_LO_HZ)) ++s.chroma_lo;
    s.chroma_hi = s.chroma_lo;
    while (s.chroma_hi < top && f[s.chroma_hi] < static_cast<double>(tb::CHROMA_HI_HZ)) ++s.chroma_hi;
    for (int k = 0; k < top; ++k) {
        s.pitch_class[k] = static_cast<signed char>(pitch_class_of(69.0 + 12.0 * std::log2(f[k] / 440.0)));
    }
    s.hz_lo = 0;
    while (s.hz_lo < top && f[s.hz_lo] < static_cast<double>(tb::HARMONY_LO_HZ)) ++s.hz_lo;
    s.hz_hi = s.chroma_hi - 1;
    s.low_hold = timbre_low_hold_frames(frame_s);
    if (s.low_hold > kTimbreMaxLowHold) return false;                            // low_run saturates at it
    // the steadiness test's level ratio a frame: LOW_STEP_DB_S x frame_s dB (timbre.TimbreMeter._low_step_ratio)
    s.low_step_ratio = static_cast<float>(
        std::pow(10.0, static_cast<double>(tb::LOW_STEP_DB_S) * static_cast<double>(frame_s) / 20.0));
    if (s.hz_lo < 1 || s.hz_hi + 1 >= top || s.hz_hi < s.hz_lo) return false;  // chroma_now reads one bin either side
    if (s.chroma_lo < 1 || s.chroma_lo >= s.hz_lo) return false;                 // and its low notes' too
    for (int i = 0; i < 12; ++i) {
        const float angle = kTwoPi * static_cast<float>((i * 7) % 12) / 12.0f;
        s.unit[i][0] = std::cos(angle);
        s.unit[i][1] = std::sin(angle);
    }
    // resonator.design's span: each bin's share of the axis between the log midpoints (the series is geometric, so the
    // ends' outer edges are f0^2 / edge_0 and f_last^2 / edge_last, as the Python's at a rate with no air bins)
    for (int k = 0; k < top; ++k) {
        const double lower = k > 0 ? std::sqrt(f[k] * f[k - 1]) : f[0] * f[0] / std::sqrt(f[0] * f[1]);
        const double upper = k + 1 < kTimbreBins ? std::sqrt(f[k] * f[k + 1])
                                                 : f[k] * f[k] / std::sqrt(f[k] * f[k - 1]);
        s.span[k] = static_cast<float>(upper - lower);
        const double clipped = std::fmin(std::fmax(f[k], static_cast<double>(tb::CENTROID_LO_HZ)),
                                         static_cast<double>(tb::CENTROID_HI_HZ));
        s.log_f[k] = static_cast<float>(std::log(clipped));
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
    const int w = s.top;
    std::memcpy(s.history + static_cast<size_t>(s.hist_next) * static_cast<size_t>(kTimbreBins), mag,
                static_cast<size_t>(w) * sizeof(float));
    s.hist_next = (s.hist_next + 1) % s.hpss_frames;
    if (s.hist_count < s.hpss_frames) ++s.hist_count;
    float v[kMedianMax];
    for (int j = 0; j < w; ++j) {
        for (int r = 0; r < s.hist_count; ++r) {
            v[r] = s.history[static_cast<size_t>(r) * static_cast<size_t>(kTimbreBins) + static_cast<size_t>(j)];
        }
        const float harm_ref = median(v, s.hist_count);          // sorts v: the floor's quantile reads it too
        s.floor[j] = std::fmin(sorted_quantile(v, s.hist_count, tb::HPSS_FLOOR_Q), mag[j]);
        const float perc_ref = sliding_median(mag, w, j, tb::HPSS_FREQ_BINS);
        const float h2 = harm_ref * harm_ref, p2 = perc_ref * perc_ref;
        const float total = h2 + p2 + 1e-18f;
        s.harmonic[j] = h2 / total;
        s.percussive[j] = p2 / total;
    }
}

int TimbreMeter::bin_class(const float* ifreq, int k) const {
    // timbre.TimbreMeter._classes: the class of the bin's instantaneous frequency where that is a positive number (NaN
    // fails the test), else the centre's.
    const float hz = ifreq[k];
    if (hz > 0.0f && std::isfinite(hz)) return pitch_class_of(69.0f + 12.0f * std::log2(hz / 440.0f));
    return s_.pitch_class[k];
}

void TimbreMeter::peak_chroma(const float* ifreq, float* out) {
    // timbre._peak_chroma: the harmonic part's local maxima in hz_lo .. hz_hi over PEAK_FLOOR of the strongest, each on
    // the class of its instantaneous frequency, weighted by power; then the held low notes in chroma_lo .. hz_lo - 1
    // (local maxima over PEAK_FLOOR of the stronger band's strongest, harmonic and steady for low_hold frames) at
    // LOW_WEIGHT of their power, ramped in by their share; normalised. Moves the low bins' runs (low_run, saturating at
    // low_hold): step() calls it on every loud frame and resets the runs on a silent one.
    TimbreState& s = s_;
    const float* h = s.harmonic;
    for (int c = 0; c < 12; ++c) out[c] = 0.0f;
    float top = h[s.hz_lo];
    for (int k = s.hz_lo + 1; k <= s.hz_hi; ++k) top = std::fmax(top, h[k]);
    float low_top = h[s.chroma_lo];
    for (int k = s.chroma_lo + 1; k < s.hz_lo; ++k) low_top = std::fmax(low_top, h[k]);
    const float floor = tb::PEAK_FLOOR * std::fmax(top, low_top);
    // every low bin's run moves on each loud frame, whether or not anything above HARMONY_LO_HZ peaks
    for (int k = s.chroma_lo; k < s.hz_lo; ++k) {
        const float b0 = h[k];
        const bool held_now = b0 > h[k - 1] && b0 >= h[k + 1] && b0 > floor && s.steady[k];
        const int run = held_now ? s.low_run[k] + 1 : 0;
        s.low_run[k] = static_cast<unsigned char>(run < s.low_hold ? run : s.low_hold);
    }
    float high = 0.0f;
    if (top > 0.0f) {
        for (int k = s.hz_lo; k <= s.hz_hi; ++k) {
            const float b0 = h[k];
            if (!(b0 > h[k - 1] && b0 >= h[k + 1] && b0 > tb::PEAK_FLOOR * top)) continue;
            out[bin_class(ifreq, k)] += b0 * b0;
        }
        for (int c = 0; c < 12; ++c) high += out[c];
    }
    float under[12] = {};
    float low_total = 0.0f;
    bool any = false;
    for (int k = s.chroma_lo; k < s.hz_lo; ++k) {
        if (s.low_run[k] < s.low_hold) continue;
        under[bin_class(ifreq, k)] += h[k] * h[k];
        any = true;
    }
    if (any) {
        for (int c = 0; c < 12; ++c) low_total += under[c];
        const float share = low_total / (low_total + high + 1e-18f);
        const float w = tb::LOW_WEIGHT * clamp01((share - tb::LOW_SHARE_LO) / (tb::LOW_SHARE_HI - tb::LOW_SHARE_LO));
        for (int c = 0; c < 12; ++c) out[c] += under[c] * w;
    }
    float total = 0.0f;
    for (int c = 0; c < 12; ++c) total += out[c];
    if (total > 0.0f) {
        for (int c = 0; c < 12; ++c) out[c] /= total;
    } else {
        for (int c = 0; c < 12; ++c) out[c] = 0.0f;
    }
}

void TimbreMeter::step(const ResSpectrum& spec, float dt, TimbreFrame& out) {
    TimbreState& s = s_;
    const int top = s.top;
    const float* mag = spec.mag;
    masks(mag);
    // the low bins: held (harmonic mask >= LOW_HARMONIC) and steady (level within LOW_STEP_DB_S x frame_s dB of the
    // last frame's)
    for (int k = s.chroma_lo; k < s.hz_lo; ++k) {
        s.steady[k] = s.harmonic[k] >= tb::LOW_HARMONIC && mag[k] <= s.prev_mag[k] * s.low_step_ratio &&
                      s.prev_mag[k] <= mag[k] * s.low_step_ratio;
    }
    float energy = 0.0f, h_e = 0.0f, p_e = 0.0f;
    for (int k = 0; k < top; ++k) {
        s.harmonic[k] *= mag[k];
        // a bin is percussive only as far as it rose over its own floor in the harmonic median's frames (M5)
        s.percussive[k] = std::fmin(s.percussive[k] * mag[k], mag[k] - s.floor[k]);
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

    float whole_db[kTimbreLevelBands], perc[kTimbreLevelBands];
    float loudest = -1e30f;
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
        whole_db[i] = 20.0f * std::log10(whole + 1e-12f);
        perc[i] = pe;
        loudest = std::fmax(loudest, whole_db[i]);
    }
    for (int i = 0; i < kTimbreLevelBands; ++i) {
        const float db = whole_db[i], pe = perc[i];
        s.level_peak_db[i] = std::fmax(db, s.level_peak_db[i] - tb::LEVEL_PEAK_FALL_DB_S * dt);
        const float target =
            loud ? std::fmin(1.0f, std::pow(10.0f, tb::LEVEL_POWER * (db - s.level_peak_db[i]) / 20.0f)) *
                       reach(db - loudest, tb::LEVEL_FLOOR_DB)
                 : 0.0f;
        const float rate = target > s.levels[i] ? attack : release;
        s.levels[i] += (target - s.levels[i]) * rate;
        s.pulse_peak[i] = std::fmax(std::fmax(pe, s.pulse_peak[i] * std::exp(-dt / tb::PULSE_PEAK_TAU_S)), tb::SILENT);
        const float hit = pe / s.pulse_peak[i] * reach(20.0f * std::log10(pe + 1e-12f) - loudest, tb::PULSE_FLOOR_DB);
        s.pulse[i] = std::fmax(s.pulse[i] * std::exp(-dt / tb::PULSE_DECAY_S), hit);
    }

    for (int c = 0; c < 12; ++c) out.chroma_now[c] = 0.0f;
    if (loud) {
        float chroma[12] = {};
        for (int k = s.chroma_lo; k < s.chroma_hi; ++k) chroma[bin_class(spec.ifreq, k)] += s.harmonic[k] * s.harmonic[k];
        float sum = 0.0f;
        for (float c : chroma) sum += c;
        if (sum > 0.0f) {
            const float ease = std::fmin(1.0f, dt / tb::CHROMA_TAU_S);
            for (int c = 0; c < 12; ++c) s.chroma[c] += (chroma[c] / sum - s.chroma[c]) * ease;
        }
        peak_chroma(spec.ifreq, out.chroma_now);
        float wsum = 0.0f, wlog = 0.0f;
        for (int k = 0; k < top; ++k) {
            const float w = mag[k] * s.span[k];
            wsum += w;
            wlog += w * s.log_f[k];
        }
        const float centroid_log = wlog / std::fmax(wsum, 1e-18f);
        const float log_lo = std::log(tb::CENTROID_LO_HZ);
        const float centroid = (centroid_log - log_lo) / (std::log(tb::CENTROID_HI_HZ) - log_lo);
        s.centroid += (centroid - s.centroid) * std::fmin(1.0f, dt / tb::CENTROID_TAU_S);
    } else {
        // a silent frame breaks every held low note (peak_chroma moves the runs on a loud one)
        for (int k = 0; k < kTimbreBins; ++k) s.low_run[k] = 0;
    }
    std::memcpy(s.prev_mag, mag, static_cast<size_t>(top) * sizeof(float));

    float vx = 0.0f, vy = 0.0f, csum = 0.0f;
    for (int c = 0; c < 12; ++c) {
        vx += s.chroma[c] * s.unit[c][0];
        vy += s.chroma[c] * s.unit[c][1];
        csum += s.chroma[c];
    }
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
