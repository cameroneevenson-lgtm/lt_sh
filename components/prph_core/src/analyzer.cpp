#include "prph/analyzer.h"

#include <cmath>
#include <cstring>

#include "prph_constants.h"

namespace prph {

namespace {
namespace ls = light_show;
constexpr float kTwoPi = 6.28318530717958647692f;
}  // namespace

void build_mic_curve_bins(const float* curve, int n_bands, float lo_hz, float hi_hz, int fft_size, float rate,
                          float* out) {
    // Band k spans lo*(hi/lo)^(k/n) .. lo*(hi/lo)^((k+1)/n); its centre is the geometric mean of its edges, so the
    // centres sit at log(lo) + (k + 0.5) * step.
    const float log_lo = std::log(lo_hz);
    const float step = (std::log(hi_hz) - log_lo) / static_cast<float>(n_bands);
    const int bins = fft_size / 2 + 1;
    for (int b = 0; b < bins; ++b) {
        const float freq = static_cast<float>(b) * rate / static_cast<float>(fft_size);
        const float pos = (std::log(std::fmax(freq, 1e-9f)) - log_lo) / step - 0.5f;
        float db;
        if (pos <= 0.0f) {
            db = 20.0f * std::log10(std::fmax(curve[0], 1e-12f));
        } else if (pos >= static_cast<float>(n_bands - 1)) {
            db = 20.0f * std::log10(std::fmax(curve[n_bands - 1], 1e-12f));
        } else {
            const int k = static_cast<int>(pos);
            const float frac = pos - static_cast<float>(k);
            const float d0 = 20.0f * std::log10(std::fmax(curve[k], 1e-12f));
            const float d1 = 20.0f * std::log10(std::fmax(curve[k + 1], 1e-12f));
            db = d0 + (d1 - d0) * frac;
        }
        out[b] = std::pow(10.0f, db / 20.0f);
    }
}

void Analyzer::init(float rate) {
    rate_ = rate;
    std::memset(&s_, 0, sizeof(s_));
    // np.hanning(N): 0.5 - 0.5 cos(2 pi n / (N - 1))
    for (int i = 0; i < kAnalyzerWindow; ++i) {
        s_.hann[i] = 0.5f - 0.5f * std::cos(kTwoPi * static_cast<float>(i) / static_cast<float>(kAnalyzerWindow - 1));
    }
    // The masks (freqs >= lo) & (freqs < hi) over rfftfreq are contiguous bin ranges.
    for (int b = 0; b < kAnalyzerBands; ++b) {
        int lo = kAnalyzerBins, hi = kAnalyzerBins;
        for (int k = 0; k < kAnalyzerBins; ++k) {
            const float freq = static_cast<float>(k) * rate / static_cast<float>(kAnalyzerWindow);
            if (lo == kAnalyzerBins && freq >= ls::BANDS[b][0]) lo = k;
            if (freq >= ls::BANDS[b][1]) {
                hi = k;
                break;
            }
        }
        s_.band_lo[b] = lo;
        s_.band_hi[b] = hi;
        s_.peaks[b] = 1e-6f;
    }
    s_.since_beat = 1.0f;
    s_.rms_db = -180.0f;
}

void Analyzer::feed(const float* samples, size_t n) {
    const size_t w = static_cast<size_t>(kAnalyzerWindow);
    if (n >= w) {
        std::memcpy(s_.buf, samples + (n - w), w * sizeof(float));
    } else if (n > 0) {
        std::memmove(s_.buf, s_.buf + n, (w - n) * sizeof(float));
        std::memcpy(s_.buf + (w - n), samples, n * sizeof(float));
    }
}

void Analyzer::step(float dt, const AnalyzerScratch& scratch) {
    s_.since_beat += dt;
    s_.beat *= std::exp(-dt / ls::BEAT_TAU_S);
    float sum = 0.0f;
    for (int i = 0; i < kAnalyzerWindow; ++i) sum += s_.buf[i] * s_.buf[i];
    const float rms = std::sqrt(sum / static_cast<float>(kAnalyzerWindow));
    s_.rms_db = 20.0f * std::log10(rms + 1e-9f);
    if (rms < ls::SILENCE_RMS) {
        const float fade = std::exp(-dt / ls::SILENT_TAU_S);
        for (float& lvl : s_.levels) lvl *= fade;
        return;  // the spectrum, peaks, beat trigger and bass mean stay as they were, as in the Python
    }
    for (int i = 0; i < kAnalyzerWindow; ++i) scratch.frame[i] = s_.buf[i] * s_.hann[i];
    fft_.forward(scratch.frame, scratch.work, scratch.out);
    float power[kAnalyzerBins];
    for (int k = 0; k < kAnalyzerBins; ++k) {
        float re = scratch.out[2 * k];
        float im = scratch.out[2 * k + 1];
        if (s_.curve != nullptr) {  // the complex spectrum times a real curve, as the profile does
            re *= s_.curve[k];
            im *= s_.curve[k];
        }
        power[k] = re * re + im * im;
        s_.spectrum[k] = std::sqrt(power[k]);
    }
    float energies[kAnalyzerBands];
    for (int b = 0; b < kAnalyzerBands; ++b) {
        const int lo = s_.band_lo[b], hi = s_.band_hi[b];
        float acc = 0.0f;
        for (int k = lo; k < hi; ++k) acc += power[k];
        energies[b] = hi > lo ? std::sqrt(acc / static_cast<float>(hi - lo)) : 0.0f;
    }
    const float sink = std::exp(-dt / ls::PEAK_TAU_S);
    float loudest = 0.0f;
    for (int b = 0; b < kAnalyzerBands; ++b) {
        s_.peaks[b] = std::fmax(energies[b], s_.peaks[b] * sink);
        loudest = std::fmax(loudest, s_.peaks[b]);
    }
    // Each band is scaled to its own recent peak, but never past a floor set by the loudest band.
    const float floor_peak = ls::BAND_FLOOR * loudest;
    const float attack = 1.0f - std::exp(-dt / ls::ATTACK_TAU_S);
    const float release = 1.0f - std::exp(-dt / ls::RELEASE_TAU_S);
    for (int b = 0; b < kAnalyzerBands; ++b) {
        const float level = energies[b] / std::fmax(std::fmax(s_.peaks[b], floor_peak), 1e-9f);
        const float current = s_.levels[b];
        const float rate = level > current ? attack : release;
        s_.levels[b] = current + (std::fmin(level, 1.0f) - current) * rate;
    }
    const float bass = s_.levels[0];
    if (bass - s_.bass_avg > 0.25f && s_.since_beat > 0.18f) {
        s_.beat = 1.0f;
        s_.since_beat = 0.0f;
    }
    s_.bass_avg += (bass - s_.bass_avg) * (1.0f - std::exp(-dt / ls::BASS_AVG_TAU_S));
}

}  // namespace prph
