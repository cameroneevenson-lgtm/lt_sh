#include "prph/analyzer.h"

#include <cmath>
#include <cstring>

#include "prph_constants.h"

namespace prph {

namespace {
namespace ls = light_show;
}  // namespace

void Analyzer::init(float rate) {
    rate_ = rate;
    std::memset(&s_, 0, sizeof(s_));
    // The masks (centre >= lo) & (centre < hi) over the bank's bin centres (rising, the same at every rate) are
    // contiguous bin ranges.
    for (int b = 0; b < kAnalyzerBands; ++b) {
        int lo = kResBins, hi = kResBins;
        for (int k = 0; k < kResBins; ++k) {
            const float freq = res_bin_hz(k);
            if (lo == kResBins && freq >= ls::BANDS[b][0]) lo = k;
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

void Analyzer::step(const ResSpectrum& spec, float dt) {
    // light_show.Analyzer.levels_step
    s_.rms_db = spec.rms_db;
    s_.since_beat += dt;
    s_.beat *= std::exp(-dt / ls::BEAT_TAU_S);
    if (std::pow(10.0, static_cast<double>(spec.rms_db) / 20.0) < static_cast<double>(ls::SILENCE_RMS)) {
        const float fade = std::exp(-dt / ls::SILENT_TAU_S);
        for (float& lvl : s_.levels) lvl *= fade;
        return;  // the peaks, beat trigger and bass mean stay as they were, as in the Python
    }
    float energies[kAnalyzerBands];
    for (int b = 0; b < kAnalyzerBands; ++b) {
        const int lo = s_.band_lo[b], hi = s_.band_hi[b];
        float acc = 0.0f;
        for (int k = lo; k < hi; ++k) acc += spec.mag[k] * spec.mag[k];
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
