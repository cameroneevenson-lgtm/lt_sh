// See contrast.h. Python reference: prph_strk/tempo.py Contrast.
#include "prph/contrast.h"

#include <algorithm>
#include <cmath>

#include "prph_constants.h"

namespace prph {
using namespace tempo;  // generated tempo.* constants
namespace {

constexpr float kWindow = static_cast<float>(kAnalyzerWindow);

// np.fft.rfftfreq(1024, 1/rate) as a bin range: first bin with freq >= lo, first with freq >= hi (clipped to the bins).
void bin_range(float rate, float lo_hz, float hi_hz, int* lo, int* hi) {
    int a = kAnalyzerBins, b = kAnalyzerBins;
    for (int k = kAnalyzerBins - 1; k >= 0; --k) {
        const float f = static_cast<float>(k) * rate / kWindow;
        if (f >= lo_hz) a = k;
        if (f >= hi_hz) b = k;
    }
    *lo = a;
    *hi = b;
}

float mean_square(const float* x, int lo, int hi) {
    float sum = 0.0f;
    for (int k = lo; k < hi; ++k) sum += x[k] * x[k];
    return sum / static_cast<float>(hi - lo);
}

}  // namespace

void Contrast::init(float rate) {
    s_ = ContrastState{};
    for (int b = 0; b < kAnalyzerBands; ++b) bin_range(rate, CONTRAST_BANDS[b][0], CONTRAST_BANDS[b][1], &s_.lo[b], &s_.hi[b]);
}

void Contrast::step(const float* spectrum, float rms_db, float dt) {
    ContrastState& s = s_;
    if (rms_db < LOUD_FLOOR_DB) {   // silence teaches nothing about the song's level
        const float fade = expf(-dt / CONTRAST_RELEASE_S);
        for (float& v : s.lift) v *= fade;
        return;
    }
    float energy[kAnalyzerBands];
    for (int b = 0; b < kAnalyzerBands; ++b) {
        energy[b] = s.hi[b] > s.lo[b] ? sqrtf(mean_square(spectrum, s.lo[b], s.hi[b])) : 0.0f;
    }
    if (!s.primed) {
        s.primed = true;
        for (int b = 0; b < kAnalyzerBands; ++b) s.slow[b] = s.now[b] = energy[b];
    }
    s.age += dt;
    const float slow_tau = std::min(CONTRAST_TAU_S, s.age);
    float lifts[kAnalyzerBands];
    for (int b = 0; b < kAnalyzerBands; ++b) {
        s.now[b] += (energy[b] - s.now[b]) * std::min(1.0f, dt / CONTRAST_NOW_S);
        const float ratio = s.now[b] / std::max(s.slow[b], 1e-9f);
        const float target = std::min(1.0f, std::max(0.0f, (ratio - CONTRAST_FROM) / CONTRAST_SPAN));
        const float tau = target > s.lift[b] ? CONTRAST_ATTACK_S : CONTRAST_RELEASE_S;
        lifts[b] = s.lift[b] + (target - s.lift[b]) * std::min(1.0f, dt / tau);
        s.slow[b] += (energy[b] - s.slow[b]) * std::min(1.0f, dt / slow_tau);
    }
    for (int b = 0; b < kAnalyzerBands; ++b) s.lift[b] = lifts[b];
}

}  // namespace prph
