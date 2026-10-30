// See crash_contrast.h. Python reference: prph_strk/tempo.py Crash and Contrast.
#include "prph/crash_contrast.h"

#include <algorithm>
#include <cmath>

#include "prph_constants.h"

namespace prph {
using namespace tempo;  // generated tempo.* constants
namespace {

constexpr float kTimerSlack = 1e-4f;   // see the header: float sums of dt against Python's double sums
constexpr float kWindow = static_cast<float>(kAnalyzerWindow);

bool reached(float timer, float limit) { return timer + kTimerSlack >= limit; }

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

// Python round(): half to even. 0.1 / 0.04 is exactly 2.5 in doubles (round -> 2) but 2.5000001 in float, so a value within
// kTimerSlack of a half is taken as the tie.
int round_half_even(float x) {
    const float f = floorf(x);
    const int n = static_cast<int>(f);
    const float frac = x - f;
    if (std::fabs(frac - 0.5f) < kTimerSlack) return n % 2 == 0 ? n : n + 1;
    return frac > 0.5f ? n + 1 : n;
}

float median_of(float* v, int n) {
    float* mid = v + n / 2;
    std::nth_element(v, mid, v + n);
    if (n % 2 == 1) return *mid;
    return (*std::max_element(v, mid) + *mid) / 2.0f;
}

}  // namespace

void Crash::init(float rate) {
    s_ = CrashState{};
    bin_range(rate, CRASH_BAND[0], CRASH_BAND[1], &s_.mask_lo, &s_.mask_hi);
    bin_range(rate, CRASH_AIR_BAND[0], CRASH_AIR_BAND[1], &s_.air_lo, &s_.air_hi);
    bin_range(rate, CRASH_SIB_BAND[0], CRASH_SIB_BAND[1], &s_.sib_lo, &s_.sib_hi);
}

// The band sounds like a cymbal: noise across it (CRASH_FLAT_MIN) reaching the top of the spectrum (CRASH_AIR_MIN_DB).
bool Crash::cymbal(const float* spectrum) const {
    const int lo = s_.mask_lo, hi = s_.mask_hi;
    if (CRASH_FLAT_MIN > 0.0f) {
        float log_sum = 0.0f, sum = 0.0f;
        for (int k = lo; k < hi; ++k) {
            const float power = spectrum[k] * spectrum[k] + 1e-12f;
            log_sum += logf(power);
            sum += power;
        }
        const float n = static_cast<float>(hi - lo);
        if (expf(log_sum / n) / (sum / n) < CRASH_FLAT_MIN) return false;
    }
    if (s_.air_hi > s_.air_lo) {
        const float air = mean_square(spectrum, s_.air_lo, s_.air_hi) + 1e-12f;
        const float sib = mean_square(spectrum, s_.sib_lo, s_.sib_hi) + 1e-12f;
        if (10.0f * log10f(air / sib) < CRASH_AIR_MIN_DB) return false;
    }
    return true;
}

float Crash::step(const float* spectrum, float dt) {
    CrashState& s = s_;
    const float db = 10.0f * log10f(mean_square(spectrum, s.mask_lo, s.mask_hi) + 1e-12f);
    const float dt_safe = std::max(dt, 1e-3f);
    const int keep = std::min(kCrashRingMax, std::max(1, static_cast<int>(CRASH_BASE_S / dt_safe)));
    if (keep != s.keep) {
        s.keep = keep;
        s.filled = s.at = 0;
        for (float& v : s.ring) v = 0.0f;
    }
    s.ring[s.at] = db;
    s.at = (s.at + 1) % keep;
    s.filled = std::min(keep, s.filled + 1);
    float peak = s.ring[0];
    for (int i = 0; i < s.filled; ++i) {
        s.scratch[i] = s.ring[i];
        peak = std::max(peak, s.ring[i]);
    }
    const float median = median_of(s.scratch, s.filled);
    float excess = db - std::max(median, peak - CRASH_FLOOR_DB);
    const bool is_cymbal = cymbal(spectrum);
    if (!is_cymbal) excess = 0.0f;
    s.over = excess >= CRASH_OVER_DB ? s.over + dt : 0.0f;
    float want = 0.0f;
    if (reached(s.over, CRASH_HOLD_S)) {
        want = std::min(1.0f, std::max(0.0f, (excess - CRASH_OVER_DB) / (CRASH_FULL_DB - CRASH_OVER_DB)) + 0.3f);
    }
    float dip = db;
    if (s.before_n > 0) {
        dip = s.before[s.before_at];
        for (int i = 1; i < s.before_n; ++i) dip = std::min(dip, s.before[(s.before_at + i) % kCrashBeforeMax]);
    }
    if (!s.strike_on && excess >= CRASH_OVER_DB && db - dip >= CRASH_STRIKE_DB) {
        s.strike_on = true;
        s.strike[0] = dip;
        s.strike[1] = 0.0f;
        s.strike[2] = excess;
        s.strike[3] = db;
    } else if (s.strike_on) {
        // still ringing, and still a cymbal: a struck tone's attack is noise for a frame, then its partials ring on
        if (is_cymbal && db >= std::max(s.strike[0] + CRASH_STRIKE_RING_DB, s.strike[3] - CRASH_STRIKE_FALL_DB)) {
            s.strike[1] += dt;
            s.strike[2] = std::max(s.strike[2], excess);
            s.strike[3] = std::max(s.strike[3], db);
        } else {
            s.strike_on = false;
        }
    }
    if (s.strike_on && reached(s.strike[1], CRASH_STRIKE_RING_S)) {
        want = std::max(want, std::min(1.0f, std::max(0.0f, (s.strike[2] - CRASH_OVER_DB) / (CRASH_FULL_DB - CRASH_OVER_DB)) + 0.3f));
    }
    if (excess >= CRASH_OVER_DB || s.strike_on) {
        if (!s.event_seen || db > s.event_peak) {
            s.event_seen = true;
            s.event_peak = db;
            s.since_peak = 0.0f;
        } else {
            s.since_peak += dt;
        }
        if (s.event == 0 && reached(s.since_peak, CRASH_DROP_AFTER_S)) {
            s.event = s.event_peak - db <= CRASH_DROP_DB ? 1 : -1;
        }
    } else {
        s.event_seen = false;
        s.event = 0;
    }
    if (s.event < 1) want = 0.0f;   // not told yet, or a drum
    // before.append(db); pop while longer than max(1, round(CRASH_STRIKE_PRE_S / dt)); round() is half-to-even as Python's
    const int pre = std::min(kCrashBeforeMax, std::max(1, round_half_even(CRASH_STRIKE_PRE_S / dt_safe)));
    if (s.before_n < kCrashBeforeMax) {
        s.before[(s.before_at + s.before_n) % kCrashBeforeMax] = db;
        ++s.before_n;
    } else {
        s.before[s.before_at] = db;
        s.before_at = (s.before_at + 1) % kCrashBeforeMax;
    }
    while (s.before_n > pre) {
        s.before_at = (s.before_at + 1) % kCrashBeforeMax;
        --s.before_n;
    }
    s.level = want >= s.level ? want : s.level * expf(-dt / CRASH_RELEASE_S);
    return s.level;
}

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
