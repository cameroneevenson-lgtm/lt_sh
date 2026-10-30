// prph::BeatBlend -- port of tempo.BeatBlend (see beat_blend.h). Five readings on one loop clock's grid, each with a
// weight that eases to its target; a moved grid (slip / up / down) carries the weights with it.
#include "prph/beat_blend.h"

#include <algorithm>
#include <cmath>

#include "prph_constants.h"

namespace prph {

namespace {

using namespace prph::tempo;

enum Reading { kOn, kOff, kDouble, kHalfEven, kHalfOdd };
constexpr float kMultiple[kBlendReadings] = {1.0f, 1.0f, 2.0f, 0.5f, 0.5f};

// Python x % m for m > 0 (the result has m's sign).
inline float pymod(float x, float m) {
    float r = std::fmod(x, m);
    if (r < 0.0f) r += m;
    return r;
}

// _share: a's share against b, sharpened by BLEND_SHARP; 0.5 when neither has been heard.
inline float share(float a, float b) {
    if (a + b <= 1e-9f) return 0.5f;
    const float x = std::pow(a, BLEND_SHARP), y = std::pow(b, BLEND_SHARP);
    return x / (x + y);
}

}  // namespace

void BeatBlend::init() {
    st_ = BeatBlendState{};
    st_.w[kOn] = 1.0f;   // the Python's w = [1, 0, 0, 0, 0] before any "start"
    st_.catch_ = 0.0f;
}

int BeatBlend::step(float bpm, const KalmanState& clock, float up, float down, float now, float (*beats)[3]) {
    BeatBlendState& s = st_;
    const float dt = s.has_now ? std::max(0.0f, now - s.now) : 0.0f;
    s.now = now;
    s.has_now = true;
    if (bpm <= 0.0f) return 0;

    // targets(up, down, accents)
    const float off = share(clock.half, clock.on + BLEND_EVIDENCE);
    const float first = share(clock.even + BLEND_EVIDENCE, clock.odd + BLEND_EVIDENCE);
    const float main = std::max(0.0f, 1.0f - up - down);
    const float target[kBlendReadings] = {main * (1.0f - off), main * off, up, down * first, down * (1.0f - first)};

    s.catch_ = s.catch_ < 1e-3f ? 0.0f : s.catch_ * std::exp(-dt / CLOCK_SLEW_S);
    for (int e = 0; e < clock.n_events; ++e) {
        float* w = s.w;
        if (clock.events[e] == ClockEvent::kStart) {
            for (int i = 0; i < kBlendReadings; ++i) w[i] = target[i];
            continue;
        }
        float m[kBlendReadings];
        if (clock.events[e] == ClockEvent::kSlip) {   // the off-beats are the beats now; half speed is unknown again
            const float v[kBlendReadings] = {w[kOff], w[kOn], w[kDouble], 0.0f, 0.0f};
            std::copy(v, v + kBlendReadings, m);
        } else if (clock.events[e] == ClockEvent::kUp) {   // what was double is on, what was on is half
            const float v[kBlendReadings] = {w[kDouble], 0.0f, 0.0f, w[kOn], w[kOff]};
            std::copy(v, v + kBlendReadings, m);
        } else {   // halved: on is double now, the kept half is on, the other off
            const float kept = clock.down_odd ? w[kHalfOdd] : w[kHalfEven];
            const float other = clock.down_odd ? w[kHalfEven] : w[kHalfOdd];
            const float v[kBlendReadings] = {kept, other, w[kOn], 0.0f, 0.0f};
            std::copy(v, v + kBlendReadings, m);
        }
        const float total = m[0] + m[1] + m[2] + m[3] + m[4];
        for (int i = 0; i < kBlendReadings; ++i) w[i] = total > 1e-9f ? m[i] / total : (i == kOn ? 1.0f : 0.0f);
        s.catch_ = 1.0f;
    }
    const float k = 1.0f - std::exp(-dt / BLEND_TAU_S);
    for (int i = 0; i < kBlendReadings; ++i) s.w[i] += (target[i] - s.w[i]) * k;

    const float u = clock.shown + s.catch_ * (clock.theta - clock.shown);
    const float par = static_cast<float>(clock.par);
    const float phases[kBlendReadings] = {pymod(u, 1.0f), pymod(u + 0.5f, 1.0f), pymod(2.0f * u, 1.0f),
                                          pymod(u + par, 2.0f) / 2.0f, pymod(u + par + 1.0f, 2.0f) / 2.0f};
    int n = 0;
    float total = 0.0f;
    for (int i = 0; i < kBlendReadings; ++i) {
        if (s.w[i] < BLEND_MIN) continue;
        beats[n][0] = bpm * kMultiple[i];
        beats[n][1] = phases[i];
        beats[n][2] = s.w[i];
        total += s.w[i];
        ++n;
    }
    if (total > 0.0f) {
        for (int i = 0; i < n; ++i) beats[i][2] /= total;
        return n;
    }
    beats[0][0] = bpm;
    beats[0][1] = phases[0];
    beats[0][2] = 1.0f;
    return 1;
}

}  // namespace prph
