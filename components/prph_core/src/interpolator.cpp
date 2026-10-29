#include "prph/interpolator.h"

#include <cmath>

namespace prph {

namespace {

// Python's float % (the result takes the divisor's sign): x - m * floor(x / m).
float floored_mod(float x, float m) { return x - m * std::floor(x / m); }

// interpolator._lerp: cur pulled back toward prev by 1 - u; exactly cur at u = 1.
float lerp(float prev, float cur, float u) { return cur + (prev - cur) * (1.0f - u); }

// interpolator._lerp_turn: the short way round the circle of turns.
float lerp_turn(float prev, float cur, float u) {
    const float apart = floored_mod(prev - cur + 0.5f, 1.0f) - 0.5f;
    return floored_mod(cur + apart * (1.0f - u), 1.0f);
}

// Times are floats: a draw this close to the latest analysis is the latest itself. interpolator.U_SNAP (1e-6) is the
// float64 clock's; a float32 show time under 512 s carries up to 3.05e-5 s of grain in `since`, 1.5e-3 of u at 50 Hz
// analysis (7.6e-4 at 25), so the draw on the next analysis's time could lerp at u = 0.9985 instead of holding. The draws
// fall on u = j / draws_per_analysis (at most 0.75 below 1 at 200 fps), so this snap holds exactly where float64 does.
// tools/esp_profile.py's float32 reference snaps the same (F32_U_SNAP).
constexpr float kUSnap = 4e-3f;
constexpr float kPhaseHold = 1.0f - 0x1p-24f;  // interpolator.PHASE_HOLD: the run-on phase stops just short of the beat

}  // namespace

Interpolator::Interpolator(float analysis_s, float draw_s) : analysis_s_(analysis_s), draw_s_(draw_s) {}

void Interpolator::push(float t, const Features& f) {
    prev_ = have_ ? cur_ : f;
    cur_ = f;
    cur_t_ = t;
    delivered_ = false;
    have_ = true;
}

bool Interpolator::at(float t, Features& out) {
    if (!have_) return false;
    const float since = (t - cur_t_ > 0.0f) ? t - cur_t_ : 0.0f;  // max(0, t - cur_t)
    float u = (since + draw_s_) / analysis_s_;
    if (u >= 1.0f - kUSnap) u = 1.0f;

    Features r = cur_;
    if (u < 1.0f) {
        // LINEAR fields: between the last two analyses.
        for (int i = 0; i < 3; ++i) {
            r.levels[i] = lerp(prev_.levels[i], cur_.levels[i], u);
            r.lift[i] = lerp(prev_.lift[i], cur_.lift[i], u);
            r.pulse[i] = lerp(prev_.pulse[i], cur_.pulse[i], u);
        }
        r.mood = lerp(prev_.mood, cur_.mood, u);
        r.loud = lerp(prev_.loud, cur_.loud, u);
        r.perc_share = lerp(prev_.perc_share, cur_.perc_share, u);
        r.centroid = lerp(prev_.centroid, cur_.centroid, u);
        r.tonal = lerp(prev_.tonal, cur_.tonal, u);
        r.theory = lerp(prev_.theory, cur_.theory, u);
        r.warmth = lerp(prev_.warmth, cur_.warmth, u);
        r.tension = lerp(prev_.tension, cur_.tension, u);
        r.crash = lerp(prev_.crash, cur_.crash, u);
        r.entrance = lerp(prev_.entrance, cur_.entrance, u);
        r.walk = lerp(prev_.walk, cur_.walk, u);
        r.walk_weight = lerp(prev_.walk_weight, cur_.walk_weight, u);
        r.melody = lerp(prev_.melody, cur_.melody, u);
        r.melody_weight = lerp(prev_.melody_weight, cur_.melody_weight, u);
        r.melody_bend = lerp(prev_.melody_bend, cur_.melody_bend, u);
        r.key_conf = lerp(prev_.key_conf, cur_.key_conf, u);
        r.key_hue = lerp_turn(prev_.key_hue, cur_.key_hue, u);
    }
    if (since > 0.0f) {
        // PHASE: the beat clock runs on from the latest analysis at its own tempo, but never across the next beat until
        // an analysis has crossed it.
        const float beats = cur_.bpm > 0.0f ? cur_.bpm / 60.0f * since : 0.0f;
        if (beats != 0.0f) {
            const float ran = cur_.phase + beats;
            r.phase = ran < 1.0f ? ran : (cur_.phase > kPhaseHold ? cur_.phase : kPhaseHold);
        }
        // GROOVE: each entry's place runs on at its entry's tempo, wrapped at GROOVE_BEATS.
        for (int i = 0; i < cur_.n_groove; ++i) {
            const float bpm = cur_.groove[i][0];
            r.groove[i][1] = floored_mod(cur_.groove[i][1] + bpm / 60.0f * since,
                                         static_cast<float>(tempo::GROOVE_BEATS));
        }
        // DECAY: beat and hit fall with their own time constants.
        r.beat = cur_.beat * std::exp(-since / light_show::BEAT_TAU_S);
        r.hit = cur_.hit * std::exp(-since / tempo::HIT_TAU_S);
    }
    if (delivered_) {
        // EVENT: ticks, echoes, onset and kick are drawn once, on the first draw after their analysis.
        r.n_ticks = 0;
        r.n_echoes = 0;
        r.onset = 0.0f;
        r.kick = 0.0f;
        r.wide = 0.0f;
        r.n_wide_at = 0;
    }
    delivered_ = true;
    r.t = t;
    out = r;
    return true;
}

void Interpolator::rebase(float s) {
    cur_t_ -= s;
    cur_.t -= s;
    prev_.t -= s;
}

}  // namespace prph
