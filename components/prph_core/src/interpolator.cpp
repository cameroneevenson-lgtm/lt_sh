#include "prph/interpolator.h"

#include <cmath>

namespace prph {

namespace {

// Python's float % (the result takes the divisor's sign): x - m * floor(x / m).
float floored_mod(float x, float m) { return x - m * std::floor(x / m); }

// interpolator._lerp: cur pulled back toward prev by 1 - u; exactly cur at u = 1.
float lerp(float prev, float cur, float u) { return cur + (prev - cur) * (1.0f - u); }

// Times are floats: a draw this close to the latest analysis is the latest itself. interpolator.U_SNAP (1e-6) is the
// float64 clock's; a float32 show time under 512 s carries up to 3.05e-5 s of grain in `since`, 1.5e-3 of u at 50 Hz
// analysis (7.6e-4 at 25), so the draw on the next analysis's time could lerp at u = 0.9985 instead of holding. The draws
// fall on u = j / draws_per_analysis (at most 0.75 below 1 at 200 fps), so this snap holds exactly where float64 does.
// tools/esp_profile.py's float32 reference snaps the same (F32_U_SNAP).
constexpr float kUSnap = 4e-3f;
constexpr float kPhaseHold = 1.0f - 0x1p-24f;  // interpolator.PHASE_HOLD: the run-on phase stops just short of the beat

// interpolator.PHASE_OF's rule for one phase: `since` seconds on at `bpm`, held at kPhaseHold short of the next beat (or
// where it is, if already past that); unchanged while the tempo is unknown.
float run_on(float phase, float bpm, float since) {
    const float beats = bpm > 0.0f ? bpm / 60.0f * since : 0.0f;
    if (beats == 0.0f) return phase;
    const float ran = phase + beats;
    return ran < 1.0f ? ran : (phase > kPhaseHold ? phase : kPhaseHold);
}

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
        r.perc_share = lerp(prev_.perc_share, cur_.perc_share, u);
        r.centroid = lerp(prev_.centroid, cur_.centroid, u);
        r.entrance = lerp(prev_.entrance, cur_.entrance, u);
        r.melody_weight = lerp(prev_.melody_weight, cur_.melody_weight, u);
        r.melody_bend = lerp(prev_.melody_bend, cur_.melody_bend, u);
        r.key_conf = lerp(prev_.key_conf, cur_.key_conf, u);
        r.bar_sure = lerp(prev_.bar_sure, cur_.bar_sure, u);
        r.rise = lerp(prev_.rise, cur_.rise, u);
        r.key_minor = lerp(prev_.key_minor, cur_.key_minor, u);
        r.chord_minor = lerp(prev_.chord_minor, cur_.chord_minor, u);
        // the five show features (docs/GLOW_TAIL_LANDING_PLAN.md 1.1): five eased scalars; section_turn is a STEP field
        // (a colour in turns: carried as the latest, with r = cur_ above)
        r.melody_vibrato = lerp(prev_.melody_vibrato, cur_.melody_vibrato, u);
        r.melody_sustain = lerp(prev_.melody_sustain, cur_.melody_sustain, u);
        r.tail = lerp(prev_.tail, cur_.tail, u);
        r.landing = lerp(prev_.landing, cur_.landing, u);
        r.section_weight = lerp(prev_.section_weight, cur_.section_weight, u);
        r.swing = lerp(prev_.swing, cur_.swing, u);   // docs/SONG_CONTRAST_PLAN.md 3.1: one eased scalar
    }
    if (since > 0.0f) {
        // PHASE_OF: the beat clock runs on from the latest analysis at its own tempo, but never across the next beat until
        // an analysis has crossed it.
        r.phase = run_on(cur_.phase, cur_.bpm, since);
        // BAR: the bar phase runs on the same way at bpm / bar_beats (interpolator.BAR), held short of the one.
        if (cur_.bar_beats > 0.0f) r.bar_phase = run_on(cur_.bar_phase, cur_.bpm / cur_.bar_beats, since);
        // GROOVE: each entry's place runs on at its entry's tempo, wrapped at the bar (bar_beats; GROOVE_BEATS while 0).
        const float bar = cur_.bar_beats > 0.0f ? cur_.bar_beats : static_cast<float>(tempo::GROOVE_BEATS);
        for (int i = 0; i < cur_.n_groove; ++i) {
            const float bpm = cur_.groove[i][0];
            r.groove[i][1] = floored_mod(cur_.groove[i][1] + bpm / 60.0f * since, bar);
        }
        // DECAY: beat and hit fall with their own time constants.
        r.beat = cur_.beat * std::exp(-since / light_show::BEAT_TAU_S);
        r.hit = cur_.hit * std::exp(-since / tempo::HIT_TAU_S);
    }
    if (delivered_) {
        // EVENT: the events and their echoes are drawn once, on the first draw after their analysis.
        r.n_events = 0;
        r.n_echoes = 0;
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
