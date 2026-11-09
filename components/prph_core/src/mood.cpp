// Port of prph_strk/tempo.py Mood, Entrance, Rise and Swing. Statement order follows the Python.
#include "prph/mood.h"

#include <cmath>
#include <limits>

#include "prph_constants.h"

namespace prph {

namespace T = tempo;

namespace {
float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
float maxf(float a, float b) { return a > b ? a : b; }
float minf(float a, float b) { return a < b ? a : b; }
}  // namespace

Mood::Mood() : peak_db_(T::LOUD_PEAK_MIN_DB) {}

float Mood::onset_weight_sum() const {
    float s = 0.0f;
    for (int i = 0; i < onset_n_; ++i) s += onsets_[(onset_head_ + i) % kOnsetCap].v;
    return s;
}

float Mood::step(float rms_db, float onset_strength, float bpm, float confidence, double dt_d, float hit_strength,
                 float entrance, float perc_share, float onset_breadth, float rise) {
    const float dt = static_cast<float>(dt_d);
    now_ += dt_d;
    const double now = now_;
    // A jump over the running peak is a surge, even though `loud` (read against that peak) can't show it.
    if (rms_db - peak_db_ > T::SURGE_DB) surge_until_ = now + T::SURGE_HOLD_S_F64;
    // A sustained rise (Rise) crossing RISE_HIT upward opens a window for the drop accent: the first strike in it fires it
    // and closes it, so one rise gives one drop. (RISE_HIT_HOLD_S is exact in float32: 0.5.)
    if (rise >= T::RISE_HIT && T::RISE_HIT > rise_last_) rise_until_ = now + static_cast<double>(T::RISE_HIT_HOLD_S);
    rise_last_ = rise;
    peak_db_ = maxf(maxf(rms_db, T::LOUD_PEAK_MIN_DB), peak_db_ - T::LOUD_PEAK_FALL_DB_S * dt);
    float raw_loud = minf(1.0f, maxf(0.0f, 1.0f + (rms_db - peak_db_ - T::LOUD_HEADROOM_DB) / T::LOUD_DB_SPAN));
    if (rms_db < T::LOUD_FLOOR_DB) raw_loud = 0.0f;
    loud += (raw_loud - loud) * minf(1.0f, dt / T::LOUD_TAU_S);
    if (onset_strength > 0.0f) {
        const float weight = minf(1.0f, maxf(0.0f, onset_breadth) / T::BREADTH_FULL);
        if (onset_n_ == kOnsetCap) {  // full: drop the oldest
            onset_head_ = (onset_head_ + 1) % kOnsetCap;
            --onset_n_;
        }
        onsets_[(onset_head_ + onset_n_) % kOnsetCap] = {now, weight};
        ++onset_n_;
        breadth_ += (weight - breadth_) * T::BREADTH_AVG_RATE;
    }
    while (onset_n_ > 0 && onsets_[onset_head_].t < now - T::DENSITY_SPAN_S_F64) {
        onset_head_ = (onset_head_ + 1) % kOnsetCap;
        --onset_n_;
    }
    const float span = minf(T::DENSITY_SPAN_S, maxf(1.0f, static_cast<float>(now)));
    density = minf(1.0f, onset_weight_sum() / span / T::DENSITY_FULL);
    const bool sure = bpm > 0.0f && confidence >= T::TEMPO_CONF_MIN;
    const float tempo_term =
        sure ? clampf((bpm - T::TEMPO_LO_BPM) / (T::TEMPO_HI_BPM - T::TEMPO_LO_BPM), 0.0f, 1.0f) * breadth_ : 0.0f;
    const float heavy = minf(1.0f, maxf(0.0f, perc_share) / T::HEAVY_PERC_FULL) * loud;
    float raw = minf(1.0f, T::W_TEMPO * tempo_term + T::W_DENSITY * std::pow(density, T::DENSITY_KNEE) +
                               T::W_LOUD * loud + T::W_HEAVY * heavy);
    if (!sure) raw = minf(raw, T::UNSURE_MOOD_CAP);
    if (loud < T::SILENT_LOUD) raw = 0.0f;
    float tau = raw > mood ? T::MOOD_RISE_S : T::MOOD_FALL_S;
    if (entrance > 0.0f && T::ENTRANCE_MOOD * entrance > raw) {  // the band came in: jump, past the calm cap
        const float jump = T::ENTRANCE_MOOD * entrance;
        tau = jump > mood ? T::ENTRANCE_MOOD_RISE_S : tau;
        raw = jump;
    }
    mood += (raw - mood) * minf(1.0f, dt / tau);
    // The drop accent: a strong onset just as the music got much louder.
    if (loud_n_ == kLoudCap) {
        loud_head_ = (loud_head_ + 1) % kLoudCap;
        --loud_n_;
    }
    loud_hist_[(loud_head_ + loud_n_) % kLoudCap] = {now, loud};
    ++loud_n_;
    while (loud_n_ > 0 && loud_hist_[loud_head_].t < now - T::HIT_SPAN_S_F64) {
        loud_head_ = (loud_head_ + 1) % kLoudCap;
        --loud_n_;
    }
    hit *= std::exp(-dt / T::HIT_TAU_S);
    const float struck = std::isnan(hit_strength) ? onset_strength : maxf(onset_strength, hit_strength);
    // loud_n_ >= 1 here: the entry just appended is never older than the span.
    if (struck > T::HIT_ONSET && rms_db > T::HIT_MIN_DB &&
        (loud - loud_hist_[loud_head_].v > T::HIT_RISE || now <= surge_until_ || now <= rise_until_)) {
        hit = 1.0f;
        rise_until_ = -1.0;
    }
    return mood;
}

float Entrance::avg() const { return has_avg_ ? avg_ : std::numeric_limits<float>::quiet_NaN(); }

bool Entrance::step(float rms_db, double dt_d) {
    const float dt = static_cast<float>(dt_d);
    now_ += dt_d;
    if (held_ > 0.0) {
        held_ -= dt_d;
    } else {
        level *= std::exp(-dt / T::ENTRANCE_FALL_S);
    }
    // Near-silence counts as sitting at the floor rather than being skipped.
    rms_db = maxf(rms_db, T::LOUD_FLOOR_DB);
    const float p = std::pow(10.0f, rms_db / 10.0f);
    if (!has_avg_) {
        has_avg_ = true;
        avg_ = rms_db;
        power_ = p;
    }
    power_ += (p - power_) * minf(1.0f, dt / T::ENTRANCE_LEVEL_TAU_S);
    const float lvl = 10.0f * std::log10(maxf(power_, 1e-18f));
    if (recent_n_ == kRecentCap) {
        recent_head_ = (recent_head_ + 1) % kRecentCap;
        --recent_n_;
    }
    recent_[(recent_head_ + recent_n_) % kRecentCap] = {now_, lvl};
    ++recent_n_;
    while (recent_[recent_head_].t < now_ - T::ENTRANCE_RISE_S_F64) {  // the newest entry is never old: n stays >= 1
        recent_head_ = (recent_head_ + 1) % kRecentCap;
        --recent_n_;
    }
    const float leap = lvl - avg_;
    bool fired = quiet_for_ >= T::ENTRANCE_QUIET_S_F64 && lvl > T::HIT_MIN_DB && leap > T::ENTRANCE_DB;
    if (fired) {
        float lo = recent_[recent_head_].v;
        for (int i = 1; i < recent_n_; ++i) lo = minf(lo, recent_[(recent_head_ + i) % kRecentCap].v);
        fired = lvl - lo > T::ENTRANCE_DB;
    }
    above_for_ = leap > T::ENTRANCE_RESET_DB ? above_for_ + dt_d : 0.0;
    quiet_for_ = (fired || above_for_ > T::ENTRANCE_RISE_S_F64) ? 0.0 : quiet_for_ + dt_d;
    avg_ += (lvl - avg_) * minf(1.0f, dt / T::ENTRANCE_AVG_TAU_S);
    if (fired) {
        level = 1.0f;
        held_ = T::ENTRANCE_HOLD_S_F64;
    }
    return fired;
}

float Rise::fast() const { return has_fast_ ? fast_ : std::numeric_limits<float>::quiet_NaN(); }

float Rise::step(float rms_db, double dt_d) {
    const float dt = static_cast<float>(dt_d);
    if (rms_db < T::LOUD_FLOOR_DB) {  // silence teaches nothing about the song's level
        rise *= std::exp(-dt / T::RISE_FALL_S);
        return rise;
    }
    if (!has_fast_) {
        has_fast_ = true;
        fast_ = slow_ = rms_db;
    }
    age_ += dt_d;
    // both are plain running means at first (the rate's divisor min(tau, age) in double, as the Python's float64 age)
    fast_ += (rms_db - fast_) * static_cast<float>(std::fmin(1.0, dt_d / std::fmin(static_cast<double>(T::RISE_FAST_S), age_)));
    slow_ += (rms_db - slow_) * static_cast<float>(std::fmin(1.0, dt_d / std::fmin(static_cast<double>(T::RISE_SLOW_S), age_)));
    const float target = minf(1.0f, maxf(0.0f, (fast_ - slow_ - T::RISE_FROM_DB) / T::RISE_SPAN_DB));
    rise += (target - rise) * minf(1.0f, dt / (target > rise ? T::RISE_UP_S : T::RISE_FALL_S));
    if (rise < 1e-6f) rise = 0.0f;
    return rise;
}

float Swing::now() const { return has_now_ ? now_ : std::numeric_limits<float>::quiet_NaN(); }

float Swing::step(float rms_db, double dt_d) {
    const float dt = static_cast<float>(dt_d);
    if (rms_db < T::LOUD_FLOOR_DB) {  // silence: the level is held, the swing eases to 0
        swing *= std::exp(-dt / T::SWING_NOW_S);
        if (std::fabs(swing) < 1e-6f) swing = 0.0f;
        rejoin_ = true;
        return swing;
    }
    if (!has_now_) {
        has_now_ = true;
        now_ = rms_db;
    } else {
        now_ += (rms_db - now_) * minf(dt / T::SWING_NOW_S, 1.0f);
    }
    // the Python's min(1.0, max(-1.0, x)), argument order kept so a NaN lands where it does there
    const float target =
        minf(maxf(2.0f * (now_ - T::SWING_QUIET_DB) / (T::SWING_LOUD_DB - T::SWING_QUIET_DB) - 1.0f, -1.0f), 1.0f);
    if (rejoin_) {
        swing += (target - swing) * minf(dt / T::SWING_NOW_S, 1.0f);
        if (std::fabs(target - swing) < 0.01f) rejoin_ = false;
    } else {
        swing = target;
    }
    return swing;
}

}  // namespace prph
