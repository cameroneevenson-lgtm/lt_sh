#include "prph/auto_gain.h"

#include <cmath>

#include "prph_constants.h"

namespace prph {

void AutoGain::reset(float target_db) {
    *this = AutoGain{};
    target_db_ = target_db;
}

bool AutoGain::step(float rms_db, bool music, float dt) {
    if (!music || !(dt > 0.0f)) return false;
    const float raw = rms_db - applied_db_;  // the level the calibrated gain alone gives: no feedback from the offset
    if (!(raw >= tempo::LOUD_FLOOR_DB)) return false;
    if (!started_) {
        median_db_ = raw;
        started_ = true;
    }
    const float rate = learned_s_ < AG_WARM_S ? AG_WARM_STEP_DB_PER_S : AG_STEP_DB_PER_S;
    learned_s_ += dt;
    const float step = rate * dt;
    const float diff = raw - median_db_;
    median_db_ += diff > step ? step : (diff < -step ? -step : diff);
    float want = target_db_ - median_db_;
    want = want > AG_MAX_DB ? AG_MAX_DB : (want < -AG_MAX_DB ? -AG_MAX_DB : want);
    if (std::fabs(want - applied_db_) < AG_APPLY_DB) return false;
    applied_db_ = want;
    return true;
}

float db_to_gain(float db) { return std::pow(10.0f, db / 20.0f); }

}  // namespace prph
