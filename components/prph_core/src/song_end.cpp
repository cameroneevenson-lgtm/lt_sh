// Port of prph_strk/song_end.py SongEnd, statement order following the Python.
#include "prph/song_end.h"

#include <cmath>

#include "prph_constants.h"

namespace prph {

namespace {
namespace S = prph::song_end;
namespace T = prph::tempo;
constexpr int kIdle = 0, kLand = 1, kWake = 2;
// the Python's float64 clocks compare against these (all exact in float32): widened once, here
constexpr double kIn = static_cast<double>(S::SOFT_IN_S), kHold = static_cast<double>(S::SOFT_HOLD_S),
                 kOut = static_cast<double>(S::SOFT_OUT_S), kWakeS = static_cast<double>(S::SOFT_WAKE_S),
                 kPlayed = static_cast<double>(S::SOFT_PLAYED_S), kQuiet = static_cast<double>(S::SOFT_QUIET_S),
                 kFadeQuiet = static_cast<double>(S::SOFT_FADE_QUIET_S);

double smooth(double x) {
    x = std::fmin(1.0, std::fmax(0.0, x));
    return x * x * (3.0 - 2.0 * x);
}
}  // namespace

void SongEnd::rearm() {
    landing = 0.0f;
    phase_ = kIdle;
    played_ = 0.0;
    has_fast_ = false;
    fast_ = slow_ = 0.0f;
    age_ = 0.0;
    quiet_ = 0.0;
    fade_ = false;
    t_ = 0.0;
    from_ = 0.0;
}

double SongEnd::shape() const {
    if (t_ < kIn) return smooth(t_ / kIn);
    const double out = t_ - kIn - kHold;
    return out <= 0.0 ? 1.0 : 1.0 - smooth(out / kOut);
}

float SongEnd::step(float rms_db, double dt) {
    const bool loud = rms_db >= T::LOUD_FLOOR_DB;
    if (phase_ == kLand && loud) {
        phase_ = kWake;
        t_ = 0.0;
        from_ = landing;
    }
    if (phase_ == kWake) {
        t_ += dt;
        if (t_ >= kWakeS) {
            rearm();
        } else {
            landing = static_cast<float>(from_ * (1.0 - smooth(t_ / kWakeS)));
        }
        return landing;
    }
    if (phase_ == kLand) {
        t_ += dt;
        landing = static_cast<float>(shape());
        if (t_ >= kIn + kHold + kOut) rearm();
        return landing;
    }
    if (loud) {
        quiet_ = 0.0;
        played_ = std::fmin(kPlayed, played_ + dt);
        if (!has_fast_) {
            has_fast_ = true;
            fast_ = slow_ = rms_db;
        }
        age_ += dt;
        // both are plain running means at first (the rate's divisor min(tau, age) in double, as the Python's float64 age)
        fast_ += (rms_db - fast_) * static_cast<float>(std::fmin(1.0, dt / std::fmin(static_cast<double>(S::SOFT_FAST_S), age_)));
        slow_ += (rms_db - slow_) * static_cast<float>(std::fmin(1.0, dt / std::fmin(static_cast<double>(S::SOFT_SLOW_S), age_)));
        return landing;
    }
    if (quiet_ == 0.0) fade_ = has_fast_ && slow_ - fast_ >= S::SOFT_FADE_DB;   // silence begins: was the level falling away?
    quiet_ += dt;
    if (played_ >= kPlayed && quiet_ >= (fade_ ? kFadeQuiet : kQuiet)) {
        phase_ = kLand;
        t_ = dt;
        landing = static_cast<float>(shape());
    }
    return landing;
}

}  // namespace prph
