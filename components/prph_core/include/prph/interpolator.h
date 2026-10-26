// prph::Interpolator -- turns 25 Hz analysis Features into 50 fps draw Features (plan "Downscaling plan").
// STUB: holds the latest pushed Features. Task 15 ports the per-field rules from prph_strk/interpolator.py.
#pragma once

#include "prph/features.h"

namespace prph {

class Interpolator {
public:
    void push(float t, const Features& f);
    // The Features to draw at time t (seconds, the same clock as push()).
    void at(float t, Features& out) const;

private:
    Features latest_;
    float t_latest_ = 0.0f;
};

}  // namespace prph
