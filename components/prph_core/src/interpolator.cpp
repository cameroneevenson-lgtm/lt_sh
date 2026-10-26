#include "prph/interpolator.h"

namespace prph {

void Interpolator::push(float t, const Features& f) {
    latest_ = f;
    t_latest_ = t;
}

void Interpolator::at(float t, Features& out) const {
    (void)t;
    out = latest_;
}

}  // namespace prph
