// Port of prph_strk/tail.py TailMeter. Workstream A: the stub (0); workstream C fills it, statement order following the Python.
#include "prph/tail.h"

#include "prph_constants.h"

namespace prph {

float TailMeter::step(const ResSpectrum& spec, float dt) {
    (void)spec;
    (void)dt;
    return tail;
}

}  // namespace prph
