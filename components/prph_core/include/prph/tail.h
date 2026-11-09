// prph::TailMeter -- port of prph_strk/tail.py `TailMeter` (docs/GLOW_TAIL_LANDING_PLAN.md 2.3, item 3): how long the
// recording's notes ring after they stop, read from the bank's falling bins, dry 0 .. reverb-soaked 1.
// Workstream A: the contract; step() is a stub that reads 0 (today's releases exactly). Workstream C writes the body, to
// the letter of the Python; no constant is typed here (prph_constants.h, namespace prph::tail).
#pragma once

#include "prph/resonator.h"

namespace prph {

struct TailMeter {
    float tail = 0.0f;

    // One hop of the bank's readout; the new tail (also `tail`).
    float step(const ResSpectrum& spec, float dt);
};

}  // namespace prph
