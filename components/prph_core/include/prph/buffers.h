// prph::Buffers -- the draw side's state, allocated once by the caller (the harness callocs it,
// the firmware heap_caps_malloc()s it in internal RAM, or places it in .bss). Core::init constructs it in place, so raw
// zeroed or uninitialised storage of sizeof(Buffers) bytes is enough. Nothing in the frame path allocates.
// The analysis modules' state lives in prph::Core itself (core.h); the two are separate blocks so neither has to fit the
// device's largest free block alone.
#pragma once

#include <cstdint>

#include "prph/effects.h"
#include "prph/output.h"

namespace prph {

constexpr int kMaxVirtual = 288;                 // 2 x 144
constexpr int kMaxLeds = 360;

struct Buffers {
    // The draw: render's float frame on the virtual pixels, and the finished G R B bytes for the LEDs.
    float rgb[kMaxVirtual * 3];
    uint8_t grb[kMaxLeds * 3];

    // The output stage: the float gamma table (output::make_gamma_table), the dither's phase, the current limiter's
    // state and finish()'s scratch.
    float gamma_table[output::kGammaTableSize];
    output::Dither dither;
    output::Limiter limiter;
    output::Work work;

    // The drawing's slow state (wled_effects.EffectState): one show.
    effects::EffectState effects;
};

}  // namespace prph
