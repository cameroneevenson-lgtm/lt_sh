// prph::Buffers -- the draw side's state and the shared scratch, allocated once by the caller (the harness callocs it,
// the firmware heap_caps_malloc()s it in internal RAM, or places it in .bss). Core::init constructs it in place, so raw
// zeroed or uninitialised storage of sizeof(Buffers) bytes is enough. Nothing in the frame path allocates.
// The analysis modules' state lives in prph::Core itself (core.h); the two are separate blocks so neither has to fit the
// device's largest free block alone.
#pragma once

#include <cstdint>

#include "prph/effects.h"
#include "prph/fft.h"
#include "prph/output.h"

namespace prph {

constexpr int kBins1024 = RealFft<1024>::kBins;  // 513
constexpr int kBins2048 = RealFft<2048>::kBins;  // 1025
constexpr int kMaxVirtual = 288;                 // 2 x 144
constexpr int kMaxLeds = 288;

struct Buffers {
    // FFT scratch shared by every analyser (each uses it only inside its own step). The FFTs run in place in fft_out:
    // the windowed frame is written there and RealFft takes it as in, work and out at once. frame is the wide hits'
    // 512-sample window, which they reuse after their FFT (its rise goes there).
    float frame[512];
    float fft_out[2 * kBins2048];

    // The draw: render's float frame on the virtual pixels, and the finished G R B bytes for the LEDs.
    float rgb[kMaxVirtual * 3];
    uint8_t grb[kMaxLeds * 3];

    // The output stage: the float gamma table (output::make_gamma_table), the dither's residual, the current limiter's
    // state and finish()'s scratch.
    float gamma_table[output::kGammaTableSize];
    output::Dither dither;
    output::Limiter limiter;
    output::Work work;

    // The drawing's slow state (wled_effects.EffectState): one show.
    effects::EffectState effects;
};

}  // namespace prph
