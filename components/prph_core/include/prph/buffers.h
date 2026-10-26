// prph::Buffers -- every array the core uses, allocated once by the caller (the harness mallocs it, the
// firmware heap_caps_malloc()s it in internal RAM). Nothing in the frame path allocates.
#pragma once

#include <cstdint>

#include "prph/fft.h"

namespace prph {

constexpr int kRingSize = 2048;
constexpr int kBins1024 = RealFft<1024>::kBins;  // 513
constexpr int kBins2048 = RealFft<2048>::kBins;  // 1025
constexpr int kMaxVirtual = 288;                 // 2 x 144
constexpr int kMaxLeds = 288;

struct Buffers {
    float ring[kRingSize];         // newest samples, written circularly by Core::feed
    float window1024[1024];        // analysis window tables (filled by Core::init)
    float window2048[2048];
    float frame[2048];             // windowed frame, input to the FFT
    float fft_work[2048];          // shared FFT scratch (RealFft<N>::kScratchFloats <= 2048)
    float fft_out[2 * kBins2048];  // interleaved complex output, shared by both FFTs
    float mag1024[kBins1024];      // magnitude spectra, after the optional mic curve
    float mag2048[kBins2048];
    float rgb[kMaxVirtual * 3];    // Core::render output, 0..1 float
    uint8_t grb[kMaxLeds * 3];     // output::finish result
    uint8_t gamma_lut[256];
};

}  // namespace prph
