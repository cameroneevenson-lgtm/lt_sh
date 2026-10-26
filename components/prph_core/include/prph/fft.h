// Radix-2 real FFT, float only, no allocation. One class template serves 1024 (main analysis) and 2048
// (pitch) points: RealFft<N> owns its twiddle tables and runs in caller-supplied scratch.
// Output is numpy.fft.rfft's layout: N/2 + 1 complex bins as interleaved (re, im) floats.
// Method: an N/2-point complex FFT of the even/odd packed input, then the standard real-FFT split.
#pragma once

namespace prph {

template <int N>
class RealFft {
    static_assert(N >= 8 && (N & (N - 1)) == 0, "N must be a power of two >= 8");

public:
    static constexpr int kSize = N;
    static constexpr int kBins = N / 2 + 1;
    static constexpr int kHalf = N / 2;
    static constexpr int kScratchFloats = N;  // kHalf complex values

    RealFft();

    // in: N real samples. work: kScratchFloats floats (must not alias in or out).
    // out: 2 * kBins floats, interleaved (re0, im0, re1, im1, ...).
    void forward(const float* in, float* work, float* out) const;

private:
    float tw_re_[kHalf / 2];  // exp(-2 pi i k / kHalf), k < kHalf / 2
    float tw_im_[kHalf / 2];
    float rot_re_[kHalf];  // exp(-2 pi i k / N), k < kHalf (real-FFT post-processing)
    float rot_im_[kHalf];
};

extern template class RealFft<1024>;
extern template class RealFft<2048>;

}  // namespace prph
