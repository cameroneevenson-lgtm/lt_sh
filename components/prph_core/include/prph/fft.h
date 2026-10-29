// Radix-2 real FFT, float only, no allocation. One class template serves 512 (wide hits), 1024 (main analysis) and 2048
// (pitch) points; it runs in caller-supplied scratch.
// Output is numpy.fft.rfft's layout: N/2 + 1 complex bins as interleaved (re, im) floats.
// Method: an N/2-point complex FFT of the even/odd packed input, then the standard real-FFT split.
//
// Twiddles: every size reads one shared table, exp(-2 pi i j / 2048) for j < 1024, built once on the first RealFft
// constructed (8 KB in all, where each size owning its own took 21 KB). Size N's factor exp(-2 pi i k / M) is entry
// k * 2048 / M: the angle kTwoPi * k / M in float32 equals kTwoPi * (k * 2048 / M) / 2048 bit for bit (scaling by a
// power of two is exact in both the product and the quotient), so the values are the ones each size used to compute.
#pragma once

namespace prph {

namespace fft_detail {
constexpr int kTableN = 2048;  // the largest RealFft
// cos(a) and -sin(a), a = kTwoPi * j / kTableN in float32, j < kTableN / 2. Built on the first call (thread-safe).
const float* twiddle_re();
const float* twiddle_im();
}  // namespace fft_detail

template <int N>
class RealFft {
    static_assert(N >= 8 && (N & (N - 1)) == 0, "N must be a power of two >= 8");
    static_assert(N <= fft_detail::kTableN, "the shared twiddle table covers N <= 2048");

public:
    static constexpr int kSize = N;
    static constexpr int kBins = N / 2 + 1;
    static constexpr int kHalf = N / 2;
    static constexpr int kScratchFloats = N;  // kHalf complex values

    RealFft();

    // in: N real samples. work: kScratchFloats floats. out: 2 * kBins floats, interleaved (re0, im0, re1, im1, ...).
    // work may be in, out may be work (in place: one buffer of 2 * kBins floats); otherwise they must not overlap.
    // The values are the same bit for bit either way.
    void forward(const float* in, float* work, float* out) const;

private:
    // The shared table: exp(-2 pi i k / kHalf) is entry k * kTwStride, exp(-2 pi i k / N) entry k * kRotStride.
    static constexpr int kTwStride = fft_detail::kTableN / kHalf;
    static constexpr int kRotStride = fft_detail::kTableN / N;
    const float* re_;
    const float* im_;
};

extern template class RealFft<512>;
extern template class RealFft<1024>;
extern template class RealFft<2048>;

}  // namespace prph
