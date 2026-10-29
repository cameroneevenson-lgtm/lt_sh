// Radix-2 real FFT, float only, no allocation. One class template serves 512 (wide hits), 1024 (main analysis) and 2048
// (pitch) points; it runs in caller-supplied scratch.
// Output is numpy.fft.rfft's layout: N/2 + 1 complex bins as interleaved (re, im) floats.
// Method: an N/2-point complex FFT of the even/odd packed input, then the standard real-FFT split.
//
// Twiddles: every size reads one shared table, exp(-2 pi i j / 2048) for j < 1024, built once on the first RealFft
// constructed (8 KB in all, where each size owning its own took 21 KB). Size N's factor exp(-2 pi i k / M) is entry
// k * 2048 / M: the angle kTwoPi * k / M in float32 equals kTwoPi * (k * 2048 / M) / 2048 bit for bit (scaling by a
// power of two is exact in both the product and the quotient), so the values are the ones each size used to compute.
//
// PRPH_FFT_BACKEND (compile-time, default 0): 0 runs the radix-2 butterfly below; 1 hands the N/2-point complex FFT to the
// port's fft_detail::backend_complex_forward (lt_sh: esp-dsp's dsps_fft2r_fc32 on the ESP32) and keeps the pack, the real
// split and the layout. A backend's bins differ from the butterfly's within float rounding (another operation order). That
// is fine: the device show need not match the PC bit for bit (Cameron, 2026-10-29; docs/RENDER_LUT_PLAN.md section 4), so
// the host's backend 0 is simply the host's FFT, not a reference the device must reproduce. A port on backend 1 gets
// forward_reference(), the butterfly, for its own tolerance check (lt_sh's fft_check: within 1e-5 of the largest bin).
#pragma once

#ifndef PRPH_FFT_BACKEND
#define PRPH_FFT_BACKEND 0
#endif

namespace prph {

namespace fft_detail {
constexpr int kTableN = 2048;  // the largest RealFft
// cos(a) and -sin(a), a = kTwoPi * j / kTableN in float32, j < kTableN / 2. Built on the first call (thread-safe).
const float* twiddle_re();
const float* twiddle_im();
#if PRPH_FFT_BACKEND == 1
// Defined by the port: the forward complex FFT of m points (256, 512 or 1024) in place in data (interleaved re, im;
// natural order in and out), twiddles exp(-2 pi i k / m), no scaling: what the butterfly computes.
void backend_complex_forward(float* data, int m);
#endif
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
#if PRPH_FFT_BACKEND == 1
    // The butterfly forward() runs on backend 0, for a port's check of its backend: same contract as forward().
    void forward_reference(const float* in, float* work, float* out) const;
#endif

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
