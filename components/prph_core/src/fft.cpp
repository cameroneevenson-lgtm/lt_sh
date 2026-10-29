#include "prph/fft.h"

#include <cmath>

namespace prph {

namespace {
constexpr float kTwoPi = 6.28318530717958647692f;

struct Twiddles {
    float re[fft_detail::kTableN / 2];
    float im[fft_detail::kTableN / 2];
    Twiddles() {
        for (int j = 0; j < fft_detail::kTableN / 2; ++j) {
            const float a = kTwoPi * static_cast<float>(j) / static_cast<float>(fft_detail::kTableN);
            re[j] = std::cos(a);
            im[j] = -std::sin(a);
        }
    }
};

const Twiddles& twiddles() {
    static const Twiddles t;  // built once, on first use (C++11 guarded initialisation)
    return t;
}
}  // namespace

namespace fft_detail {
const float* twiddle_re() { return twiddles().re; }
const float* twiddle_im() { return twiddles().im; }
}  // namespace fft_detail

template <int N>
RealFft<N>::RealFft() : re_(fft_detail::twiddle_re()), im_(fft_detail::twiddle_im()) {}

template <int N>
void RealFft<N>::forward(const float* in, float* work, float* out) const {
    constexpr int M = kHalf;
#if PRPH_FFT_BACKEND == 1
    // Pack even/odd samples as one complex sequence in natural order (nothing to move in place) for the port's FFT.
    if (in != work) {
        for (int i = 0; i < 2 * M; ++i) work[i] = in[i];
    }
    fft_detail::backend_complex_forward(work, M);
#else
    // Pack even/odd samples as one complex sequence, in bit-reversed order (in place when in is work: the same moves).
    int bits = 0;
    while ((1 << bits) < M) ++bits;
    const bool in_place = in == work;
    for (int i = 0; i < M; ++i) {
        unsigned r = 0;
        unsigned v = static_cast<unsigned>(i);
        for (int b = 0; b < bits; ++b) {
            r = (r << 1) | (v & 1u);
            v >>= 1;
        }
        if (!in_place) {
            work[2 * r] = in[2 * i];
            work[2 * r + 1] = in[2 * i + 1];
        } else if (static_cast<unsigned>(i) < r) {
            const float a = work[2 * i], b = work[2 * i + 1];
            work[2 * i] = work[2 * r];
            work[2 * i + 1] = work[2 * r + 1];
            work[2 * r] = a;
            work[2 * r + 1] = b;
        }
    }
    // Iterative radix-2 decimation in time.
    for (int len = 2; len <= M; len <<= 1) {
        const int half = len >> 1;
        const int step = (M / len) * kTwStride;
        for (int s = 0; s < M; s += len) {
            for (int j = 0; j < half; ++j) {
                const float wr = re_[j * step];
                const float wi = im_[j * step];
                float* a = work + 2 * (s + j);
                float* b = work + 2 * (s + j + half);
                const float tr = b[0] * wr - b[1] * wi;
                const float ti = b[0] * wi + b[1] * wr;
                b[0] = a[0] - tr;
                b[1] = a[1] - ti;
                a[0] += tr;
                a[1] += ti;
            }
        }
    }
#endif
    // Split into the real transform's N/2 + 1 bins. Bins k and M - k read only Z[k] and Z[M - k], so each pair is
    // computed from both before either is written: out may be work. Bins 0 and M (from Z[0]) go last.
    const float z0r = work[0], z0i = work[1];
    for (int k = 1; k <= M / 2; ++k) {
        const int m = M - k;
        const float kr = work[2 * k], ki = work[2 * k + 1];
        const float mr = work[2 * m], mi = work[2 * m + 1];
        {
            const float zr = kr;
            const float zi = ki;
            const float cr = mr;
            const float ci = -mi;                  // conj(Z[M-k])
            const float er = 0.5f * (zr + cr);     // even part
            const float ei = 0.5f * (zi + ci);
            const float dr = 0.5f * (zr - cr);     // (Z - conj)/2, odd part is that / i
            const float di = 0.5f * (zi - ci);
            const float orr = di;                  // (dr + i di) / i = di - i dr
            const float oi = -dr;
            const float rr = re_[k * kRotStride];
            const float ri = im_[k * kRotStride];
            out[2 * k] = er + rr * orr - ri * oi;
            out[2 * k + 1] = ei + rr * oi + ri * orr;
        }
        if (m != k) {  // the same for bin M - k, against conj(Z[k])
            const float zr = mr;
            const float zi = mi;
            const float cr = kr;
            const float ci = -ki;
            const float er = 0.5f * (zr + cr);
            const float ei = 0.5f * (zi + ci);
            const float dr = 0.5f * (zr - cr);
            const float di = 0.5f * (zi - ci);
            const float orr = di;
            const float oi = -dr;
            const float rr = re_[m * kRotStride];
            const float ri = im_[m * kRotStride];
            out[2 * m] = er + rr * orr - ri * oi;
            out[2 * m + 1] = ei + rr * oi + ri * orr;
        }
    }
    out[0] = z0r + z0i;
    out[1] = 0.0f;
    out[2 * M] = z0r - z0i;
    out[2 * M + 1] = 0.0f;
}

#if PRPH_FFT_BACKEND == 1
template <int N>
void RealFft<N>::forward_reference(const float* in, float* work, float* out) const {
    constexpr int M = kHalf;
    // Pack even/odd samples as one complex sequence, in bit-reversed order (in place when in is work: the same moves).
    int bits = 0;
    while ((1 << bits) < M) ++bits;
    const bool in_place = in == work;
    for (int i = 0; i < M; ++i) {
        unsigned r = 0;
        unsigned v = static_cast<unsigned>(i);
        for (int b = 0; b < bits; ++b) {
            r = (r << 1) | (v & 1u);
            v >>= 1;
        }
        if (!in_place) {
            work[2 * r] = in[2 * i];
            work[2 * r + 1] = in[2 * i + 1];
        } else if (static_cast<unsigned>(i) < r) {
            const float a = work[2 * i], b = work[2 * i + 1];
            work[2 * i] = work[2 * r];
            work[2 * i + 1] = work[2 * r + 1];
            work[2 * r] = a;
            work[2 * r + 1] = b;
        }
    }
    // Iterative radix-2 decimation in time.
    for (int len = 2; len <= M; len <<= 1) {
        const int half = len >> 1;
        const int step = (M / len) * kTwStride;
        for (int s = 0; s < M; s += len) {
            for (int j = 0; j < half; ++j) {
                const float wr = re_[j * step];
                const float wi = im_[j * step];
                float* a = work + 2 * (s + j);
                float* b = work + 2 * (s + j + half);
                const float tr = b[0] * wr - b[1] * wi;
                const float ti = b[0] * wi + b[1] * wr;
                b[0] = a[0] - tr;
                b[1] = a[1] - ti;
                a[0] += tr;
                a[1] += ti;
            }
        }
    }
    // Split into the real transform's N/2 + 1 bins. Bins k and M - k read only Z[k] and Z[M - k], so each pair is
    // computed from both before either is written: out may be work. Bins 0 and M (from Z[0]) go last.
    const float z0r = work[0], z0i = work[1];
    for (int k = 1; k <= M / 2; ++k) {
        const int m = M - k;
        const float kr = work[2 * k], ki = work[2 * k + 1];
        const float mr = work[2 * m], mi = work[2 * m + 1];
        {
            const float zr = kr;
            const float zi = ki;
            const float cr = mr;
            const float ci = -mi;                  // conj(Z[M-k])
            const float er = 0.5f * (zr + cr);     // even part
            const float ei = 0.5f * (zi + ci);
            const float dr = 0.5f * (zr - cr);     // (Z - conj)/2, odd part is that / i
            const float di = 0.5f * (zi - ci);
            const float orr = di;                  // (dr + i di) / i = di - i dr
            const float oi = -dr;
            const float rr = re_[k * kRotStride];
            const float ri = im_[k * kRotStride];
            out[2 * k] = er + rr * orr - ri * oi;
            out[2 * k + 1] = ei + rr * oi + ri * orr;
        }
        if (m != k) {  // the same for bin M - k, against conj(Z[k])
            const float zr = mr;
            const float zi = mi;
            const float cr = kr;
            const float ci = -ki;
            const float er = 0.5f * (zr + cr);
            const float ei = 0.5f * (zi + ci);
            const float dr = 0.5f * (zr - cr);
            const float di = 0.5f * (zi - ci);
            const float orr = di;
            const float oi = -dr;
            const float rr = re_[m * kRotStride];
            const float ri = im_[m * kRotStride];
            out[2 * m] = er + rr * orr - ri * oi;
            out[2 * m + 1] = ei + rr * oi + ri * orr;
        }
    }
    out[0] = z0r + z0i;
    out[1] = 0.0f;
    out[2 * M] = z0r - z0i;
    out[2 * M + 1] = 0.0f;
}
#endif

template class RealFft<512>;
template class RealFft<1024>;
template class RealFft<2048>;

}  // namespace prph
