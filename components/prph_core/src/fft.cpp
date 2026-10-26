#include "prph/fft.h"

#include <cmath>

namespace prph {

namespace {
constexpr float kTwoPi = 6.28318530717958647692f;
}

template <int N>
RealFft<N>::RealFft() {
    for (int k = 0; k < kHalf / 2; ++k) {
        const float a = kTwoPi * static_cast<float>(k) / static_cast<float>(kHalf);
        tw_re_[k] = std::cos(a);
        tw_im_[k] = -std::sin(a);
    }
    for (int k = 0; k < kHalf; ++k) {
        const float a = kTwoPi * static_cast<float>(k) / static_cast<float>(N);
        rot_re_[k] = std::cos(a);
        rot_im_[k] = -std::sin(a);
    }
}

template <int N>
void RealFft<N>::forward(const float* in, float* work, float* out) const {
    constexpr int M = kHalf;
    // Pack even/odd samples as one complex sequence, in bit-reversed order.
    int bits = 0;
    while ((1 << bits) < M) ++bits;
    for (int i = 0; i < M; ++i) {
        unsigned r = 0;
        unsigned v = static_cast<unsigned>(i);
        for (int b = 0; b < bits; ++b) {
            r = (r << 1) | (v & 1u);
            v >>= 1;
        }
        work[2 * r] = in[2 * i];
        work[2 * r + 1] = in[2 * i + 1];
    }
    // Iterative radix-2 decimation in time.
    for (int len = 2; len <= M; len <<= 1) {
        const int half = len >> 1;
        const int step = M / len;
        for (int s = 0; s < M; s += len) {
            for (int j = 0; j < half; ++j) {
                const float wr = tw_re_[j * step];
                const float wi = tw_im_[j * step];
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
    // Split into the real transform's N/2 + 1 bins.
    out[0] = work[0] + work[1];
    out[1] = 0.0f;
    out[2 * M] = work[0] - work[1];
    out[2 * M + 1] = 0.0f;
    for (int k = 1; k < M; ++k) {
        const float zr = work[2 * k];
        const float zi = work[2 * k + 1];
        const float cr = work[2 * (M - k)];
        const float ci = -work[2 * (M - k) + 1];  // conj(Z[M-k])
        const float er = 0.5f * (zr + cr);        // even part
        const float ei = 0.5f * (zi + ci);
        const float dr = 0.5f * (zr - cr);        // (Z - conj)/2, odd part is that / i
        const float di = 0.5f * (zi - ci);
        const float orr = di;                      // (dr + i di) / i = di - i dr
        const float oi = -dr;
        out[2 * k] = er + rot_re_[k] * orr - rot_im_[k] * oi;
        out[2 * k + 1] = ei + rot_re_[k] * oi + rot_im_[k] * orr;
    }
}

template class RealFft<1024>;
template class RealFft<2048>;

}  // namespace prph
