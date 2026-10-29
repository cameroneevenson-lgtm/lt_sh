// prph_core's FFT backend 1 (CONFIG_PRPH_FFT_ESPDSP): esp-dsp's radix-2 complex FFT, the ESP32 assembly, behind
// prph::RealFft. prph keeps the even/odd pack, the real split and the layout; this supplies the m-point complex transform
// (m = 256, 512 or 1024) in place, natural order in and out. esp-dsp's fft2r is decimation in frequency, so its output is
// bit-reversed and put back in order here. The twiddle table is ours: 4 KB in .bss for the largest m, cos/sin pairs
// exp(2 pi i k / 1024) for k < 512 in bit-reversed order, as dsps_fft2r_init_fc32 would build (it would malloc 16 KB for
// CONFIG_DSP_MAX_FFT_SIZE). One table serves every smaller m: the first m/2 entries of a bit-reversed table are the
// smaller size's own table. The ae32 kernel multiplies by (cos - i sin) = exp(-2 pi i k / m): prph's butterfly's twiddle.
#include "sdkconfig.h"

#if CONFIG_PRPH_FFT_ESPDSP

#include "dsps_fft2r.h"
#include "dsps_fft_tables.h"
#include "fft_backend.h"
#include "prph/fft.h"

namespace lt::fft_backend {

namespace {
constexpr int kMaxM = prph::fft_detail::kTableN / 2;  // 1024 complex points: the 2048-point real FFT
alignas(16) float g_w[kMaxM];                          // kMaxM / 2 (cos, sin) pairs
bool g_ready = false;
}  // namespace

bool init() {
    if (g_ready) return true;
    dsps_fft2r_rev_tables_init_fc32();  // the bit-reversal lookup tables dsps_bit_rev2r_fc32 reads (const, in flash)
    if (dsps_gen_w_r2_fc32(g_w, kMaxM) != ESP_OK) return false;
    if (dsps_bit_rev_fc32_ansi(g_w, kMaxM >> 1) != ESP_OK) return false;
    g_ready = true;
    return true;
}

bool ready() { return g_ready; }

}  // namespace lt::fft_backend

namespace prph::fft_detail {

void backend_complex_forward(float* data, int m) {
    dsps_fft2r_fc32_ae32_(data, m, lt::fft_backend::g_w);
    dsps_bit_rev2r_fc32(data, m);
}

}  // namespace prph::fft_detail

#endif  // CONFIG_PRPH_FFT_ESPDSP
