// esp-dsp behind prph::RealFft (CONFIG_PRPH_FFT_ESPDSP; main/fft_backend.cpp). init() builds the twiddle table once,
// before any RealFft::forward runs (app_main, before the show starts).
#pragma once

namespace lt::fft_backend {

bool init();
bool ready();

}  // namespace lt::fft_backend
