// The FFT backend check (every build: esp-dsp is the device's FFT): at boot, before the show, prph::RealFft<N>::forward (esp-dsp) and
// forward_reference (prph's butterfly) run on the same fixed signals for N = 512, 1024 and 2048; the microseconds per
// transform of each and the largest |bin difference| against the largest |bin| go to the console and /status "fft_check".
// Tolerance: max |diff| <= 1e-5 x max |bin| (float rounding of two correct radix-2 orders is about 1e-6; a wrong twiddle
// table or bit order is 1e-1 and up). Scratch comes from the heap and is freed; nothing is kept but the results.
#pragma once

namespace lt {

class JsonW;

namespace fft_check {

// Runs the check (about 20 ms). Returns whether every size passed; the results stay for status_json.
bool run();
void status_json(JsonW& j);

}  // namespace fft_check
}  // namespace lt
