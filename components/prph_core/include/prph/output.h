// Final stages between Core::render and the LEDs: virtual -> physical pixel resample, gamma LUT,
// current limiter, GRB packing. STUB-grade: simple and deterministic; parity against wled_output.py
// (task 15) refines it.
#pragma once

#include <cstdint>

namespace prph::output {

// 256-entry LUT: round(255 * (i / 255) ^ gamma).
void make_gamma_lut(float gamma, uint8_t* lut);

struct Limiter {
    float max_ma = 2200.0f;
    float ma_per_led = 60.0f;  // one LED at full white
    float idle_ma_per_led = 1.0f;
    float recover_s = 0.5f;
    float scale = 1.0f;  // current gain, <= 1
};

// rgb: n_virtual x 3 floats 0..1. Writes n_leds x 3 bytes in G,R,B order. dt = seconds since the last call.
void finish(const float* rgb, int n_virtual, int n_leds, const uint8_t* gamma_lut, Limiter& limiter, float dt,
            uint8_t* grb);

}  // namespace prph::output
