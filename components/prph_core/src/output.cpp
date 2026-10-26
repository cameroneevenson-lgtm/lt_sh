#include "prph/output.h"

#include <cmath>

namespace prph::output {

namespace {
uint8_t to_byte(float v) {
    if (!(v > 0.0f)) return 0;
    if (v >= 1.0f) return 255;
    return static_cast<uint8_t>(v * 255.0f + 0.5f);
}
}  // namespace

void make_gamma_lut(float gamma, uint8_t* lut) {
    for (int i = 0; i < 256; ++i) {
        const float v = std::pow(static_cast<float>(i) / 255.0f, gamma);
        lut[i] = to_byte(v);
    }
}

void finish(const float* rgb, int n_virtual, int n_leds, const uint8_t* gamma_lut, Limiter& limiter, float dt,
            uint8_t* grb) {
    if (n_virtual <= 0 || n_leds <= 0) return;
    float lit = 0.0f;  // sum of channel bytes / 765 over all LEDs: "LEDs at full white"
    for (int i = 0; i < n_leds; ++i) {
        // Linear resample of the virtual strip onto the physical one.
        const float pos = (n_leds > 1) ? static_cast<float>(i) * static_cast<float>(n_virtual - 1) /
                                              static_cast<float>(n_leds - 1)
                                       : 0.0f;
        int i0 = static_cast<int>(pos);
        if (i0 > n_virtual - 1) i0 = n_virtual - 1;
        const int i1 = (i0 + 1 < n_virtual) ? i0 + 1 : i0;
        const float fr = pos - static_cast<float>(i0);
        float c[3];
        for (int ch = 0; ch < 3; ++ch) {
            c[ch] = rgb[3 * i0 + ch] * (1.0f - fr) + rgb[3 * i1 + ch] * fr;
        }
        const uint8_t r = gamma_lut[to_byte(c[0])];
        const uint8_t g = gamma_lut[to_byte(c[1])];
        const uint8_t b = gamma_lut[to_byte(c[2])];
        grb[3 * i] = g;
        grb[3 * i + 1] = r;
        grb[3 * i + 2] = b;
        lit += static_cast<float>(r + g + b) / 765.0f;
    }
    const float idle = limiter.idle_ma_per_led * static_cast<float>(n_leds);
    const float est = idle + lit * (limiter.ma_per_led - limiter.idle_ma_per_led);
    float target = 1.0f;
    if (est > limiter.max_ma && est > idle) target = (limiter.max_ma - idle) / (est - idle);
    if (target < 0.0f) target = 0.0f;
    float s = limiter.scale + dt / limiter.recover_s;
    if (s > 1.0f) s = 1.0f;
    if (s > target) s = target;
    limiter.scale = s;
    if (s < 1.0f) {
        for (int i = 0; i < 3 * n_leds; ++i) grb[i] = to_byte(static_cast<float>(grb[i]) / 255.0f * s);
    }
}

}  // namespace prph::output
