// prph::Config -- the settings the installation owns (NVS on the device; defaults here = the PC's [wled]
// defaults and the desk unit's wiring). Defaults come from prph_constants.h, never retyped.
#pragma once

#include "prph_constants.h"

namespace prph {

struct Config {
    float sample_rate = 22050.0f;
    int analysis_hz = 25;
    int n_leds[2] = {144, 144};
    bool mirror = true;
    int n_virtual = 144;
    float max_ma = wled_output::MAX_MA_DEFAULT;
    float ma_per_led = wled_output::MA_PER_LED_DEFAULT;
    float idle_ma_per_led = wled_output::IDLE_MA_PER_LED_DEFAULT;
    float gamma = wled_output::GAMMA_DEFAULT;
    float gain = 1.0f;  // linear, on the float samples (device: MIC_GAIN from prph_mic_curve.h)
    bool melody_glow = false;
    bool colour_clock = false;
    bool mic_curve = false;  // multiply both magnitude spectra by prph_mic_curve.h (unity by default)
};

}  // namespace prph
