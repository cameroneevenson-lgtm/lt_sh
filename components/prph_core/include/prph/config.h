// prph::Config -- the settings the installation owns (NVS on the device; defaults here = the PC's [wled] defaults and the
// desk unit's wiring, which tools/esp_profile.py's Profile mirrors). Defaults come from prph_constants.h, never retyped.
// Core::init reads it once; a change takes a new init (restart() keeps the Config).
#pragma once

#include "prph_constants.h"

namespace prph {

struct Config {
    float sample_rate = 22050.0f;
    int analysis_hz = 25;             // 25 or 50 (the profile's --analysis-hz); never faster: the thresholds are tuned at 50
    int n_leds[2] = {144, 144};       // the two outputs; Core::render writes n_leds[0] + n_leds[1] pixels, output 0 first
    int n_virtual = 144;              // pixels rendered, then stretched onto the LEDs (the profile's `virtual`)
    float max_ma = wled_output::MAX_MA_DEFAULT;
    float ma_per_led = wled_output::MA_PER_LED_DEFAULT;
    float idle_ma_per_led = wled_output::IDLE_MA_PER_LED_DEFAULT;
    float gamma = wled_output::GAMMA_DEFAULT;
    float gain = 1.0f;                // linear, on the float samples (device: MIC_GAIN from prph_mic_curve.h)
    bool mic_curve = false;           // multiply the bank's readout by prph_mic_curve.h at its bin centres
    // The look has no switches (2026-11-03: Cameron's look is the only one; the drawing and the locked
    // dither always run). What is left is the PC's [wled] settings (tools/esp_profile.py's Profile has the same names);
    // the defaults are config.Wled()'s, the "default" parity variant. The device's RAM escape hatch is the compile-time
    // PRPH_GLOW_COLOUR (effects.h), never a setting.
    int draw_fps = 50;        // a multiple of analysis_hz; the analysis never runs faster than 50 Hz
    float brightness = 1.0f;  // 0..1, applied before the dither and the limiter: the only dimmer
    // Device only, OUTSIDE parity (no Python counterpart; off in every parity run): treat the room's noise floor as
    // silence. The mic's gain lifts the quiet room ~27 dB over SILENCE_RMS, so without it the show never sees silence.
    // Measured per hop on the bank against MIC_FLOOR_DB (prph_mic_curve.h); while closed the analysers read a silent
    // readout. See core.h.
    bool silence_gate = false;
    // Device only: the mic gain follows the median level of the last minutes' music (AutoGain, prph/auto_gain.h), within
    // +-12 dB of `gain`, aiming at auto_gain_target_db. Off on the PC and in every parity run.
    bool auto_gain = false;
    float auto_gain_target_db = -22.5f;
};

}  // namespace prph
