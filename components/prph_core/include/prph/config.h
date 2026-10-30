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
    bool mirror = false;              // single strip, bass at LED 0 (Cameron, 2026-10-26)
    int n_virtual = 144;              // pixels rendered, then stretched onto the LEDs (the profile's `virtual`)
    float max_ma = wled_output::MAX_MA_DEFAULT;
    float ma_per_led = wled_output::MA_PER_LED_DEFAULT;
    float idle_ma_per_led = wled_output::IDLE_MA_PER_LED_DEFAULT;
    float gamma = wled_output::GAMMA_DEFAULT;
    float gain = 1.0f;                // linear, on the float samples (device: MIC_GAIN from prph_mic_curve.h)
    bool melody_glow = false;
    bool melody_glow_colour = false;  // experimental, needs melody_glow: the glow takes the strip's hue around it, leaning with the bend
    bool white_soft = false;          // [wled] white_soft: the final composite's white soft-clipped above a knee
    bool colour_clock = false;
    bool beat_blend = false;          // [wled] beat_blend: BeatBlend on the Kalman clock (Features.n_beats/beats)
    bool sway_clock = false;          // [wled] sway_clock: ChangeClock + BusyMeter (Features.change_*), sway_clock() in the effects
    float spark_width = 1.0f;         // [wled] spark_width, 0.2..2.0: ticks and sparks this x their sigma (Core::init refuses outside)
    bool colour_hits = false;         // [wled] colour_hits: every flash takes the picture's own colour (hit_hue)
    bool clear_hits = false;          // [wled] clear_hits: hits combine by max, fade faster as they come faster
    bool mic_curve = false;           // multiply the three magnitude spectra by prph_mic_curve.h (main, pitch, wide hits)
    int timbre_bands = 96;            // the timbre's medians on this many log bands (the profile's TIMBRE_BANDS; 1..128)
    // The look ([wled] in the PC's config.toml; tools/esp_profile.py's Profile has the same names). The defaults are
    // config.Wled()'s, the "default" parity variant; the "live" variant is inertia + dither + brightness 0.35.
    int draw_fps = 50;        // a multiple of analysis_hz; the analysis never runs faster than 50 Hz
    bool inertia = false;     // the drawing's springs, and (with it) the interlaced wide hit: EffectState inertia + interlace
    bool swarm = false;       // sparks on locked beats
    bool dither = false;      // temporal dither of the 8-bit output
    bool dither_lock = false; // ... a pixel's three channels stepping together (output::Dither::lock)
    float brightness = 1.0f;  // 0..1, applied before the dither and the limiter
    bool wide_hits = true;    // the wideband hit detector (WideHits)
    int wide_window = 512;    // its FFT length in samples: 512 only (the device FFT is radix-2); the PC's is 463 at 22.05 kHz
    // Device only, OUTSIDE parity (no Python counterpart; off in every parity run): treat the room's noise floor as
    // silence. The mic's gain lifts the quiet room ~27 dB over SILENCE_RMS, so without it the show never sees silence.
    // Measured per hop against MIC_FLOOR_DB (prph_mic_curve.h); while closed the analysers are fed zeros. See core.h.
    bool silence_gate = false;
};

}  // namespace prph
