// The render check's input (main/render_check.cpp on the device, tools/render_check_ref.cpp on the host): a fixed loud
// passage of kFrames draws at 100 fps, built with + - * / only (correctly rounded on both sides, no libm), so the device
// and the host hand effects::render the same bits. Loud (0.78), mood 0.45 with theory 0.5 (the shadows' offsets on: they
// need mood under OFFSET_MOOD_ZERO), 28 ticks at fixed LCG places, a beat every 25 draws: the content of W5's slowest
// draws (16-32 ticks at mood 0.44-0.69, loud 0.77-0.79). Header-only, no IDF.
#pragma once

#include <cstdint>

#include "prph/features.h"

namespace lt::render_check {

constexpr int kFrames = 50;
constexpr int kPixels = 288;
constexpr int kDrawFps = 100;
constexpr int kTicks = 28;

inline void loud_features(int k, prph::Features& f) {
    f = prph::Features{};
    const float beat_pos = static_cast<float>(k % 25) / 25.0f;
    f.levels[0] = 0.80f;
    f.levels[1] = 0.65f;
    f.levels[2] = 0.55f;
    f.beat = 1.0f - beat_pos;
    f.onset = (k % 25 == 0) ? 0.9f : 0.1f;
    f.hit = (k % 25 == 0) ? 0.8f : 0.0f;
    f.kick = f.hit;
    f.mood = 0.45f;
    f.bpm = 120.0f;
    f.confidence = 0.9f;
    f.phase = static_cast<float>(k % 50) / 50.0f;
    f.loud = 0.78f;
    f.t = static_cast<float>(k + 1) / static_cast<float>(kDrawFps);
    f.lift[0] = 0.6f;
    f.lift[1] = 0.4f;
    f.lift[2] = 0.3f;
    f.n_ticks = kTicks;
    uint32_t seed = 0x9E3779B9u;
    for (int i = 0; i < kTicks; ++i) {
        seed = seed * 1664525u + 1013904223u;
        f.ticks[i][0] = static_cast<float>(seed >> 8) / 16777216.0f;
        seed = seed * 1664525u + 1013904223u;
        f.ticks[i][1] = 0.3f + 0.5f * (static_cast<float>(seed >> 8) / 16777216.0f);
    }
    f.pulse[0] = 0.7f;
    f.pulse[1] = 0.5f;
    f.pulse[2] = 0.4f;
    f.perc_share = 0.5f;
    f.key_hue = 0.3f;
    f.key_conf = 0.6f;
    f.tonal = 0.5f;
    f.centroid = 0.55f;
    f.theory = 0.5f;
    f.warmth = 0.5f;
    f.tension = 0.3f;
    f.bar_pos = f.phase;
    f.bar_conf = 0.7f;
    f.walk = 0.2f;
    f.walk_weight = 0.5f;
    f.melody = 0.3f;
    f.melody_weight = 0.6f;
    f.melody_note = 0.4f;
}

}  // namespace lt::render_check
