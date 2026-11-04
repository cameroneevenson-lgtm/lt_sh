// prph::Features -- the POD mirror of prph_strk/wled_types.py `Features`, one value per analysis frame.
// Field order, defaults and meanings follow the Python dataclass; the tuple fields become fixed-capacity
// arrays plus a count (no allocation). Capacities: docs/ESP32_PORT_PLAN.md "Module inventory".
#pragma once

#include <cstdint>

#include "prph_constants.h"

namespace prph {

constexpr int kMaxTicks = 36;
constexpr int kMaxEchoes = 36;
constexpr int kMaxGroove = 16;
constexpr int kMaxWideAt = 1 + wide_hits::WIDE_MAX_PARTIALS;  // a wide hit's centre, then its partials

struct Features {
    float levels[3] = {0.0f, 0.0f, 0.0f};  // bass, mid, treble, 0..1
    float beat = 0.0f;
    float hit = 0.0f;
    float mood = 0.0f;
    float bpm = 0.0f;  // 0 = unknown
    float confidence = 0.0f;
    float phase = 0.0f;
    float t = 0.0f;  // seconds since the show lit
    float lift[3] = {0.0f, 0.0f, 0.0f};
    int n_ticks = 0;
    float ticks[kMaxTicks][2] = {};  // (x along the strip, strength)
    int n_echoes = 0;
    float echoes[kMaxEchoes][2] = {};
    float entrance = 0.0f;
    float crash = 0.0f;
    float pulse[3] = {0.0f, 0.0f, 0.0f};
    float perc_share = 0.0f;
    float key_turn = 0.0f;
    float key_conf = 0.0f;
    float chord_turn = 0.0f;
    float centroid = 0.5f;
    int n_groove = 0;
    float groove[kMaxGroove][3] = {};  // (bpm, beats since its place came round, weight)
    float melody_weight = 0.0f;
    float melody_note = 0.0f;
    float melody_bend = 0.0f;
    float wide = 0.0f;  // wide_hits: this frame's wideband hit strength (0 = none) ...
    int n_wide_at = 0;
    float wide_at[kMaxWideAt][2] = {};  // ... and where it sparks as (x, strength): the centre first, then its partials
    float phase_sure = 1.0f;  // the beat clock's phase confidence 0..1 (tempo.Heard.phase_sure): the beat spark's brightness
    float cross_bpm = 0.0f;    // polyrhythm: the cross layer's beats a minute (0 = none): the second pulse's cadence ...
    float cross_phase = 0.0f;  // ... 0..1 within the cross beat (runs on at cross_bpm between analyses, held short of it) ...
    float cross_sure = 0.0f;   // ... how sure the layer is, 0..1: the second pulse's brightness ...
    float cross_x = 0.5f;      // ... and where it plays along the strip, 0..1
};

// The number of Python dataclass fields mirrored above (a tuple field counts once, as in Python): wled_types.py has 31 as
// of 2026-11-04 (lock added, then renamed phase_sure; the four cross_* fields; checked with dataclasses.fields), less
// melody_present, which is PC-only (esp_profile.PC_ONLY).
constexpr int kFeatureFieldCount = 30;

}  // namespace prph
