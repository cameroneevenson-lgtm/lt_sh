// prph::Features -- the POD mirror of prph_strk/wled_types.py `Features`, one value per analysis frame.
// Field order, defaults and meanings follow the Python dataclass; the tuple fields become fixed-capacity
// arrays plus a count (no allocation). Capacities: docs/ESP32_PORT_PLAN.md "Module inventory".
#pragma once

#include <cstdint>

#include "prph_constants.h"

namespace prph {

constexpr int kMaxTicks = 36;
constexpr int kMaxEchoes = 36;
constexpr int kMaxBeats = 8;
constexpr int kMaxGroove = 16;
constexpr int kMaxWideAt = 1 + wide_hits::WIDE_MAX_PARTIALS;  // a wide hit's centre, then its partials

struct Features {
    float levels[3] = {0.0f, 0.0f, 0.0f};  // bass, mid, treble, 0..1
    float beat = 0.0f;
    float onset = 0.0f;
    float hit = 0.0f;
    float mood = 0.0f;
    float bpm = 0.0f;  // 0 = unknown
    float confidence = 0.0f;
    float phase = 0.0f;
    float loud = 0.0f;
    float t = 0.0f;  // seconds since the show lit
    float lift[3] = {0.0f, 0.0f, 0.0f};
    int n_ticks = 0;
    float ticks[kMaxTicks][2] = {};  // (x along the strip, strength)
    int n_echoes = 0;
    float echoes[kMaxEchoes][2] = {};
    float entrance = 0.0f;
    float crash = 0.0f;
    float kick = 0.0f;
    float pulse[3] = {0.0f, 0.0f, 0.0f};
    float perc_share = 0.0f;
    float key_hue = 0.0f;
    float key_turn = 0.0f;
    float key_conf = 0.0f;
    float chord_turn = 0.0f;
    bool colour_clock = false;
    float tonal = 0.0f;
    float centroid = 0.5f;
    float theory = 0.0f;
    float warmth = 0.0f;
    float tension = 0.0f;
    float lock = 1.0f;
    float nudge = 0.0f;
    float sigma = 0.0f;
    float bar_pos = 0.0f;
    float bar_conf = 0.0f;
    int n_beats = 0;
    float beats[kMaxBeats][3] = {};  // (bpm, phase, weight)
    int change_count = -1;
    float change_period = 0.0f;
    float change_age = 0.0f;
    int n_groove = 0;
    float groove[kMaxGroove][3] = {};  // (bpm, beats since its place came round, weight)
    float walk = 0.0f;
    float walk_weight = 0.0f;
    float melody = 0.0f;
    float melody_weight = 0.0f;
    float melody_note = 0.0f;
    float melody_bend = 0.0f;
    bool melody_pin = false;
    bool melody_glow = false;
    bool rainbow = false;
    bool change_coast = false;
    float change_weight = 1.0f;
    float wide = 0.0f;  // wide_hits: this frame's wideband hit strength (0 = none) ...
    int n_wide_at = 0;
    float wide_at[kMaxWideAt][2] = {};  // ... and where it sparks as (x, strength): the centre first, then its partials
    bool swarm = false;                 // [wled] swarm: tiny sparks on each beat while the clock is sure
};

// The number of Python dataclass fields mirrored above (a tuple field counts once, as in Python).
// wled_types.py has 52 as of 2026-10-28 (checked with dataclasses.fields): the last three are wide, wide_at, swarm.
constexpr int kFeatureFieldCount = 52;

}  // namespace prph
