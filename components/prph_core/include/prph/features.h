// prph::Features -- the POD mirror of prph_strk/wled_types.py `Features`, one value per analysis frame.
// Field order, defaults and meanings follow the Python dataclass; the tuple fields become fixed-capacity
// arrays plus a count (no allocation). Capacities: docs/ESP32_PORT_PLAN.md "Module inventory".
#pragma once

#include <cstdint>

#include "prph/events.h"
#include "prph_constants.h"

namespace prph {

constexpr int kMaxGroove = 16;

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
    int n_events = 0;                   // events.EventDetector: this frame's heard events (docs/M3B_PLAN.md; prph::Events fills them since step D1) ...
    Event events[kMaxEvents] = {};
    int n_echoes = 0;                   // ... and the other strip's strikes (PC stereo only: 0 on the device)
    Event echoes[kMaxEvents] = {};
    float entrance = 0.0f;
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
    float phase_sure = 1.0f;  // the beat clock's phase confidence 0..1 (tempo.Heard.phase_sure): the beat spark's brightness
};

// The number of Python dataclass fields mirrored above (a tuple field counts once, as in Python): wled_types.py has 24 as
// of 2026-11-05 (checked with dataclasses.fields), less melody_present, which is PC-only (esp_profile.PC_ONLY).
constexpr int kFeatureFieldCount = 23;

}  // namespace prph
