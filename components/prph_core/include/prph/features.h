// prph::Features -- the POD mirror of prph_strk/wled_types.py `Features`, one value per analysis frame.
// Field order, defaults and meanings follow the Python dataclass; the tuple fields become fixed-capacity
// arrays plus a count (no allocation). Capacities: docs/ESP32_PORT_PLAN.md "Module inventory".
#pragma once

#include <cstdint>

#include "prph/events.h"
#include "prph_constants.h"

namespace prph {

constexpr int kMaxGroove = 19;   // kalman.h kGrooveMaxPlaces: the longest bar's beats (BAR_K_MAX) + GROOVE_MAX peaks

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
    // The bar (tempo.BarMeter, docs/BAR_ACCENT_PLAN.md 1.1): the once-per-bar swell and the colour snap read these three.
    float bar_phase = 0.0f;   // 0..1 within the bar, the one at 0 (runs on between analyses at bpm / bar_beats)
    float bar_beats = 0.0f;   // beats per bar the groove and the bar phase run on: 4 by default, 0 while the tempo is unknown
    float bar_sure = 0.0f;    // how sure the bar is, 0..1 (eased): the swell's depth and the colour snap's gate; 0 = today's show
    // how far the music now stands over the song's own last ~15 s, 0..1 (tempo.Rise, docs/DYNAMIC_CONTRAST_PLAN.md 1.1): a
    // sustained rise lifts the whole strip's energy and every heard strike; 0 = today's show
    float rise = 0.0f;
    // Mode shading (harmony.mode_shade, docs/MODE_SHADING_PLAN.md 1.1): how far the key, then the chord now sounding, is
    // believed minor, 0..1 each; 0 and 0 = today's show
    float key_minor = 0.0f;
    float chord_minor = 0.0f;
    // The five show features (docs/GLOW_TAIL_LANDING_PLAN.md 1.1): each 0 = today's frame. None is PC-only.
    float melody_vibrato = 0.0f;   // melody.Melody: how surely the lead's held note carries a vibrato, 0..1
    float melody_sustain = 0.0f;   // melody.Melody: how long the note now held has stood steady, ramp(hold_s, BLOOM_FROM_S, BLOOM_FULL_S)
    float tail = 0.0f;             // tail.TailMeter: how long the recording's notes ring after they stop, dry 0 .. reverb-soaked 1
    float landing = 0.0f;          // song_end.SongEnd: the soft landing after a song ends, 0..1 (eased)
    float section_turn = 0.0f;     // sections.SectionMemory: the colour (key_turn + chord_turn, turns) this section drew last time ...
    float section_weight = 0.0f;   // ... and how far to recall it, 0..1
    float swing = 0.0f;            // tempo.Swing: where the music sits right now, -1 (quiet) .. 1 (loud), from its level over the last ~2 s
};

// The number of Python dataclass fields mirrored above (a tuple field counts once, as in Python): wled_types.py has 37 as
// of 2026-11-09 (checked with dataclasses.fields), less melody_present, which is PC-only (esp_profile.PC_ONLY).
constexpr int kFeatureFieldCount = 36;

}  // namespace prph
