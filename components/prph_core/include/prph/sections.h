// prph::SectionMemory -- port of prph_strk/sections.py `SectionMemory` (docs/GLOW_TAIL_LANDING_PLAN.md 2.5, item 2): a
// repeated section recalls the colour it drew last time it came round, (section_turn, section_weight).
// Workstream A: the contract; step() is a stub that reads (0, 0) (today's colour exactly). Workstream G writes the body, to
// the letter of the Python; no constant is typed here (prph_constants.h, namespace prph::sections). No allocation: the
// phrase ring and the sections are fixed arrays sized by SEC_MAX_PHRASES and SEC_MAX when they come.
#pragma once

#include "prph/harmony.h"

namespace prph {

struct SectionRecall {
    float turn = 0.0f;      // Features.section_turn: the colour (key_turn + chord_turn, turns) this section drew last time ...
    float weight = 0.0f;    // ... Features.section_weight: how far to recall it, 0..1
};

struct SectionMemory {
    SectionRecall out;

    // Forget every phrase and section (silence, a landing, a tempo gone).
    void reset();
    // One hop, after the harmony and the bar (both are inputs); the recall (also `out`).
    SectionRecall step(const Harmony& harmony, float rms_db, float centroid, float bar_phase, float bar_sure, float bpm,
                       float dt);
};

}  // namespace prph
