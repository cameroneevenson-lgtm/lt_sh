// Port of prph_strk/sections.py SectionMemory. Workstream A: the stub ((0, 0)); workstream G fills it, statement order
// following the Python.
#include "prph/sections.h"

#include "prph_constants.h"

namespace prph {

void SectionMemory::reset() { out = SectionRecall{}; }

SectionRecall SectionMemory::step(const Harmony& harmony, float rms_db, float centroid, float bar_phase, float bar_sure,
                                  float bpm, float dt) {
    (void)harmony;
    (void)rms_db;
    (void)centroid;
    (void)bar_phase;
    (void)bar_sure;
    (void)bpm;
    (void)dt;
    return out;
}

}  // namespace prph
