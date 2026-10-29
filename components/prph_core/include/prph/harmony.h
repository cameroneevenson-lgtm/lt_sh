// prph::HarmonyTracker, scale_degree, colour_turns -- port of prph_strk/harmony.py (docs/ESP32_PORT_PLAN.md, task 13).
// Chord (36 templates) and key (24 profiles) from the 12-bin chroma; one step() per analysis frame. The Python is the
// reference; every constant comes from prph_constants.h (namespace prph::harmony). The module's whole state lives in
// HarmonyTracker (about 3.3 KB, no allocation anywhere); the integration task embeds it in Buffers.
#pragma once

namespace prph {

constexpr int HARMONY_CHORDS = 36;   // 12 roots x 3 qualities (maj, min, dom7), index = quality * 12 + root
constexpr int HARMONY_KEYS = 24;     // 12 tonics x 2 modes (major, minor), index = mode * 12 + tonic

struct HarmonyChord {
    int root = -1;                   // pitch class, C = 0; harmony::NO_ROOT when nothing fits
    int quality = -1;                // index into harmony::QUALITIES (0 maj, 1 min, 2 dom7); -1 with no root
    float confidence = 0.0f;
};

struct HarmonyKey {
    int tonic = 0;
    int mode = 0;                    // 0 major, 1 minor (harmony::MODE_WARMTH order)
    float confidence = 0.0f;
};

struct Harmony {
    HarmonyChord chord;
    HarmonyKey key;
    const char* degree = "";         // "tonic" ... "borrowed", "out", or "" (a string literal, never owned)
    float tension = 0.0f;
    float warmth = 0.0f;
    float weight = 0.0f;             // exactly 0.0f unless the key, the chord and the tonality all hold
    bool active() const { return weight > 0.0f; }
};

struct ScaleDegree {
    const char* degree;
    float tension;
    float warmth;
    float flare;
};

struct ColourTurns {
    float key_turn;                  // the key's home colour, turns 0..1
    float key_conf;                  // how sure the key is, 0..1
    float chord_turn;                // the chord's shift from home, turns
};

// (degree, tension, warmth, flare) for a chord in a key; quality 0..2, mode 0 major / 1 minor.
ScaleDegree scale_degree(int root, int quality, int key, int mode);
ColourTurns colour_turns(const Harmony& h);

class HarmonyTracker {
public:
    HarmonyTracker() { init(); }
    void init();                     // builds the templates and profiles, then reset()
    void reset();                    // a new song (or the first): the key fades in again from nothing
    // chroma_now: Timbre.chroma_now (12 bins, chromatic order; all zero for a silent or sub-floor frame, as
    // Listener passes it), tonal: Timbre.tonal, dt: the analysis step in seconds.
    Harmony step(const float* chroma_now, float tonal, float dt);

private:
    void poor(float dt);
    void chord(const float* chroma_now, float dt);
    void set_chord(int index);
    void update_key();
    bool relative(int a, int b) const;
    Harmony publish(float tonal);

    float templates_[HARMONY_CHORDS][12] = {};
    float bias_[HARMONY_CHORDS] = {};
    float profiles_[HARMONY_KEYS][12] = {};

    float quick_[12] = {};
    int cur_ = -1;                   // index of the current chord's template, -1 none
    float cur_conf_ = 0.0f;
    int cand_ = -1;
    float cand_t_ = 0.0f;
    float poor_t_ = 0.0f;
    float avg_[12] = {};
    float age_ = 0.0f;
    int key_ = -1;                   // index of the current key's profile, -1 none
    int rival_ = -1;
    float rival_t_ = 0.0f;
    float key_conf_ = 0.0f;
    float key_raw_ = 0.0f;
    float tau_ = 0.0f;
    float peak_ = 0.0f;
    float since_key_ = 0.0f;
    float silent_t_ = 0.0f;
    float flare_ = 0.0f;
    // the (chord, key) -> (degree, tension, warmth) cache of publish(); -1: empty
    int scale_chord_ = -1;
    int scale_key_ = -1;
    const char* scale_degree_ = "";
    float scale_tension_ = 0.0f;
    float scale_warmth_ = 0.0f;
};

}  // namespace prph
