// prph::HarmonyTracker, colour_turns -- port of prph_strk/harmony.py (docs/ESP32_PORT_PLAN.md, task 13).
// Chord (36 templates) and key (24 profiles) from the 12-bin chroma, the key's mode from the settled chords (the mode
// reader); one step() per analysis frame. The Python is the reference; every constant comes from prph_constants.h
// (namespace prph::harmony). The module's whole state lives in HarmonyTracker (about 3.8 KB, no allocation anywhere);
// the integration task embeds it in Buffers.
#pragma once

namespace prph {

constexpr int HARMONY_CHORDS = 36;   // 12 roots x 3 qualities (maj, min, dom7), index = quality * 12 + root
constexpr int HARMONY_KEYS = 24;     // 12 tonics x 2 modes (major, minor), index = mode * 12 + tonic
constexpr int HARMONY_MODE_RING = 64;     // harmony::MODE_RING: the settled chords the mode reader keeps
constexpr int HARMONY_MODE_LOOP_MAX = 8;  // harmony::MODE_LOOP_MAX: the longest loop period

struct HarmonyChord {
    int root = -1;                   // pitch class, C = 0; harmony::NO_ROOT when nothing fits
    int quality = -1;                // index into harmony::QUALITIES (0 maj, 1 min, 2 dom7); -1 with no root
    float confidence = 0.0f;
};

struct HarmonyKey {
    int tonic = 0;
    int mode = 0;                    // 0 major, 1 minor (major first)
    float confidence = 0.0f;
    float mode_sure = 1.0f;          // 0..1 how far the settled chords back the mode (harmony::MODE_BASE with none)
};

struct Harmony {
    HarmonyChord chord;
    HarmonyKey key;
    float weight = 0.0f;             // exactly 0.0f unless the key, the chord and the tonality all hold
    bool active() const { return weight > 0.0f; }
};

struct ColourTurns {
    float key_turn;                  // the key's home colour, turns 0..1
    float key_conf;                  // how sure the key is, 0..1
    float chord_turn;                // the chord's shift from home, turns
};

ColourTurns colour_turns(const Harmony& h);

struct ModeShade {
    float key_minor;                 // how far the key is believed minor, 0..1
    float chord_minor;               // how far the chord now sounding is believed minor, 0..1
};

// harmony.mode_shade (docs/MODE_SHADING_PLAN.md 1.2): the mode as the drawer reads it (Features.key_minor/chord_minor).
ModeShade mode_shade(const Harmony& h);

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
    static int signature(int k);     // the key's signature: its major tonic (a minor key: its relative major's)
    Harmony publish(float tonal);
    // the mode reader (Python _mode, _mode_forget, _follow_chord, _settle, _find_loop)
    Harmony read_mode(Harmony h, float dt);
    void mode_forget();
    void follow_chord(const HarmonyChord& chord, double step);
    void settle(int lab, double conf);
    void find_loop(int n);
    int at(int i) const { return ring_[i % HARMONY_MODE_RING]; }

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
    float recent_[12] = {};          // the chroma over about KEY_RECENT_S (the signature-disagreement forgetting)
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

    // the mode reader's state, in double where the Python's float64 sums meet a threshold
    int lab_ = -1;                   // the current chord label's run: its chord (template index), -1 none
    double lab_t_ = 0.0;
    double lab_c_ = 0.0;             // the run's confidence x seconds
    bool settled_ = false;
    bool cad_ = false;               // the run arrived by a cadence that has not counted yet
    double cad_w_ = 0.0;
    int sig_ = -2;                   // the signature the decision is for (-1: no key)
    int minor_ = -1;                 // the decision: -1 none yet, 0 major, 1 minor
    bool decided_ = false;           // the evidence (not the profiles) has decided it on this signature
    double ev_[HARMONY_KEYS] = {};   // evidence per key, 0..11 major tonics, 12..23 minor tonics
    int ring_[HARMONY_MODE_RING] = {};   // the settled chords: settled chord number i at ring_[i % HARMONY_MODE_RING]
    int n_ = 0;                      // settled chords so far
    double n_conf_ = 0.0;            // the last settled chord's mean confidence
    int period_ = 0;                 // the loop's period, 0 none
    int sec_ = 0;                    // the section's first settled chord
    int last_cyc_[HARMONY_MODE_LOOP_MAX] = {};
    int last_cyc_len_ = 0;
    int last_head_ = -1;
    int head_key_ = -1;              // the level's key (the loop's head, or the chord that broke the last loop), -1 none
    double head_w_ = 0.0;
};

}  // namespace prph
