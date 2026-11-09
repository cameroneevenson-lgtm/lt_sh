// prph pitch follower -- the port of melody.Melody (ESP32 plan task 27), on the resonator bank's readout since
// docs/RESONATOR_PLAN.md M2: Melody reads a ResSpectrum (its mag, ifreq and rms_db), as tools/esp_profile.py's ESP32
// profile runs it on the Analyzer's bank.
//
// Per analysis step:  bank.read(spec) -> melody.step(spec, dt).
// A reading with nothing to read (no note yet, no pitch this frame) is NaN, as in the profile's JSONL.
//
// The candidates lie on the MIDI grid (MEL_GRID a semitone, a power of two), so every candidate's pitch, and every
// difference of two, is exact in float as in the Python's double: a decision between two grid pitches that lands exactly
// on a threshold (two semitones is 4 grid steps) is the same on both sides. A pitch refined by the IF is a float on one
// side and a double on the other; a threshold that falls between the two is G2's event rule, as for every float.
#pragma once

#include <cstdint>

#include "prph/interpolator.h"  // frames_spanning
#include "prph/resonator.h"
#include "prph_constants.h"

namespace prph {

struct Lead {           // melody.Lead (less present: PC-only)
    float note = 0.0f;
    float bend = 0.0f;
    float weight = 0.0f;
    float vibrato = 0.0f;   // the held note's vibrato and sustain, 0..1 (docs/GLOW_TAIL_LANDING_PLAN.md 1.1; 0 until
    float sustain = 0.0f;   // workstream B reads them)
};

constexpr int kMelPartials = static_cast<int>(sizeof(melody::MEL_PARTIALS) / sizeof(melody::MEL_PARTIALS[0]));
constexpr int kMelKin = static_cast<int>(sizeof(melody::MEL_KIN) / sizeof(melody::MEL_KIN[0]));
constexpr int kMelIfPartials = melody::MEL_IF_PARTIALS;
// MEL_HI_HZ / MEL_LO_HZ is under 8 (three octaves), so the grid has at most 36 * MEL_GRID + 1 candidates (init checks).
constexpr int kMelMaxCandidates = 36 * melody::MEL_GRID + 1;
constexpr int max_sub() {
    int m = 0;
    for (int r : melody::MEL_SUB) m = r > m ? r : m;
    return m;
}
// the candidates scored under the range (never chosen): max(MEL_SUB) semitones of the grid below its first point
constexpr int kMelBelow = max_sub() * melody::MEL_GRID;
constexpr int kMelMaxScored = kMelBelow + kMelMaxCandidates;
constexpr int kVibRates = static_cast<int>(sizeof(melody::VIB_RATES_HZ) / sizeof(melody::VIB_RATES_HZ[0]));
constexpr int kMelMaxRun = 16;      // capacity of the run / recent rings: frames_spanning(MEL_STEADY_S) at 100 Hz and up

struct MelodyState {
    int count;                          // candidates on the grid
    int first;                          // the first one's MIDI x MEL_GRID
    float midi[kMelMaxCandidates];      // each candidate's pitch, MIDI (exact)
    float hz[kMelMaxCandidates];        // ... and its fundamental, Hz
    // Every scored candidate, the kMelBelow under the range first: each partial's place on the bins' log-frequency
    // axis (the bin below it and the way to the next, np.interp) and the candidate's score
    uint8_t part_bin[kMelMaxScored][kMelPartials];
    float part_frac[kMelMaxScored][kMelPartials];
    float scored[kMelMaxScored];
    uint8_t nearest[kMelMaxCandidates][kMelIfPartials];  // the bin nearest each of the first MEL_IF_PARTIALS partials
    int hold, steady;                   // frames_spanning(MEL_HOLD_S), frames_spanning(MEL_STEADY_S)
    bool has_last;                      // the line's pitch, MIDI (or none)
    float last;
    float run[kMelMaxRun];              // a jump's frames so far
    int n_run;
    float recent[kMelMaxRun];           // the line's pitch, oldest first, this frame last
    int n_recent;
    float levels[kMelMaxRun];           // the pitch's score, dB, oldest first
    int n_levels;
    bool has_pitch;                     // this frame's pitch, MIDI (or none)
    float pitch;
    float rival;
    bool has_rest, has_note_centre;
    float rest, note_centre;
    float since_note;
    float weight;
    int notes;
    Lead lead;
    bool ok;                            // the grid fits kMelMaxCandidates (test_pitch checks it)
    // The bloom's hold (Melody._step_hold) and the shimmer's lock-ins (Melody._step_vibrato), docs/GLOW_TAIL_LANDING_PLAN.md
    float hold_s;                       // seconds the note now held has stood steady
    bool has_hold_level, has_level_ease;
    float hold_level, level_ease;       // the score (dB) where the hold began, and eased over BLOOM_LEVEL_S
    float vib_hp;                       // the bend's slow part, semitones
    float vib_ms;                       // the fast part's mean square (cents^2), eased over VIB_TAU_S
    float vib_re[kVibRates], vib_im[kVibRates];     // the lock-ins' z
    float vib_on_s, vibrato;
    float vib_rate, vib_depth;          // the best lock-in's rate (Hz) and depth (cents) this frame
    float rot_dt;                       // the dt the rotations below were made for (0: none yet)
    float rot_decay, rot_cos[kVibRates], rot_sin[kVibRates];
};

class Melody {
public:
    void init(float frame_s);
    Lead step(const ResSpectrum& spec, float dt);
    const Lead& lead() const { return s_.lead; }
    float pitch() const;                // MIDI, or NaN
    float rival() const { return s_.rival; }
    float vib_rate() const { return s_.vib_rate; }
    float vib_depth() const { return s_.vib_depth; }
    float hold_s() const { return s_.hold_s; }
    int notes() const { return s_.notes; }
    bool ok() const { return s_.ok; }
    const MelodyState& state() const { return s_; }

private:
    bool scores(const ResSpectrum& spec);
    void parts_of(const float* mag, int a, float* parts) const;  // a: a scored candidate's index
    int choose(const float* mag);
    float refine(int best, const ResSpectrum& spec) const;
    int octave(int at, int semitones) const;
    static float fold(float apart);
    void new_note(float start);
    void reset_hold();
    void reset_vibrato();
    float step_hold(bool held, float dt);
    float step_vibrato(bool held, float bend, float dt);
    MelodyState s_;
};

}  // namespace prph
