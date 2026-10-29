// prph pitch followers -- ports of bass_walk.BassWalk and melody.Melody (ESP32 plan task 27), both on ONE shared
// 2048-point pitch spectrum at 22.05 kHz (PitchSpectrum), as tools/esp_profile.py's ESP32 profile runs them (there each
// class takes its own rfft of the same samples through the same window: the same spectrum).
//
// Per analysis step:  spectrum.feed(hop samples, already times MIC_GAIN) -> spectrum.step(scratch)
//                     -> walk.step(spectrum, dt) -> melody.step(spectrum, dt).
// A reading with nothing to read (no note yet, no pitch this frame) is NaN, as in the profile's JSONL.
//
// Melody's decisions on its semitone grid (MEL_NEAR, MEL_JOIN, MEL_KIN_SPAN, the new note's octave) compare differences
// of grid pitches that land EXACTLY on the thresholds (two semitones is 20 grid steps), so the Python's answer there is
// decided by float64 rounding (e.g. 16 of the 618 pairs 2.0 apart read as "> 2.0"). Nudging those thresholds by 1e-9
// changes notes on 4 of the 14 vectors, so the port reproduces those float64 results exactly: init builds each grid
// pitch as the exact integer the Python's double holds (in 2^-56 units, with an integer model of the double arithmetic,
// lo_midi's log2 included) and the frame path compares those integers. No double anywhere.
#pragma once

#include <cstddef>
#include <cstdint>

#include "prph/fft.h"
#include "prph/interpolator.h"  // frames_spanning
#include "prph_constants.h"

namespace prph {

constexpr int kPitchWindow = 2048;
constexpr int kPitchBins = RealFft<kPitchWindow>::kBins;  // 1025

// FFT scratch, pointing into the caller's buffers (frame >= 2048 floats, work >= RealFft<2048>::kScratchFloats,
// out >= 2 * kPitchBins). May alias Buffers.fft_out in place, or Buffers.frame + fft_out; used only inside PitchSpectrum::step().
struct PitchScratch {
    float* frame;
    float* work;
    float* out;
};

struct PitchSpectrumState {
    float buf[kPitchWindow];       // the latest 2048 samples, oldest first
    float hann[kPitchWindow];      // np.hanning(2048): SYMMETRIC (n / 2047)
    float spectrum[kPitchBins];    // |rfft(buf * hann)| x curve
    const float* curve;            // kPitchBins multipliers (build_mic_curve_bins at 2048), or nullptr for unity
    float rms_db;                  // 20 log10(rms(buf) + 1e-12): both followers' floor test
};

// The shared pitch FFT: one window, one rfft, one magnitude spectrum per analysis step, read by both followers.
class PitchSpectrum {
public:
    void init();
    void set_curve(const float* bins1025) { s_.curve = bins1025; }
    void feed(const float* samples, size_t n);  // keeps the latest 2048 (BassWalk.step's / Melody.step's buffer)
    void step(const PitchScratch& scratch);     // the spectrum and rms_db of the current buffer
    const float* spectrum() const { return s_.spectrum; }
    float rms_db() const { return s_.rms_db; }
    const PitchSpectrumState& state() const { return s_; }

private:
    PitchSpectrumState s_;
    RealFft<kPitchWindow> fft_;
};


// ---- BassWalk -------------------------------------------------------------------------------------------------------

constexpr int kWalkMaxHold = 8;     // capacity of the held ring: frames_spanning(WALK_HOLD_S) at 10 Hz analysis and up
constexpr int kWalkMaxLevels = 8;   // ... and of the levels ring, frames_spanning(WALK_ATTACK_DIP_S) + 1
constexpr int kWalkMaxBand = 64;    // bins in WALK_LO_HZ .. WALK_HI_HZ (16 at 22.05 kHz / 2048; init clamps)

struct BassWalkState {
    int lo, hi;                     // the band's bins: searchsorted(WALK_LO_HZ) .. searchsorted(WALK_HI_HZ) + 1
    float bin_hz;
    int hold;                       // frames_spanning(WALK_HOLD_S, frame_s)
    int levels_cap;                 // frames_spanning(WALK_ATTACK_DIP_S, frame_s) + 1
    float held_pitch[kWalkMaxHold];  // the held (pitch, dB), oldest first
    float held_db[kWalkMaxHold];
    int n_held;
    float levels[kWalkMaxLevels];   // the band's dB, oldest first, this frame last
    int n_levels;
    float since_attack;             // +inf until the first attack
    float note_age;                 // +inf until the first note
    float note;                     // the last note, MIDI; NaN before the first
    float level, centre, weight;
    int steps;
    float pitch;                    // this frame's fundamental, MIDI, or NaN
    float walk;                     // the last step's output
};

class BassWalk {
public:
    void init(float rate, float frame_s);
    // One frame: returns the walk (semitones from its centre); weight() is the second output.
    float step(const PitchSpectrum& spec, float dt);
    float walk() const { return s_.walk; }
    float weight() const { return s_.weight; }
    float note() const { return s_.note; }
    float pitch() const { return s_.pitch; }
    int steps() const { return s_.steps; }
    const BassWalkState& state() const { return s_; }

private:
    bool find_pitch(const PitchSpectrum& spec, float dt, float& midi, float& db);
    BassWalkState s_;
};

// ---- Melody ---------------------------------------------------------------------------------------------------------

struct Lead {           // melody.Lead
    float sway = 0.0f;
    float note = 0.0f;
    float bend = 0.0f;
    float weight = 0.0f;
};

constexpr int kMelPartials = static_cast<int>(sizeof(melody::MEL_PARTIALS) / sizeof(melody::MEL_PARTIALS[0]));
constexpr int kMelKin = static_cast<int>(sizeof(melody::MEL_KIN) / sizeof(melody::MEL_KIN[0]));
// MEL_HI_HZ / MEL_LO_HZ is under 8 (three octaves), so the grid has at most 36 * MEL_GRID + 1 candidates (init checks).
constexpr int kMelMaxCandidates = 36 * melody::MEL_GRID + 1;
constexpr int kMelMaxRun = 16;      // capacity of the run / recent rings: frames_spanning(MEL_STEADY_S) at 100 Hz and up

struct MelodyState {
    int count;                          // candidates on the grid
    float cand_bins[kMelMaxCandidates];  // each candidate's fundamental, in bins of the 2048-point FFT
    int64_t mid[kMelMaxCandidates];     // each candidate's pitch, lo_midi + semis[j], as the Python's double: x 2^56
    uint32_t kin_edge[kMelMaxCandidates];  // bit 2r / 2r+1: candidate j -/+ (7 steps from MEL_KIN[r]) is kin (float64)
    float scores[kMelMaxCandidates];
    int64_t near_u, join_u, steady_u;   // MEL_NEAR, MEL_JOIN, MEL_STEADY as the Python's doubles, x 2^56
    int kin_steps;                      // MEL_KIN_SPAN in grid steps (the exact boundary handled by kin_edge)
    int hold, steady;                   // frames_spanning(MEL_HOLD_S), frames_spanning(MEL_STEADY_S)
    int last;                           // the line's pitch (a candidate), or -1 with no line
    int run[kMelMaxRun];                // a jump's frames so far
    int n_run;
    int recent[kMelMaxRun];             // the line's pitch, oldest first, this frame last
    int n_recent;
    float levels[kMelMaxRun];           // the pitch's score, dB, oldest first
    int n_levels;
    int pitch;                          // this frame's pitch (a candidate), or -1
    float rival;
    bool has_centre, has_rest, has_note_centre;
    float centre, rest, note_centre;
    // The candidate each of them still exactly is (it starts on a grid pitch and stays there while its every step is
    // exactly 0: no clear lead, no time led), or -1 once it has moved: _fold of two grid pitches is decided exactly.
    int centre_at, rest_at, note_centre_at;
    int64_t max_step_u;                 // MEL_MAX_STEP as the Python's double, x 2^56
    float since_note;
    float weight;
    int notes;
    Lead lead;
    bool exact_ok;                      // the integer model's preconditions held (test_pitch checks it; pitch.cpp static_asserts them of the constants)
};

// melody's _lo_midi, 69 + 12 log2(lo_hz / 440), as the exact float64 the Python computes, x 2^56 (Melody::init's, for
// its test). `ok` goes false (and 0 comes back) unless lo_hz is an integer in [110, 220); pitch.cpp static_asserts that
// of MEL_LO_HZ.
int64_t melody_lo_midi_u56(float lo_hz, bool& ok);

class Melody {
public:
    void init(float rate, float frame_s);
    Lead step(const PitchSpectrum& spec, float dt);
    const Lead& lead() const { return s_.lead; }
    float pitch() const;                // MIDI, or NaN
    float rival() const { return s_.rival; }
    int notes() const { return s_.notes; }
    float lo_midi() const;              // lo_midi as float (the exact value is mid[0])
    int64_t lo_midi_u56() const { return s_.mid[0]; }
    bool exact_ok() const { return s_.exact_ok; }
    const MelodyState& state() const { return s_; }

private:
    bool scores(const PitchSpectrum& spec);
    void parts_of(const float* spec, int j, float* parts) const;
    int choose(const float* spec);
    int octave(int at, int semitones) const;
    int64_t dist(int a, int b) const;
    static float fold(float apart);
    float mid_f(int j) const;
    void new_note(int start);
    float fold_exact(int a, int b) const;
    MelodyState s_;
};

}  // namespace prph
