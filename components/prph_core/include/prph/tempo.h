// prph::TempoTracker -- port of tempo.TempoTracker as shipped (ESP32 plan task 16): BPM from the spacing of the onsets of
// the last WINDOW_S, recomputed every RECOMPUTE_S from a histogram of the onset pairs (never materialised: each pair goes
// straight into the 152 bins), the comb, the prior, the octave rules, the articulation test, the holds and jumps, the fold
// and the unknown. State lives in TempoState (own struct, fixed size, no allocation).
//
// Not here: the beat clock. TempoTracker::step calls a TempoClock (below) after the tempo is settled, with the same
// arguments the Python passes `self._clock.step(...)`; task 17 supplies KalmanClock (+ GrooveMeter, which needs the same
// inputs and runs right after the clock in the Python) behind that interface. Without a clock the outputs keep the
// Python TempoTracker's defaults (phase 0, lock 1, nudge/sigma/trim 0). The Kalman clock is the Python's only clock
// (2026-11-03). Not ported: the optional second sources (PulseMeter, ChordFlux: TEMPO_PULSE/TEMPO_CHORDS are off and the
// profile never turns them on).
//
// Time: the tracker has no clock of its own. `now` and the onset times are OnsetDetector's (its Kahan-summed now(), and
// last_time() for an onset), stored as given. Every comparison of two times against a span (WINDOW_S, RECOMPUTE_S,
// UNKNOWN_AFTER_S, the holds, PRIOR_AFTER_S, PRIOR_SPARSE_SPAN_S, the LAG_MIN_S..LAG_MAX_S pair range), every histogram
// bin and every tolerance test of a lag against a period on the 10 ms grid (_multiples on the comb's pick, the octave
// rule's masses) is evaluated EXACTLY: each time is turned into an integer count of 2^-30 s (exact for any float time
// over 8 ms) and the decimal constants into integer units of 1/5000 s, so a frame-edge tie is decided by the values
// themselves, never by how a float subtraction rounded. This is what the Python computes on the same float32 inputs
// (its float64 is exact on them), except on an exact decimal tie (a lag of exactly 0.5 s against a period of 0.48 s):
// there the Python's answer depends on how float64 rounds 0.48, and the port counts the tie as inside the tolerance
// (`<=`). The precision left is the float's own: 1 us at 16 s, 6e-5 s at 10 minutes, 2.4e-4 s at an hour (task 19 owns
// any rebasing of OnsetDetector's clock; the tracker would follow it). Comparisons against the tracker's own refined
// period (a float where the Python holds a float64) stay in float.
#pragma once

#include <cstdint>

#include "prph/events.h"

namespace prph {

constexpr int kTempoOnsetCap = 64;    // onsets of the last WINDOW_S: <= 55 at MIN_IOI_S 0.15 s; power of two
constexpr int kTempoHistBins = 152;   // int(LAG_MAX_S / HIST_BIN_S) + 2 (checked against the constants in tempo.cpp)

// What the Python hands its clock each frame: clock.step(bpm, now, onset_strength, onset_time, last_onset).
struct TempoClockIn {
    float bpm;                        // the settled tempo of this frame (0: unknown)
    float now;
    float onset_strength;             // > 0 on a frame that reports an onset
    bool has_onset_time;              // false where the Python passes None
    float onset_time;
    float last_onset;                 // the latest onset's time (-inf before the first)
};

// What the tracker copies back from a loop clock (TempoTracker.phase, .lock, .phase_sure, .nudge, .sigma, .trim).
struct TempoClockOut {
    float phase = 0.0f;
    float lock = 1.0f;
    float phase_sure = 1.0f;          // the clock's own phase confidence (its sigma alone); bar_step scales it by landing()
    float nudge = 0.0f;
    float sigma = 0.0f;
    float trim = 0.0f;
};

// The beat clock's seat (task 17: KalmanClock, with GrooveMeter run inside the same step). Non-owning; no allocation.
class TempoClock {
public:
    virtual void step(const TempoClockIn& in, TempoClockOut& out) = 0;

    // tempo.BarMeter (docs/BAR_ACCENT_PLAN.md 1.3), run after the events: this frame's strikes as (age_s, strength) rows
    // (the clock places them on its own grid: at = position - age_s * rate), the tracker's recompute flag as `tick`. A
    // clock without a bar meter leaves the outputs at the Python's unknown-tempo values (0, 0, 0).
    virtual void bar_step(const float* age_s, const float* strength, int n, float bpm, float now, float dt, bool tick) {
        (void)age_s; (void)strength; (void)n; (void)bpm; (void)now; (void)dt; (void)tick;
    }
    virtual float bar_phase() const { return 0.0f; }
    virtual float bar_beats() const { return 0.0f; }
    virtual float bar_sure() const { return 0.0f; }
    // tempo.LandingMeter.sure, stepped in bar_step on the same strikes: TempoTracker.phase_sure is the clock's own times it.
    virtual float landing() const { return 1.0f; }

protected:
    ~TempoClock() = default;
};

// What the latest _recompute decided (diagnostics for parity; the Python has no such field).
enum class TempoDecision : uint8_t {
    kNone = 0,        // no recompute this frame
    kDecay,           // too few onsets (or no pair in range): confidence decayed
    kTake,            // first reading out of unknown
    kNear,            // within JUMP_NEAR of the reading: eased toward it
    kStands,          // a rival that is not an octave and explains no more pairs: dropped, the reading stands
    kUnsupported,     // a rival without JUMP_MIN_SUPPORT onsets behind it: the reading stands
    kHolding,         // a rival waiting out its hold
    kJump,            // the rival held long enough: taken
};

struct TempoState {
    // onsets of the last WINDOW_S (Python's _onsets and _rises, appended and trimmed together), ring
    float on_t[kTempoOnsetCap];
    float on_s[kTempoOnsetCap];
    float on_r[kTempoOnsetCap];       // rise dB (NaN: not measured)
    int on_head, on_n;

    float bpm, confidence;
    float lag;                        // the period behind bpm, before folding (Python _lag)
    float rival, rival_since;         // a jump waiting to be confirmed, and since when
    float now;
    bool low_set;                     // Python _low_since is not None
    float low_since;
    float known_since;                // when the current reading was first taken out of unknown
    bool sparse;                      // every other beat of the reading goes unheard
    float next_from;                  // the last recompute's now (Python _next = next_from + RECOMPUTE_S; 0 at start)
    float last_onset;

    TempoClockOut clock;              // phase, lock, phase_sure, nudge, sigma, trim as the clock left them

    // diagnostics
    bool recomputed;                  // a recompute ran this frame
    TempoDecision decision;           // what it decided
    int exact_ties;                   // grid comparisons that landed exactly on a tolerance edge in that recompute

    // _recompute scratch (fixed, reused)
    int64_t ticks[kTempoOnsetCap];    // onset times in 2^-30 s
    float ts[kTempoOnsetCap];         // onset times, strengths, oldest first
    float ss[kTempoOnsetCap];
    float hist[kTempoHistBins];       // the pair histogram, smoothed in place
};

class TempoTracker {
public:
    // Resets the state; `clock` (may be null) is stepped every frame after the tempo is settled.
    void init(TempoClock* clock = nullptr);

    // One analysis frame: TempoTracker.step(onset_strength, now, onset_time, rise_db) as Listener calls it (strength > 0
    // only on the frame OnsetDetector reports an onset; onset_time its last_time() and rise_db its rise() then).
    void step(float onset_strength, float now, bool has_onset_time, float onset_time, float rise_db);

    // TempoTracker.bar_step (docs/BAR_ACCENT_PLAN.md 1.3), after Events::step: the hop's strikes (ring_s == 0) go to the
    // clock's bar meter and landing meter as (age_s, strength) rows with this frame's recompute flag, and phase_sure() is
    // the clock's own times the landing meter's (TempoClock::landing). `now` is the onset clock's.
    void bar_step(const Events& ev, float now, float dt);
    // ... the same from the strikes as (age_s, strength) rows (what the Events overload builds; test_bar drives this one).
    void bar_step(const float* age_s, const float* strength, int n, float now, float dt);
    float bar_phase() const { return s_.bpm > 0.0f && clock_ != nullptr ? clock_->bar_phase() : 0.0f; }
    float bar_beats() const { return s_.bpm > 0.0f && clock_ != nullptr ? clock_->bar_beats() : 0.0f; }
    float bar_sure() const { return s_.bpm > 0.0f && clock_ != nullptr ? clock_->bar_sure() : 0.0f; }

    // Move every time the tracker holds back by `s` seconds, with OnsetDetector::rebase (Core's clock rebase). The
    // clock (KalmanClock::rebase_time) moves with it; the tracker does not forward the call.
    void rebase(float s);

    float bpm() const { return s_.bpm; }
    float confidence() const { return s_.confidence; }
    float phase() const { return s_.clock.phase; }
    float lock() const { return s_.clock.lock; }
    float phase_sure() const { return s_.clock.phase_sure; }   // the spark's: the clock's own x landing(), once bar_step ran
    float nudge() const { return s_.clock.nudge; }
    float sigma() const { return s_.clock.sigma; }
    float trim() const { return s_.clock.trim; }
    const TempoState& state() const { return s_; }

private:
    struct Pick {
        float found;
        float mass;
    };
    void recompute();
    void forget_if_unsure();
    bool beats_missing() const;
    bool soft_notes_articulated() const;
    Pick pick_lag(float span, float around, float sigma, bool articulated);
    int beat_not_eighth(int g, float span, bool articulated);
    Pick multiples_grid(int g);
    float multiples_mass(float period) const;
    int supporters(float period) const;

    TempoState s_;
    TempoClock* clock_ = nullptr;
};

}  // namespace prph
