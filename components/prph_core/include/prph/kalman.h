// prph::KalmanClock -- port of tempo.KalmanClock (with the _LoopClock it extends and its LockMeter) and tempo.GrooveMeter,
// as shipped (ESP32 plan task 17). The PC show's only beat clock (2026-11-03): TempoTracker always runs it with the groove.
//
// Seat: TempoTracker::init(&clock) and the tracker calls KalmanClock::step(in, out) every frame after its forget step,
// as the Python calls `self._clock.step(...)`; the GrooveMeter runs inside the same step right after the clock, on the
// same inputs, as TempoTracker.step runs `self._groove.step(self.bpm, loop, onset_strength, now)` after it. The tracker's
// phase/lock/nudge/sigma/trim come back through TempoClockOut; the clock's events and the groove places are read here.
//
// Use:  KalmanClock clock; clock.init(); TempoTracker tr; tr.init(&clock);  (the tracker's init does not reset the
// clock: reset both together, as the Python builds both in TempoTracker.__init__). Per frame tr.step(...), then
// tr.phase()/lock()/nudge()/sigma()/trim(), clock.n_groove()/groove() for Features.groove, clock.state().events.
//
// Measurement step: hybrid EPDA (tempo.KalmanClock since 2026-11-03): the onsets of one beat's window are weighed jointly
// against "none is the beat"; a window opened locked corrects at once on each onset, one opened unlocked is held and closed
// EPDA_CLOSE beats past its beat (clock_step). The window's beat number is rebased with theta.
//
// State: KalmanState, fixed size, no allocation; step() calls no allocator. LockMeter.sigma is not ported: KalmanClock's
// sigma is its own sqrt(p00) (no clock the show runs reads the meter's).
//
// Time: `now` and the onset times are OnsetDetector's (its Kahan-summed now()), used as given. dt = now - previous now is
// exact in float (Sterbenz: consecutive frame times are within a factor of two of each other after the first frame), and
// so is now - onset time; the Python's float64 differences of the same float32 inputs are exact too.
//
// The unwrapped model phase: the Python's `_theta` (and the shown phase following it) grows without bound, a beat at a time,
// in float64. A float would lose it (ulp 5e-4 beats after an hour at 120 BPM, increments of 0.08 lost entirely after about
// two weeks), so both are rebased by the same multiple of kKalmanRebase beats whenever the model phase leaves
// +-kKalmanRebaseAt. Everything the Python reads from them is invariant under that shift: the phase and the onset's error
// are taken mod 1, a beat's parity (round(theta) + parity) mod 2, the groove's place mod the bar (the bar meter's k: a
// rebase by 8 is a whole number of bars only at k = 2, 4, 8, so the groove and the bar meter place everything at
// (x - bar.base) mod k with `base` moved by every rebase, docs/BAR_ACCENT_PLAN.md 1.6), and the octave regrid's wrap of
// theta/2 mod 1; kKalmanRebase is a multiple of 2. The subtraction is exact (the result is smaller than the operands), so
// the rebase loses nothing; `position()`, `shown()` and this frame's onset_at (which the groove places after the clock's
// step) are the rebased values.
#pragma once

#include <cstdint>

#include "prph/tempo.h"
#include "prph_constants.h"

namespace prph {

constexpr int kGrooveNMax = tempo::BAR_K_MAX * tempo::GROOVE_BINS;          // 84 places allocated: the longest bar
constexpr int kGrooveN = tempo::BAR_K_DEFAULT * tempo::GROOVE_BINS;         // 48 places in the default bar (the unit dump's)
constexpr int kGrooveMaxPlaces = tempo::BAR_K_MAX + tempo::GROOVE_MAX;       // plain beats + peaks: Features' kMaxGroove
constexpr float kKalmanRebase = 2.0f * static_cast<float>(tempo::GROOVE_BEATS);   // beats: keeps parity (a multiple of 2)
constexpr float kKalmanRebaseAt = 2.0f * kKalmanRebase;                          // rebase once |theta| reaches this
constexpr int kEpdaMaxCands = 8;     // candidates one EPDA window holds (KalmanState)

// What moved the grid this frame, in order (Python _LoopClock.events). At most two a frame: one of start/up/down, then
// a slip (the slip is heard after the correction, once a frame).
enum class ClockEvent : uint8_t { kStart = 1, kUp = 2, kDown = 3, kSlip = 4 };
constexpr int kMaxClockEvents = 2;

// tempo.LockMeter: running, strength-weighted resultant of the onsets' phase errors (z1 on the beat, z2 on the grid).
struct LockMeterState {
    float z1r, z1i, z2r, z2i;
    float n, q;                       // sum of strengths, sum of squared strengths
};

// tempo.BarMeter's events this frame (docs/BAR_ACCENT_PLAN.md 1.3).
enum class BarEvent : uint8_t { kConfirm = 1, kRelease = 2, kSwitch = 3, kMove = 4 };
constexpr int kMaxBarEvents = 2;
constexpr int kBarKs = 6;                                 // tempo::BAR_KS entries
constexpr int kBarBins = (2 + 3 + 4 + 5 + 6 + 7) * tempo::BAR_BINS;   // sum(BAR_KS) * BAR_BINS = 324: one fold per k
constexpr float kBarBaseWrap = 420.0f;                    // lcm(BAR_KS): `base` is kept within one of it (BarState)

// tempo.BarMeter (docs/BAR_ACCENT_PLAN.md 1.3, 2 and the section 10 ledger): how many tracker beats make a bar and where
// the one is. The fold runs every frame, the decisions on the tracker's recompute tick (holds counted in ticks), the shown
// bar (k, origin) changes only while `sure` is 0. `base` is the rebase's frame (1.6): the fold, the origin and the target
// are relative to it, so a rebase of theta moves `base` alone. It is kept within one kBarBaseWrap (lcm of BAR_KS, 420
// beats) of 0 by whole multiples of it: everything is read mod a k that divides it, so nothing read out changes and the
// float subtraction (at - base) stays as fine on the device after an hour as in the first minute.
struct BarState {
    float h[kBarBins];                // the strikes folded on every k of BAR_KS, k * BAR_BINS bins each, in BAR_KS order
    float r[kBarKs];                  // R_k as of the last tick (BarMeter.score: the peak over the runner-up, chance units)
    float peak[kBarKs];               // ... and the largest excess alone, in the same units (releases the bar, sets sure)
    float mass;                       // the strength remembered (decayed alike for every k)
    float q;                          // ... and its squares (decayed by the square of the same factor)
    float base;                       // beats subtracted from the clock's grid by the rebase: the fold is of (at - base)
    bool confirmed;
    int target_k;                     // the bar decided: the shown one changes to (target_k, target) once `sure` is 0
    float target;
    float sure_target;
    int cand, hold;                   // the k a confirm or a switch is held toward (0: none), for `hold` ticks
    int release;                      // ticks the confirmed k's peak has been under BAR_RELEASE
    int move;                         // ticks another place has beaten the held downbeat
    float t0;                         // when the fold (re)started, tracker seconds (rebase_time shifts it)
    float bpm_last;                   // BarMeter._bpm: the BPM of the last frame with a tempo (the non-octave jump test)
    float catch_;                     // the phase leans on the model's beat count after a slip, fading (the groove's rule)
    float sure;                       // bar_sure: moves toward sure_target at the rise/fall rates, lands on 0 exactly
    int k;                            // the shown bar: BAR_K_DEFAULT while idle (the groove's period)
    float origin;                     // the shown downbeat, beats on (the clock's grid - base) in [0, k)
    float phase;                      // ((u - base - origin) mod k) / k, 0 while the tempo is unknown
    int n_events;
    BarEvent events[kMaxBarEvents];
};
struct KalmanState {
    // _LoopClock outputs
    float phase, lock, phase_sure, sigma, trim, nudge, err;   // phase_sure: lock without the meter (sigma alone)
    int n_events;
    ClockEvent events[kMaxClockEvents];
    bool has_onset_at;                // Python onset_at is not None
    float onset_at;                   // where this frame's onset landed on the model's grid (beats, unwrapped, rebased)
    bool down_odd;                    // on "down": the old odd beats became the beats

    // _LoopClock model
    float theta, shown;               // model phase and shown phase, cycles, unwrapped (rebased, see above)
    bool has_now;                     // Python _now is not None
    float now;
    float bpm;                        // the tracker's BPM last frame (0: not running)
    bool running;
    LockMeterState meter;
    float on, half, even, odd;        // raw strength near the beat / half-beat, near the even / odd beats
    int par;                          // parity offset of the even beats

    // KalmanClock
    float r;                          // rate offset, cycles/s
    float p00, p01, p11;              // covariance
    float acc, rej;                   // accepted / rejected onset weight, fading

    // KalmanClock's EPDA window (Python _win_n is not None, _win_r, _win_p, _win_moved, _defer, _cands): the beat the open
    // window is around (rebased with theta), its prior propagated beside the state, how far the model has moved off that
    // prior, whether it waits for its close, and its candidates (at on the prior grid, capped strength, raw strength).
    // Python's list has no bound; past kEpdaMaxCands (more onsets in one beat's window than thirty-second notes give) a
    // candidate is booked as gated out.
    bool has_win;
    int win_n;
    float win_r, win_p00, win_p01, win_p11, win_moved;
    bool defer;
    int n_cands;
    float cand_at[kEpdaMaxCands], cand_s[kEpdaMaxCands], cand_raw[kEpdaMaxCands];

    // _LoopClock.rate: the model's beats a second this frame (0 stopped); the bar meter places the strikes with it
    float rate;

    // GrooveMeter: the first bar.k * GROOVE_BINS places are the bar (kGrooveNMax allocated)
    float gh[kGrooveNMax];            // remembered strength at each place in the bar
    float ghit[kGrooveNMax];          // when each place last had strength added (-inf: never)
    bool g_has_now;
    float g_now;
    float g_catch;                    // 1 right after the grid moved: the groove leans on the model phase, fading
    int g_k;                          // GrooveMeter.k: the bar the pattern is learned over (the bar meter's k, taken each step)
    int n_places;                     // GrooveMeter.places: (beats into the bar, weight)
    float place_at[kGrooveMaxPlaces];
    float place_w[kGrooveMaxPlaces];
    int n_groove;                     // TempoTracker.groove: (bpm, beats since that place came round, weight), w > 0 only
    float groove[kGrooveMaxPlaces][3];

    // _places scratch (fixed, reused)
    float g_read[kGrooveNMax];        // each place as it stood when last hit
    int g_peaks[kGrooveNMax];
    float g_mass[kGrooveNMax];

    // BarMeter
    BarState bar;

    // tempo.LandingMeter (TempoTracker._landing in the Python; here beside the bar meter, which places the same strikes):
    // the open beat `land_next` (rebased with theta) and the one after it, the four quarters of each marked when a strike
    // of LAND_STRENGTH met them; the score, the controls' running rate (land_c < 0: no beat judged yet) and `sure`.
    float land_sure, land_score, land_c;
    float land_bpm;                   // LandingMeter._bpm: the BPM of the last frame with a tempo (the jump test)
    bool land_open;                   // Python LandingMeter.next is not None
    int land_next;
    bool land_slot[2][4];
};

class KalmanClock final : public TempoClock {
public:
    // Resets to the state a fresh tempo.KalmanClock + GrooveMeter have.
    void init();

    // One frame: _LoopClock.step(bpm, now, onset_strength, onset_time, last_onset) then GrooveMeter.step(bpm, clock,
    // onset_strength, now). Writes the tracker's phase, lock, phase_sure, nudge, sigma, trim.
    void step(const TempoClockIn& in, TempoClockOut& out) override;

    // tempo.BarMeter.step, after the events (TempoTracker::bar_step forwards): this frame's strikes as (age_s, strength) rows,
    // placed on the model grid here (at = theta - age_s * rate, the Python Listener's formula with this clock's position and
    // rate); `tick` is the tracker's recompute flag. Sets bar_phase() / bar_beats() / bar_sure().
    void bar_step(const float* age_s, const float* strength, int n, float bpm, float now, float dt, bool tick) override;
    float bar_phase() const override { return s_.bar.phase; }
    float bar_beats() const override { return s_.bpm > 0.0f ? static_cast<float>(s_.bar.k) : 0.0f; }
    float bar_sure() const override { return s_.bpm > 0.0f ? s_.bar.sure : 0.0f; }
    float landing() const override { return s_.land_sure; }

    // Move every time the clock and the groove hold back by `s` seconds, with TempoTracker::rebase (Core's clock rebase).
    void rebase_time(float s);

    const KalmanState& state() const { return s_; }
    float position() const { return s_.theta; }     // rebased: equal to the Python's mod kKalmanRebase
    float shown() const { return s_.shown; }
    int n_groove() const { return s_.n_groove; }
    const float (*groove() const)[3] { return s_.groove; }

    // LockMeter.value (the lock concentration) of the current meter.
    float meter_value() const;

private:
    void clock_step(const TempoClockIn& in);
    void groove_step(const TempoClockIn& in);
    bool regrid(float ratio);
    void hear_accent(float at, float err, float strength);
    void reset();
    void reset_rate();
    void advance(float dt);
    float correct(float at, float strength, float raw);
    void drop_window();
    struct Joint {
        float d0, r, p00, p01, p11;
        float beta[kEpdaMaxCands];
    };
    Joint joint(float r0, float p00, float p01, float p11, int n) const;
    void book(float strength, bool gated_out, float beta);
    float close();
    void update_outputs();
    void groove_places(float bar_s, float now);
    void rebase();
    void bar_reset(float now);
    void bar_score(int j, const float* e);
    float bar_concentration(int k) const;
    float bar_peak_of(int k) const;
    bool bar_eligible(int k, float now, float bpm) const;
    int bar_choice(float now, float bpm) const;
    void bar_event(BarEvent e);
    void bar_decide(float now, float bpm);
    void land_reset();
    void land_step(const float* age_s, const float* strength, int n, float bpm);

    KalmanState s_;
};

}  // namespace prph
