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
// are taken mod 1, a beat's parity (round(theta) + parity) mod 2, the groove's place mod GROOVE_BEATS, and the octave
// regrid's wrap of theta/2 mod 1; kKalmanRebase is a multiple of 2 and of GROOVE_BEATS. The subtraction is exact (the
// result is smaller than the operands), so the rebase loses nothing; `position()` and `shown()` are the rebased values.
#pragma once

#include <cstdint>

#include "prph/tempo.h"
#include "prph_constants.h"

namespace prph {

constexpr int kGrooveN = tempo::GROOVE_BEATS * tempo::GROOVE_BINS;          // 48 places in the bar
constexpr int kGrooveMaxPlaces = tempo::GROOVE_BEATS + tempo::GROOVE_MAX;    // plain beats + peaks: Features' kMaxGroove
constexpr float kKalmanRebase = 2.0f * static_cast<float>(tempo::GROOVE_BEATS);   // beats: keeps parity and the bar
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

    // GrooveMeter
    float gh[kGrooveN];               // remembered strength at each place in the bar
    float ghit[kGrooveN];             // when each place last had strength added (-inf: never)
    bool g_has_now;
    float g_now;
    float g_catch;                    // 1 right after the grid moved: the groove leans on the model phase, fading
    int n_places;                     // GrooveMeter.places: (beats into the bar, weight)
    float place_at[kGrooveMaxPlaces];
    float place_w[kGrooveMaxPlaces];
    int n_groove;                     // TempoTracker.groove: (bpm, beats since that place came round, weight), w > 0 only
    float groove[kGrooveMaxPlaces][3];

    // _places scratch (fixed, reused)
    float g_read[kGrooveN];           // each place as it stood when last hit
    int g_peaks[kGrooveN];
    float g_mass[kGrooveN];
};

class KalmanClock final : public TempoClock {
public:
    // Resets to the state a fresh tempo.KalmanClock + GrooveMeter have.
    void init();

    // One frame: _LoopClock.step(bpm, now, onset_strength, onset_time, last_onset) then GrooveMeter.step(bpm, clock,
    // onset_strength, now). Writes the tracker's phase, lock, phase_sure, nudge, sigma, trim.
    void step(const TempoClockIn& in, TempoClockOut& out) override;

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

    KalmanState s_;
};

}  // namespace prph
