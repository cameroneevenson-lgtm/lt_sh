// prph::KalmanClock -- see kalman.h. Reproduces tempo._LoopClock.step with KalmanClock's hooks (_reset, _reset_rate,
// _offset, _advance, _correct, _slip, _update_outputs) and its step (the held EPDA window's close), its EPDA association
// (_joint, _book, _close, _gate), LockMeter, and GrooveMeter.step / _add / _places, in the Python's order.
#include "prph/kalman.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace prph {

namespace {

using namespace prph::tempo;

constexpr float kNegInf = -std::numeric_limits<float>::infinity();

// Inline literals of tempo.py (not module constants, so not in prph_constants.h):
constexpr float kSecondsPerMinute = 60.0f;   // centre = bpm / 60.0; bar_s = GROOVE_BEATS * 60.0 / bpm
constexpr float kHalf = 0.5f;                // _wrap's floor(x + 0.5); the half-beat 0.5 - CLOCK_WINDOW; the slip's += 0.5
constexpr float kNoBackward = 0.9f;          // the shown phase never steps back more than 0.9 * rate * dt
constexpr float kTiny = 1e-9f;               // LockMeter: n > 1e-9, q > 1e-9
constexpr float kChance = 0.886f;            // LockMeter.value: bias = min(0.95, 0.886 / sqrt(max(neff, 1)))
constexpr float kBiasMax = 0.95f;
constexpr float kP11Start = 0.01f;           // KalmanClock: _p = [KF_P0, 0.0, 0.01]
constexpr float kCatchOff = 1e-3f;           // GrooveMeter: _catch = 0 if _catch < 1e-3
constexpr float kTwoPi = 6.28318530717958647692f;   // 2 math.pi
constexpr float kSqrt2Pi = 2.5066283f;               // tempo._SQRT_2PI
constexpr float kQFloor = 1e-9f;                     // KalmanClock._joint: max(q00, 1e-9), max(q11, 1e-9)
// EPDA_DEFER_SIGMA ** 2, squared in double and rounded once (the Python's float64 square; the same float as 0.0256f)
constexpr float kDeferP = static_cast<float>(static_cast<double>(EPDA_DEFER_SIGMA) * static_cast<double>(EPDA_DEFER_SIGMA));
// The no-beat hypothesis' weight, EPDA_CLUTTER * (1 - EPDA_PD * EPDA_PG): constant
constexpr float kEpdaW0 = EPDA_CLUTTER * (1.0f - EPDA_PD * EPDA_PG);
// A held window closes once the model is EPDA_CLOSE beats past its beat: a sum of the frames' steps against an edge that an
// exact onset grid (a synthetic train whose step divides 0.3) puts on a frame, where the float64 reference decides by its
// own ulps of the float32 frame times (0.3 less 7e-8 on syn_sparse_opening at 25 Hz, plus 3.3e-7 on clk_shift at 50) and a
// float32 tracker, whose BPM is an ulp or so off the Python's, cannot follow it. The parity references close kCloseEdge
// later (esp_profile.F32_CLOSE_EDGE under f32_time_edges, as the effects' time edges): on an exact grid both then give the
// exact answer (on the edge is not past it); 1e-4 beats is 0.05 ms at 120 BPM.
constexpr float kCloseEdge = 1e-4f;

// Python's float `x % m` (m > 0): the result takes the divisor's sign.
inline float pymod(float x, float m) {
    float r = std::fmod(x, m);
    if (r != 0.0f && r < 0.0f) r += m;
    return r;
}
inline int pymod_int(int x, int m) {
    const int r = x % m;
    return r < 0 ? r + m : r;
}

// _wrap: -0.5 .. 0.5
inline float wrap(float x) { return x - std::floor(x + kHalf); }

// Python round(): half to even (nearbyint under the default rounding mode).
inline int py_round(float x) { return static_cast<int>(std::nearbyint(x)); }

inline float clampf(float x, float lo, float hi) { return std::fmin(hi, std::fmax(lo, x)); }

// tempo._noise: the measurement variance (beats^2) of an onset of this capped strength.
inline float noise(float strength) {
    const float sd = KF_SIGMA_BEATS / std::fmax(strength, KF_STRENGTH_MIN);
    return sd * sd;
}

// tempo._propagated: a covariance carried dt forward (k = the rate offset's relaxation over dt).
inline void propagate(float& p00, float& p01, float& p11, float dt, float k) {
    p11 *= k * k;
    p01 *= k;
    p00 = p00 + 2.0f * dt * p01 + dt * dt * p11 + KF_Q_PHASE * dt + KF_Q_RATE * (dt * dt * dt) / 3.0f;
    p01 = p01 + dt * p11 + KF_Q_RATE * dt * dt / 2.0f;
    p11 = p11 + KF_Q_RATE * dt;
}

// -- LockMeter
void meter_decay(LockMeterState& m, float dt) {
    const float k = std::exp(-dt / LOCK_TAU_S);
    m.z1r *= k;
    m.z1i *= k;
    m.z2r *= k;
    m.z2i *= k;
    m.n *= k;
    m.q *= k;
}

void meter_add(LockMeterState& m, float err, float strength) {
    const float a = kTwoPi * err;
    m.z1r += strength * std::cos(a);
    m.z1i += strength * std::sin(a);
    m.z2r += strength * std::cos(2.0f * a);
    m.z2i += strength * std::sin(2.0f * a);
    m.n += strength;
    m.q += strength * strength;
}

inline float meter_n_eff(const LockMeterState& m) { return m.q > kTiny ? m.n * m.n / m.q : 0.0f; }
inline float meter_beat_r(const LockMeterState& m) { return m.n > kTiny ? m.z1r / m.n : 0.0f; }

float meter_value_of(const LockMeterState& m) {
    if (m.n <= kTiny) return 0.0f;
    const float neff = meter_n_eff(m);
    float r = std::fmax(std::fmax(0.0f, meter_beat_r(m)), LOCK_GRID_W * std::hypot(m.z2r, m.z2i) / m.n);
    const float bias = std::fmin(kBiasMax, kChance / std::sqrt(std::fmax(neff, 1.0f)));
    r = std::fmax(0.0f, (r - bias) / (1.0f - bias));
    const float x = std::fmin(1.0f, std::fmax(0.0f, (r - LOCK_LO) / (LOCK_HI - LOCK_LO)));
    return x * x * (3.0f - 2.0f * x) * std::fmin(1.0f, neff / LOCK_N_FULL);
}

}  // namespace

float KalmanClock::meter_value() const { return meter_value_of(s_.meter); }

void KalmanClock::init() {
    s_ = KalmanState{};
    s_.sigma = CLOCK_SIGMA_UNKNOWN;
    s_.p00 = KF_P0;
    s_.p11 = kP11Start;
    for (int i = 0; i < kGrooveN; ++i) s_.ghit[i] = kNegInf;
}

void KalmanClock::step(const TempoClockIn& in, TempoClockOut& out) {
    clock_step(in);
    groove_step(in);
    out.phase = s_.phase;
    out.lock = s_.lock;
    out.phase_sure = s_.phase_sure;
    out.nudge = s_.nudge;
    out.sigma = s_.sigma;
    out.trim = s_.trim;
}

// -- KalmanClock hooks

void KalmanClock::drop_window() {
    KalmanState& s = s_;
    s.has_win = false;
    s.win_n = 0;
    s.win_r = s.win_p00 = s.win_p01 = s.win_p11 = s.win_moved = 0.0f;
    s.n_cands = 0;
    s.defer = false;
}

void KalmanClock::reset() {
    s_.r = 0.0f;
    s_.p00 = KF_P0;
    s_.p01 = 0.0f;
    s_.p11 = kP11Start;
    s_.acc = 0.0f;
    s_.rej = 0.0f;
    drop_window();
}

void KalmanClock::reset_rate() {   // the phase variance stays
    s_.r = 0.0f;
    s_.p01 = 0.0f;
    s_.p11 = kP11Start;
    drop_window();
}

void KalmanClock::advance(float dt) {
    KalmanState& s = s_;
    if (dt <= 0.0f) return;
    const float k = std::exp(-dt / KF_RATE_TAU_S);
    if (s.has_win) {   // the window's prior is carried beside the state
        s.win_moved += (s.r - s.win_r) * dt;
        s.win_r *= k;
        propagate(s.win_p00, s.win_p01, s.win_p11, dt, k);
    }
    s.r *= k;
    propagate(s.p00, s.p01, s.p11, dt, k);
    const float d = std::exp(-dt / KF_REJECT_TAU_S);
    s.acc *= d;
    s.rej *= d;
}

// _joint: the window's candidates associated jointly from the prior (r0, p) around beat n: the phase correction, the rate
// offset, the covariance (the moment-matched mixture) and each candidate's probability of being the beat. The sums run in
// the Python's order (each from 0, candidates in arrival order).
KalmanClock::Joint KalmanClock::joint(float r0, float p00, float p01, float p11, int n) const {
    const KalmanState& s = s_;
    Joint j{};
    float a[kEpdaMaxCands], b[kEpdaMaxCands], q0[kEpdaMaxCands], q1[kEpdaMaxCands], q2[kEpdaMaxCands];
    const float fn = static_cast<float>(n);
    float wsum = 0.0f;
    for (int i = 0; i < s.n_cands; ++i) {
        const float y = fn - s.cand_at[i];
        const float sv = p00 + noise(s.cand_s[i]);
        const float w = EPDA_PD * std::exp(-0.5f * y * y / sv) / (kSqrt2Pi * std::sqrt(sv))
                        * std::exp(EPDA_KAPPA * (s.cand_raw[i] - EPDA_S_MID));
        j.beta[i] = w;
        wsum += w;
        const float k0 = p00 / sv, k1 = p01 / sv;
        a[i] = k0 * y;
        b[i] = k1 * y;
        q0[i] = p00 - k0 * p00;
        q1[i] = p01 - k0 * p01;
        q2[i] = p11 - k1 * p01;
    }
    const float tot = kEpdaW0 + wsum;
    const float b0 = kEpdaW0 / tot;
    for (int i = 0; i < s.n_cands; ++i) j.beta[i] = j.beta[i] / tot;
    float d0 = 0.0f, d1 = 0.0f, m00 = 0.0f, m01 = 0.0f, m11 = 0.0f;
    for (int i = 0; i < s.n_cands; ++i) {
        d0 += j.beta[i] * a[i];
        d1 += j.beta[i] * b[i];
        m00 += j.beta[i] * (q0[i] + a[i] * a[i]);
        m01 += j.beta[i] * (q1[i] + a[i] * b[i]);
        m11 += j.beta[i] * (q2[i] + b[i] * b[i]);
    }
    const float q00 = b0 * p00 + m00 - d0 * d0;
    const float q01 = b0 * p01 + m01 - d0 * d1;
    const float q11 = b0 * p11 + m11 - d1 * d1;
    const float cap = CLOCK_TRIM_MAX * s.bpm / kSecondsPerMinute;
    j.d0 = d0;
    j.r = std::fmin(cap, std::fmax(-cap, r0 + d1));
    j.p00 = std::fmax(q00, kQFloor);
    j.p01 = q01;
    j.p11 = std::fmax(q11, kQFloor);
    return j;
}

// _book: the reopen rule on soft weights: an onset counts as accepted by its association probability (gated out: none).
void KalmanClock::book(float strength, bool gated_out, float beta) {
    KalmanState& s = s_;
    if (gated_out) {
        s.rej += strength;
    } else {
        s.acc += strength * beta;
        s.rej += strength * (1.0f - beta);
    }
    if (s.rej > KF_REJECT_MARGIN * s.acc + KF_REJECT_MARGIN) {
        s.p00 = std::fmax(s.p00, KF_REOPEN_P);
        s.p01 = 0.0f;
        s.rej = 0.0f;
        drop_window();
    }
}

// _close: a held window's correction, its onsets weighed together from the state now; the window is dropped.
float KalmanClock::close() {
    KalmanState& s = s_;
    if (!s.has_win || s.n_cands == 0) {
        drop_window();
        return 0.0f;
    }
    const Joint j = joint(s.r, s.p00, s.p01, s.p11, s.win_n);
    const int nc = s.n_cands;
    float cs[kEpdaMaxCands];
    for (int i = 0; i < nc; ++i) cs[i] = s.cand_s[i];
    drop_window();
    s.r = j.r;
    s.p00 = j.p00;
    s.p01 = j.p01;
    s.p11 = j.p11;
    for (int i = 0; i < nc; ++i) book(cs[i], false, j.beta[i]);
    return j.d0;
}

// _correct: the onset at `at` (onset_at, beats on the model's grid) joins the window of the beat nearest it on the window's
// prior grid (a new window when that is another beat; a held one is closed first) and is a candidate when its innovation
// passes EPDA_GATE (_gate); a window that does not wait re-associates all its candidates from its prior at once, replacing
// its earlier correction. Returns the phase correction (beats).
float KalmanClock::correct(float at, float strength, float raw) {
    KalmanState& s = s_;
    float moved = 0.0f;
    float at_prior = at - s.win_moved;
    if (!s.has_win || py_round(at_prior) != s.win_n) {
        if (s.defer && s.has_win) {   // a held window still open: an onset of the next beat closes it
            moved = close();
            at += moved;
        }
        s.has_win = true;
        s.win_n = py_round(at);
        s.win_r = s.r;
        s.win_p00 = s.p00;
        s.win_p01 = s.p01;
        s.win_p11 = s.p11;
        s.win_moved = 0.0f;
        s.n_cands = 0;
        s.defer = s.win_p00 >= kDeferP;
        at_prior = at;
    }
    const int n = s.win_n;
    const float y = static_cast<float>(n) - at_prior;
    if (y * y / (s.win_p00 + noise(strength)) > EPDA_GATE || s.n_cands == kEpdaMaxCands) {
        book(strength, true, 0.0f);
        return moved;
    }
    s.cand_at[s.n_cands] = at_prior;
    s.cand_s[s.n_cands] = strength;
    s.cand_raw[s.n_cands] = raw;
    ++s.n_cands;
    if (s.defer) return moved;
    const Joint j = joint(s.win_r, s.win_p00, s.win_p01, s.win_p11, n);   // the whole window from its prior
    const float delta = j.d0 - s.win_moved;
    s.win_moved = j.d0;
    s.r = j.r;
    s.p00 = j.p00;
    s.p01 = j.p01;
    s.p11 = j.p11;
    book(strength, false, j.beta[s.n_cands - 1]);
    return moved + delta;
}

void KalmanClock::update_outputs() {
    KalmanState& s = s_;
    const float sig = std::sqrt(std::fmax(s.p00, 0.0f));
    const float cov = clampf((KF_SIGMA_OPEN - sig) / (KF_SIGMA_OPEN - KF_SIGMA_LOCKED), 0.0f, 1.0f);
    s.phase_sure = cov * cov * (3.0f - 2.0f * cov);
    s.lock = s.phase_sure * meter_value_of(s.meter);
    s.sigma = sig;
}

// -- _LoopClock

void KalmanClock::hear_accent(float at, float err, float strength) {
    KalmanState& s = s_;
    const float e = std::fabs(err);
    if (e <= CLOCK_WINDOW) {
        s.on += strength;
        if (pymod_int(py_round(at) + s.par, 2)) {
            s.odd += strength;
        } else {
            s.even += strength;
        }
    } else if (e >= kHalf - CLOCK_WINDOW) {
        s.half += strength;
    }
    const bool off_beats = meter_n_eff(s.meter) >= LOCK_SLIP_N && meter_beat_r(s.meter) < -LOCK_SLIP_R;
    if (off_beats || (s.half >= CLOCK_FLIP_MIN && s.half > CLOCK_FLIP * s.on)) {
        s.theta += kHalf;                       // _slip (KalmanClock's drops the window)
        drop_window();
        s.meter.z1r = -s.meter.z1r;             // LockMeter.slip
        s.meter.z1i = -s.meter.z1i;
        std::swap(s.on, s.half);
        s.even = s.odd = 0.0f;
        if (s.n_events < kMaxClockEvents) s.events[s.n_events++] = ClockEvent::kSlip;
    }
}

bool KalmanClock::regrid(float ratio) {
    KalmanState& s = s_;
    if (std::fabs(ratio / 2.0f - 1.0f) < JUMP_NEAR) {          // twice as fast
        s.par = pymod_int(py_round(s.theta), 2);
        s.theta += wrap(s.theta);
        s.even = s.on;
        s.odd = s.half;
        s.on = s.on + s.half;
        s.half = 0.0f;
        if (s.n_events < kMaxClockEvents) s.events[s.n_events++] = ClockEvent::kUp;
        return true;
    }
    if (std::fabs(ratio * 2.0f - 1.0f) < JUMP_NEAR) {          // half as fast
        s.down_odd = s.odd > s.even;
        const int kept = pymod_int(static_cast<int>(s.down_odd) - s.par, 2);
        s.theta += wrap(-(s.theta + static_cast<float>(kept)) / 2.0f);
        const float on = s.down_odd ? s.odd : s.even;
        const float half = s.down_odd ? s.even : s.odd;
        s.on = on;
        s.half = half;
        s.even = s.odd = 0.0f;
        s.par = 0;
        if (s.n_events < kMaxClockEvents) s.events[s.n_events++] = ClockEvent::kDown;
        return true;
    }
    return false;
}

void KalmanClock::rebase() {
    KalmanState& s = s_;
    if (std::fabs(s.theta) < kKalmanRebaseAt) return;
    const float k = kKalmanRebase * std::floor(s.theta / kKalmanRebase);
    s.theta -= k;
    s.shown -= k;
    s.win_n -= static_cast<int>(k);   // the window's beat and its candidates are on the same grid
    for (int i = 0; i < s.n_cands; ++i) s.cand_at[i] -= k;
}

void KalmanClock::clock_step(const TempoClockIn& in) {
    KalmanState& s = s_;
    const float dt = s.has_now ? std::fmax(0.0f, in.now - s.now) : 0.0f;
    s.has_now = true;
    s.now = in.now;
    s.n_events = 0;
    s.has_onset_at = false;
    if (in.bpm <= 0.0f) {
        s.running = false;
        s.phase = s.lock = s.phase_sure = s.nudge = s.trim = 0.0f;
        s.bpm = 0.0f;
        return;
    }
    const float bpm = in.bpm;
    const float centre = bpm / kSecondsPerMinute;
    if (!s.running) {
        s.running = true;
        s.theta = std::isfinite(in.last_onset) ? (in.now - in.last_onset) * centre : 0.0f;
        s.shown = s.theta;
        s.meter = LockMeterState{};
        s.on = s.half = s.even = s.odd = 0.0f;
        s.par = 0;
        reset();
        s.events[s.n_events++] = ClockEvent::kStart;
    } else if (s.bpm > 0.0f && std::fabs(bpm / s.bpm - 1.0f) > CLOCK_JUMP) {
        if (regrid(bpm / s.bpm)) {
            reset_rate();   // an octave: the grid holds, what was learned about the offset is void
        } else {
            reset();        // a new tempo
        }
    }
    s.bpm = bpm;
    const float rate = centre + s.r;
    advance(dt);
    s.theta += rate * dt;
    s.shown += rate * dt;
    meter_decay(s.meter, dt);
    float keep = std::exp(-dt / CLOCK_HALF_TAU_S);   // _fade_accents
    s.on *= keep;
    s.half *= keep;
    keep = std::exp(-dt / CLOCK_PARITY_TAU_S);
    s.even *= keep;
    s.odd *= keep;
    s.nudge *= std::exp(-dt / CLOCK_NUDGE_TAU_S);
    if (in.onset_strength > 0.0f) {
        const float t = in.has_onset_time ? in.onset_time : in.now;
        const float at = s.theta - (in.now - t) * rate;
        s.has_onset_at = true;
        s.onset_at = at;
        const float err = wrap(at);
        s.err = err;
        const float strength = std::fmin(1.0f, in.onset_strength / CLOCK_STRENGTH_REF);
        meter_add(s.meter, err, strength);
        const float moved = correct(at, strength, in.onset_strength);
        s.theta += moved;
        s.nudge += moved;
        hear_accent(at, err, in.onset_strength);
    }
    // the shown phase eases toward the model, and never goes backward
    const float gap = s.theta - s.shown;
    if (dt > 0.0f) {
        const float st = gap * (1.0f - std::exp(-dt / CLOCK_SLEW_S));
        s.shown += std::fmax(st, -kNoBackward * rate * dt);
    } else {
        s.shown += gap;
    }
    s.trim = std::fmin(CLOCK_TRIM_MAX, std::fmax(-CLOCK_TRIM_MAX, s.r / centre));
    update_outputs();
    s.phase = pymod(s.shown, 1.0f);
    // KalmanClock.step: a held window closes EPDA_CLOSE beats past its beat (this frame's phase, lock, sigma and trim are
    // the clock's before the close; its nudge and position after)
    if (s.defer && s.has_win && s.theta - s.win_moved - static_cast<float>(s.win_n) > EPDA_CLOSE + kCloseEdge) {
        const float moved = close();
        s.theta += moved;   // the shown phase eases to it from the next frame
        s.nudge += moved;
    }
    rebase();
}

// -- GrooveMeter

void KalmanClock::groove_places(float bar_s, float now) {
    KalmanState& s = s_;
    float* h = s.g_read;
    float sum = 0.0f;
    for (int i = 0; i < kGrooveN; ++i) {   // h * exp(min(now - hit, bar_s) / GROOVE_TAU_S): a place as it stood when last hit
        h[i] = s.gh[i] == 0.0f ? 0.0f : s.gh[i] * std::exp(std::fmin(now - s.ghit[i], bar_s) / GROOVE_TAU_S);
        sum += h[i];
    }
    const float e = std::fmin(1.0f, sum / GROOVE_EVIDENCE);
    s.n_places = 0;
    if (e < 1.0f) {
        for (int b = 0; b < GROOVE_BEATS; ++b) {
            s.place_at[s.n_places] = static_cast<float>(b);
            s.place_w[s.n_places++] = 1.0f - e;
        }
    }
    if (e <= 0.0f) return;
    auto left = [h](int i) { return h[i == 0 ? kGrooveN - 1 : i - 1]; };    // np.roll(h, 1)
    auto right = [h](int i) { return h[i == kGrooveN - 1 ? 0 : i + 1]; };   // np.roll(h, -1)
    int np_ = 0;
    float top = 0.0f;
    for (int i = 0; i < kGrooveN; ++i) {
        if (h[i] >= left(i) && h[i] > right(i)) {
            const float m = h[i] + left(i) + right(i);   // a hit split between two places keeps its strength
            s.g_peaks[np_] = i;
            s.g_mass[np_++] = m;
            top = (np_ == 1 || m > top) ? m : top;
        }
    }
    if (np_ == 0) {   // evenly spread: the plain beats, at full weight (replacing any above)
        s.n_places = 0;
        for (int b = 0; b < GROOVE_BEATS; ++b) {
            s.place_at[s.n_places] = static_cast<float>(b);
            s.place_w[s.n_places++] = 1.0f;
        }
        return;
    }
    // keep mass >= GROOVE_FLOOR * max, then np.argsort(-mass)[:GROOVE_MAX] (stable: numpy's insertion sort at this size)
    const float floor_m = GROOVE_FLOOR * top;
    int nk = 0;
    for (int a = 0; a < np_; ++a) {
        if (!(s.g_mass[a] >= floor_m)) continue;
        const int p = s.g_peaks[a];
        const float m = s.g_mass[a];
        int j = nk;
        while (j > 0 && s.g_mass[j - 1] < m) {   // nk <= a: the sorted prefix never overtakes the unread entries
            s.g_mass[j] = s.g_mass[j - 1];
            s.g_peaks[j] = s.g_peaks[j - 1];
            --j;
        }
        s.g_mass[j] = m;
        s.g_peaks[j] = p;
        ++nk;
    }
    if (nk > GROOVE_MAX) nk = GROOVE_MAX;
    float total = 0.0f;
    for (int a = 0; a < nk; ++a) total += s.g_mass[a];
    for (int a = 0; a < nk; ++a) {
        const int p = s.g_peaks[a];
        const float l = left(p), r = right(p);
        const float curve = l - 2.0f * h[p] + r;
        const float shift = curve < 0.0f ? kHalf * (l - r) / curve : 0.0f;
        s.place_at[s.n_places] = pymod((static_cast<float>(p) + shift) / static_cast<float>(GROOVE_BINS),
                                       static_cast<float>(GROOVE_BEATS));
        s.place_w[s.n_places++] = s.g_mass[a] / total * static_cast<float>(GROOVE_BEATS) * e;
    }
}

void KalmanClock::groove_step(const TempoClockIn& in) {
    KalmanState& s = s_;
    const float dt = s.g_has_now ? std::fmax(0.0f, in.now - s.g_now) : 0.0f;
    s.g_has_now = true;
    s.g_now = in.now;
    if (in.bpm <= 0.0f) {
        s.n_places = 0;
        s.n_groove = 0;
        return;
    }
    s.g_catch = s.g_catch < kCatchOff ? 0.0f : s.g_catch * std::exp(-dt / CLOCK_SLEW_S);
    bool slip = false;
    for (int k = 0; k < s.n_events; ++k) {
        const ClockEvent ev = s.events[k];
        if (ev == ClockEvent::kSlip) {
            slip = true;
            continue;
        }
        for (int i = 0; i < kGrooveN; ++i) {   // a new grid: what was learned does not line up with it
            s.gh[i] = 0.0f;
            s.ghit[i] = kNegInf;
        }
        s.g_catch = ev != ClockEvent::kStart ? 1.0f : 0.0f;
    }
    const float k = std::exp(-dt / GROOVE_TAU_S);
    for (int i = 0; i < kGrooveN; ++i) s.gh[i] *= k;
    if (in.onset_strength > 0.0f && s.has_onset_at) {   // _add: split between the two nearest places
        const float x = pymod(s.onset_at, static_cast<float>(GROOVE_BEATS)) * static_cast<float>(GROOVE_BINS);
        const float fi = std::floor(x);
        const int i = static_cast<int>(fi);
        const float f = x - fi;
        const int j0 = pymod_int(i, kGrooveN), j1 = pymod_int(i + 1, kGrooveN);
        const float p0 = 1.0f - f;
        if (p0 > 0.0f) {
            s.gh[j0] += in.onset_strength * p0;
            s.ghit[j0] = in.now;
        }
        if (f > 0.0f) {
            s.gh[j1] += in.onset_strength * f;
            s.ghit[j1] = in.now;
        }
    }
    if (slip) {   // the onset was placed on the grid before it moved half a beat: np.roll(.., GROOVE_BINS // 2)
        constexpr int kShift = GROOVE_BINS / 2;
        std::rotate(s.gh, s.gh + kGrooveN - kShift, s.gh + kGrooveN);
        std::rotate(s.ghit, s.ghit + kGrooveN - kShift, s.ghit + kGrooveN);
        s.g_catch = 1.0f;
    }
    groove_places(static_cast<float>(GROOVE_BEATS) * kSecondsPerMinute / in.bpm, in.now);
    const float u = s.shown + s.g_catch * (s.theta - s.shown);
    s.n_groove = 0;
    for (int a = 0; a < s.n_places; ++a) {
        if (!(s.place_w[a] > 0.0f)) continue;
        float* g = s.groove[s.n_groove++];
        g[0] = in.bpm;
        g[1] = pymod(u - s.place_at[a], static_cast<float>(GROOVE_BEATS));
        g[2] = s.place_w[a];
    }
}

void KalmanClock::rebase_time(float shift) {
    s_.now -= shift;
    s_.g_now -= shift;
    for (float& t : s_.ghit) t -= shift;  // -inf (never hit) stays -inf
}

}  // namespace prph
