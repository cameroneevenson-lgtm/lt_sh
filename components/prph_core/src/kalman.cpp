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
constexpr float kQuarters = 4.0f;            // LandingMeter: a beat's four quarters (round(at * 4.0)), three of them controls
constexpr float kControls = 3.0f;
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

// (x - base) mod k, the bar meter's frame (docs/BAR_ACCENT_PLAN.md 1.6), for the groove and the meter: x's place in the
// bar less base's. base is a whole number of beats, so base mod k is exact and so is x mod k; only the difference rounds,
// once, to a value under k (where x - base itself would round at the size of base). At k = 2 and 4 base mod k is 0
// (base moves by multiples of 8 and of kBarBaseWrap), so the result is pymod(x, k) bit for bit: the groove on four is
// unchanged by the frame.
inline float bar_frame(float x, float base, float k) { return pymod(pymod(x, k) - pymod(base, k), k); }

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
    for (int i = 0; i < kGrooveNMax; ++i) s_.ghit[i] = kNegInf;
    s_.bar.k = BAR_K_DEFAULT;
    s_.bar.target_k = BAR_K_DEFAULT;
    s_.g_k = BAR_K_DEFAULT;
    land_reset();
}

void KalmanClock::land_reset() {
    KalmanState& s = s_;
    s.land_sure = 1.0f;
    s.land_score = LAND_S_MAX;
    s.land_c = -1.0f;
    s.land_bpm = 0.0f;
    s.land_open = false;
    s.land_next = 0;
    for (auto& beat : s.land_slot)
        for (bool& q : beat) q = false;
}

// tempo.LandingMeter.step: this frame's strikes placed on the model grid (at = theta - age_s * rate, as the bar meter's),
// the strong ones marking the quarter of the open beat (or the next) they met; each beat judged once the model is
// LAND_WINDOW_S past its end, its log-likelihood ratio added to the held score; `sure` the score's smoothstep.
void KalmanClock::land_step(const float* age_s, const float* strength, int n, float bpm) {
    KalmanState& s = s_;
    const float rate = s.rate;
    if (bpm <= 0.0f || rate <= 0.0f) {
        land_reset();
        return;
    }
    const float pos = s.theta;
    const float tol = LAND_WINDOW_S * rate;
    const bool jumped = s.land_bpm > 0.0f && std::fabs(bpm / s.land_bpm - 1.0f) > CLOCK_JUMP;   // BarMeter's test
    s.land_bpm = bpm;
    if (!s.land_open || s.n_events > 0 || jumped) {
        s.land_open = true;
        s.land_next = static_cast<int>(std::floor(pos)) + 1;
        for (auto& beat : s.land_slot)
            for (bool& q : beat) q = false;
    }
    for (int a = 0; a < n; ++a) {
        if (strength[a] < LAND_STRENGTH) continue;
        const float x = (s.theta - age_s[a] * rate) * kQuarters;
        const int q = py_round(x);
        if (std::fabs(x - static_cast<float>(q)) > kQuarters * tol) continue;
        const int i = (q - pymod_int(q, 4)) / 4 - s.land_next;   // q // 4 - next
        if (i >= 0 && i <= 1) s.land_slot[i][pymod_int(q, 4)] = true;
    }
    while (pos >= static_cast<float>(s.land_next) + 1.0f + tol) {
        const bool met = s.land_slot[0][0];
        const float share = static_cast<float>(s.land_slot[0][1] + s.land_slot[0][2] + s.land_slot[0][3]) / kControls;
        for (int j = 0; j < 4; ++j) {
            s.land_slot[0][j] = s.land_slot[1][j];
            s.land_slot[1][j] = false;
        }
        ++s.land_next;
        s.land_c = s.land_c < 0.0f ? share : s.land_c + (share - s.land_c) / LAND_C_BEATS;
        const float c = clampf(s.land_c, LAND_C_MIN, LAND_C_MAX);
        const float llr = met ? std::log((c + LAND_LIFT * (1.0f - c)) / c) : std::log(1.0f - LAND_LIFT);
        s.land_score = clampf(s.land_score + llr, LAND_S_LO, LAND_S_MAX);
    }
    const float x = clampf((s.land_score - LAND_S_LO) / (LAND_S_HI - LAND_S_LO), 0.0f, 1.0f);
    s.land_sure = x * x * (3.0f - 2.0f * x);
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
    if (s.has_onset_at) s.onset_at -= k;   // this frame's onset, which the groove places after this step (exact, as theta)
    s.win_n -= static_cast<int>(k);   // the window's beat and its candidates are on the same grid
    for (int i = 0; i < s.n_cands; ++i) s.cand_at[i] -= k;
    // BarMeter.rebase: the fold's frame moves with theta (the origin and the target are relative to it); exact, whole beats.
    // Kept within one kBarBaseWrap of 0 by whole bars of every k (BarState): nothing read out changes.
    s.bar.base -= k;
    if (s.bar.base <= -kBarBaseWrap) s.bar.base += kBarBaseWrap;
    s.land_next -= static_cast<int>(k);   // LandingMeter's open beat is on the same grid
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
        s.bpm = s.rate = 0.0f;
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
    s.rate = rate;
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
    const int k = s.g_k;                   // GrooveMeter.k: the bar
    const int n = k * GROOVE_BINS;         // ... and its places
    float* h = s.g_read;
    float sum = 0.0f;
    for (int i = 0; i < n; ++i) {   // h * exp(min(now - hit, bar_s) / GROOVE_TAU_S): a place as it stood when last hit
        h[i] = s.gh[i] == 0.0f ? 0.0f : s.gh[i] * std::exp(std::fmin(now - s.ghit[i], bar_s) / GROOVE_TAU_S);
        sum += h[i];
    }
    const float e = std::fmin(1.0f, sum / GROOVE_EVIDENCE);
    s.n_places = 0;
    if (e < 1.0f) {
        for (int b = 0; b < k; ++b) {
            s.place_at[s.n_places] = static_cast<float>(b);
            s.place_w[s.n_places++] = 1.0f - e;
        }
    }
    if (e <= 0.0f) return;
    auto left = [h, n](int i) { return h[i == 0 ? n - 1 : i - 1]; };    // np.roll(h, 1)
    auto right = [h, n](int i) { return h[i == n - 1 ? 0 : i + 1]; };   // np.roll(h, -1)
    int np_ = 0;
    float top = 0.0f;
    for (int i = 0; i < n; ++i) {
        if (h[i] >= left(i) && h[i] > right(i)) {
            const float m = h[i] + left(i) + right(i);   // a hit split between two places keeps its strength
            s.g_peaks[np_] = i;
            s.g_mass[np_++] = m;
            top = (np_ == 1 || m > top) ? m : top;
        }
    }
    if (np_ == 0) {   // evenly spread: the plain beats, at full weight (replacing any above)
        s.n_places = 0;
        for (int b = 0; b < k; ++b) {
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
                                       static_cast<float>(k));
        s.place_w[s.n_places++] = s.g_mass[a] / total * static_cast<float>(k) * e;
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
    // GrooveMeter.step(..., beats = the bar meter's k, decided last frame): a new period is a new grid
    const int bar_k = s.bar.k;
    if (bar_k != s.g_k) {
        for (int i = 0; i < kGrooveNMax; ++i) {
            s.gh[i] = 0.0f;
            s.ghit[i] = kNegInf;
        }
        s.g_catch = 1.0f;
        s.g_k = bar_k;
    }
    const int gk = s.g_k;
    const int n = gk * GROOVE_BINS;   // places in the bar
    bool slip = false;
    for (int k = 0; k < s.n_events; ++k) {
        const ClockEvent ev = s.events[k];
        if (ev == ClockEvent::kSlip) {
            slip = true;
            continue;
        }
        for (int i = 0; i < kGrooveNMax; ++i) {   // a new grid: what was learned does not line up with it
            s.gh[i] = 0.0f;
            s.ghit[i] = kNegInf;
        }
        s.g_catch = ev != ClockEvent::kStart ? 1.0f : 0.0f;
    }
    const float k = std::exp(-dt / GROOVE_TAU_S);
    for (int i = 0; i < n; ++i) s.gh[i] *= k;
    if (in.onset_strength > 0.0f && s.has_onset_at) {   // _add: split between the two nearest places
        // (at - base) % k: places on a bar the theta rebase (8 beats) is not a whole number of (1.6)
        const float x = bar_frame(s.onset_at, s.bar.base, static_cast<float>(gk)) * static_cast<float>(GROOVE_BINS);
        const float fi = std::floor(x);
        const int i = static_cast<int>(fi);
        const float f = x - fi;
        const int j0 = pymod_int(i, n), j1 = pymod_int(i + 1, n);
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
        std::rotate(s.gh, s.gh + n - kShift, s.gh + n);
        std::rotate(s.ghit, s.ghit + n - kShift, s.ghit + n);
        s.g_catch = 1.0f;
    }
    groove_places(static_cast<float>(gk) * kSecondsPerMinute / in.bpm, in.now);
    const float u = s.shown + s.g_catch * (s.theta - s.shown);
    s.n_groove = 0;
    for (int a = 0; a < s.n_places; ++a) {
        if (!(s.place_w[a] > 0.0f)) continue;
        float* g = s.groove[s.n_groove++];
        g[0] = in.bpm;
        g[1] = pymod(bar_frame(u, s.bar.base, static_cast<float>(gk)) - s.place_at[a], static_cast<float>(gk));
        g[2] = s.place_w[a];
    }
}

// -- BarMeter (tempo.BarMeter, docs/BAR_ACCENT_PLAN.md 1.3, 2 and the section 10 ledger)

namespace {

// BarMeter's class-level values (not module constants, so not in prph_constants.h), computed as the Python computes them:
//   OFF[j]   = sum(BAR_KS[:j]) * BAR_BINS                              where k's fold starts in h
//   CHANCE[j] = sqrt((k - 1) / BAR_BINS * log(k * BAR_BINS))           in double, rounded once (the Python's float64)
//   SUB[j]   = sorted {m * d : 2 <= d < k, k % d == 0, 1 <= m < k / d}  beats a shorter bar of k's repeats at
struct BarTables {
    int off[kBarKs];
    float chance[kBarKs];
    int n_sub[kBarKs];
    int sub[kBarKs][tempo::BAR_K_MAX];
    BarTables() {
        int o = 0;
        for (int j = 0; j < kBarKs; ++j) {
            const int k = tempo::BAR_KS[j];
            off[j] = o;
            o += k * tempo::BAR_BINS;
            chance[j] = static_cast<float>(std::sqrt(static_cast<double>(k - 1) / static_cast<double>(tempo::BAR_BINS)
                                                     * std::log(static_cast<double>(k * tempo::BAR_BINS))));
            bool in[tempo::BAR_K_MAX + 1] = {};
            for (int d = 2; d < k; ++d) {
                if (k % d != 0) continue;
                for (int m = 1; m < k / d; ++m) in[m * d] = true;
            }
            n_sub[j] = 0;
            for (int v = 1; v <= tempo::BAR_K_MAX; ++v) {
                if (in[v]) sub[j][n_sub[j]++] = v;
            }
        }
    }
};
const BarTables kBarT;

constexpr int bar_index(int k) {   // BAR_KS.index(k)
    int j = 0;
    while (j < kBarKs && tempo::BAR_KS[j] != k) ++j;
    return j;
}

constexpr bool divides_all(float m) {
    for (int j = 0; j < kBarKs; ++j) {
        const float k = static_cast<float>(tempo::BAR_KS[j]);
        if (m / k != static_cast<float>(static_cast<int>(m / k))) return false;
    }
    return true;
}
static_assert(divides_all(kBarBaseWrap), "kBarBaseWrap must be a whole number of bars of every k of BAR_KS");
static_assert(bar_index(tempo::BAR_K_DEFAULT) < kBarKs, "the default bar is one the meter reads");
static_assert(kBarBins == [] {
    int n = 0;
    for (int j = 0; j < kBarKs; ++j) n += tempo::BAR_KS[j];
    return n * tempo::BAR_BINS;
}(), "kBarBins = sum(BAR_KS) * BAR_BINS");
static_assert(sizeof(tempo::BAR_KS) / sizeof(tempo::BAR_KS[0]) == kBarKs, "kBarKs = len(BAR_KS)");

constexpr int kBarN = tempo::BAR_K_MAX * tempo::BAR_BINS;    // the longest fold (84 bins)

// BarMeter.near: bin i' is within one of bin i, of n (circular): abs((i' - i + n // 2) % n - n // 2) <= 1
inline bool near_bin(int n, int i, int at) { return std::abs(pymod_int(at - i + n / 2, n) - n / 2) <= 1; }

// BarMeter.excess: k's fold smoothed by the circular 3-tap, less its beat-common profile (the mean over the k beats).
void bar_excess(const BarState& b, int j, float* e) {
    const int k = tempo::BAR_KS[j];
    const int n = k * tempo::BAR_BINS;
    const float* h = b.h + kBarT.off[j];
    for (int i = 0; i < n; ++i) {
        const float l = h[i == 0 ? n - 1 : i - 1], r = h[i == n - 1 ? 0 : i + 1];   // np.roll(h, 1), np.roll(h, -1)
        e[i] = 0.5f * h[i] + 0.25f * (l + r);
    }
    for (int c = 0; c < tempo::BAR_BINS; ++c) {   // sm.reshape(k, BAR_BINS).mean(axis=0): the beats summed in order
        float sum = 0.0f;
        for (int beat = 0; beat < k; ++beat) sum += e[beat * tempo::BAR_BINS + c];
        const float common = sum / static_cast<float>(k);
        for (int beat = 0; beat < k; ++beat) e[beat * tempo::BAR_BINS + c] -= common;
    }
}

// np.argmax (the first of equal maxima; -inf entries are never above a finite one)
inline int argmax(const float* e, int n) {
    int i = 0;
    for (int a = 1; a < n; ++a) {
        if (e[a] > e[i]) i = a;
    }
    return i;
}

// BarMeter._downbeat: the place of the largest excess in e, beats in [0, k) (sub-bin: the groove's parabolic shift).
float bar_downbeat(int k, const float* e, int n) {
    const int i = argmax(e, n);
    const float left = e[i == 0 ? n - 1 : i - 1], mid = e[i], right = e[i + 1 == n ? 0 : i + 1];
    const float curve = left - 2.0f * mid + right;
    const float shift = curve < 0.0f && std::isfinite(curve) ? kHalf * (left - right) / curve : 0.0f;
    return pymod((static_cast<float>(i) + shift) / static_cast<float>(tempo::BAR_BINS), static_cast<float>(k));
}

}  // namespace

void KalmanClock::bar_reset(float now) {
    BarState& b = s_.bar;
    for (float& x : b.h) x = 0.0f;
    b.mass = b.q = 0.0f;
    for (int j = 0; j < kBarKs; ++j) b.r[j] = b.peak[j] = 0.0f;
    b.confirmed = false;
    b.target_k = BAR_K_DEFAULT;
    b.target = 0.0f;
    b.cand = b.hold = b.release = b.move = 0;
    b.t0 = now;
}

// BarMeter.score: (R_k, the peak's own excess), both in k's chance units k / (CHANCE_k * sqrt(q)): R_k is the largest
// excess less the largest more than a bin from it and from its images a shorter bar of k's away (SUB).
void KalmanClock::bar_score(int j, const float* e) {
    BarState& b = s_.bar;
    if (b.q <= 0.0f) {
        b.r[j] = b.peak[j] = 0.0f;
        return;
    }
    const int k = BAR_KS[j];
    const int n = k * BAR_BINS;
    const float unit = static_cast<float>(k) / (kBarT.chance[j] * std::sqrt(b.q));
    const int i = argmax(e, n);
    float runner = kNegInf;
    for (int a = 0; a < n; ++a) {
        bool out = near_bin(n, i, a);
        for (int m = 0; !out && m < kBarT.n_sub[j]; ++m) out = near_bin(n, pymod_int(i + kBarT.sub[j][m] * BAR_BINS, n), a);
        if (!out && e[a] > runner) runner = e[a];
    }
    const float top = e[i];
    b.r[j] = (top - runner) * unit;
    b.peak[j] = top * unit;
}

// BarMeter.concentration / peak_of: the best of k's and of the shorter bars of BAR_KS dividing it.
float KalmanClock::bar_concentration(int k) const {
    float best = kNegInf;
    for (int j = 0; j < kBarKs; ++j) {
        if (k % BAR_KS[j] == 0 && s_.bar.r[j] > best) best = s_.bar.r[j];
    }
    return best;
}

float KalmanClock::bar_peak_of(int k) const {
    float best = kNegInf;
    for (int j = 0; j < kBarKs; ++j) {
        if (k % BAR_KS[j] == 0 && s_.bar.peak[j] > best) best = s_.bar.peak[j];
    }
    return best;
}

// BarMeter.eligible. The bars heard, (now - t0) * bpm / 60, are taken in double: now - t0 of two float times is then
// exact, as in the Python's float64, and BAR_BARS_EDGE is the only margin left at a round tempo (the edge is the dump's
// `bars` margin).
bool KalmanClock::bar_eligible(int k, float now, float bpm) const {
    const BarState& b = s_.bar;
    const double bars = (static_cast<double>(now) - static_cast<double>(b.t0)) * static_cast<double>(bpm) / 60.0;
    return b.mass >= BAR_EVIDENCE
           && bars > static_cast<double>(BAR_MIN_BARS * k) + static_cast<double>(BAR_BARS_EDGE);
}

// BarMeter.choice: of the eligible k within BAR_TIE of the best R, the first in BAR_PREFER (0: none eligible).
int KalmanClock::bar_choice(float now, float bpm) const {
    bool ok[BAR_K_MAX + 1] = {};
    bool any = false;
    float best = kNegInf;
    for (int j = 0; j < kBarKs; ++j) {
        const int k = BAR_KS[j];
        ok[k] = bar_eligible(k, now, bpm);
        if (!ok[k]) continue;
        any = true;
        const float c = bar_concentration(k);
        if (c > best) best = c;
    }
    if (!any) return 0;
    const float tie = BAR_TIE * best;
    for (int j = 0; j < kBarKs; ++j) {
        const int k = BAR_PREFER[j];
        if (ok[k] && bar_concentration(k) >= tie) return k;
    }
    return 0;   // unreachable: the best itself is >= BAR_TIE * best (R >= 0 ... or the Python's next() would raise)
}

void KalmanClock::bar_event(BarEvent e) {
    BarState& b = s_.bar;
    if (b.n_events < kMaxBarEvents) b.events[b.n_events++] = e;
}

// BarMeter._decide: the tick.
void KalmanClock::bar_decide(float now, float bpm) {
    BarState& b = s_.bar;
    float e[kBarN];
    for (int j = 0; j < kBarKs; ++j) {
        bar_excess(b, j, e);
        bar_score(j, e);
    }
    const int cand = bar_choice(now, bpm);
    const float r_cand = cand ? bar_concentration(cand) : 0.0f;
    if (!b.confirmed) {
        if (cand && r_cand >= BAR_CONFIRM) {
            b.hold = cand == b.cand ? b.hold + 1 : 1;
            b.cand = cand;
            if (b.hold >= BAR_HOLD_TICKS) {
                bar_excess(b, bar_index(cand), e);
                b.confirmed = true;
                b.target_k = cand;
                b.target = bar_downbeat(cand, e, cand * BAR_BINS);
                b.cand = b.hold = b.release = b.move = 0;
                bar_event(BarEvent::kConfirm);
            }
        } else {
            b.cand = b.hold = 0;
        }
        return;
    }
    const int k = b.target_k;
    const float r_k = bar_concentration(k);
    b.release = bar_peak_of(k) < BAR_RELEASE ? b.release + 1 : 0;
    if (b.release >= BAR_HOLD_TICKS) {
        b.confirmed = false;
        b.target_k = BAR_K_DEFAULT;
        b.target = 0.0f;
        b.cand = b.hold = b.release = b.move = 0;
        bar_event(BarEvent::kRelease);
        return;
    }
    if (cand && cand != k && r_cand >= BAR_CONFIRM && r_cand >= BAR_SWITCH_MARGIN * r_k) {
        b.hold = cand == b.cand ? b.hold + 1 : 1;
        b.cand = cand;
        if (b.hold >= BAR_HOLD_TICKS) {
            bar_excess(b, bar_index(cand), e);
            b.target_k = cand;
            b.target = bar_downbeat(cand, e, cand * BAR_BINS);
            b.cand = b.hold = b.release = b.move = 0;
            bar_event(BarEvent::kSwitch);
            return;
        }
    } else {
        b.cand = b.hold = 0;
    }
    const int n = k * BAR_BINS;
    bar_excess(b, bar_index(k), e);
    // BarMeter.places: the held downbeat's bin (the largest excess within one bin of the target) and the largest excess
    // further away, each the first of equal maxima in index order (np.flatnonzero then np.argmax)
    const int at = pymod_int(py_round(b.target * static_cast<float>(BAR_BINS)), n);
    int held = -1, best = -1;
    for (int i = 0; i < n; ++i) {
        if (near_bin(n, at, i)) {
            if (held < 0 || e[i] > e[held]) held = i;
        } else if (best < 0 || e[i] > e[best]) {
            best = i;
        }
    }
    if (e[best] > 0.0f && e[best] >= BAR_PHASE_MARGIN * std::fmax(0.0f, e[held])) {
        ++b.move;
        if (b.move >= BAR_HOLD_TICKS) {
            for (int i = 0; i < n; ++i) {   // np.where(near(best), e, -inf)
                if (!near_bin(n, best, i)) e[i] = kNegInf;
            }
            b.target = bar_downbeat(k, e, n);
            b.move = 0;
            bar_event(BarEvent::kMove);
        }
    } else {
        b.move = 0;
    }
}

// tempo.BarMeter.step: this frame's strikes (age_s, strength) placed on the model grid at their own time (at = theta -
// age_s * rate, the Python Listener's formula with this clock's rebased position and rate), the fold, the tick's decisions,
// bar_sure and the shown bar.
void KalmanClock::bar_step(const float* age_s, const float* strength, int n, float bpm, float now, float dt, bool tick) {
    land_step(age_s, strength, n, bpm);
    KalmanState& s = s_;
    BarState& b = s.bar;
    b.n_events = 0;
    if (bpm <= 0.0f) {   // the tempo is gone: there is no bar
        bar_reset(now);
        b.bpm_last = b.catch_ = b.sure = 0.0f;
        b.k = BAR_K_DEFAULT;
        b.origin = b.phase = 0.0f;
        return;
    }
    b.catch_ = b.catch_ < kCatchOff ? 0.0f : b.catch_ * std::exp(-dt / CLOCK_SLEW_S);
    bool jumped = b.bpm_last > 0.0f && std::fabs(bpm / b.bpm_last - 1.0f) > CLOCK_JUMP;
    b.bpm_last = bpm;
    for (int a = 0; a < s.n_events; ++a) {
        switch (s.events[a]) {
            case ClockEvent::kStart:   // a new clock: nothing was on screen
                bar_reset(now);
                b.catch_ = b.sure = 0.0f;
                b.k = BAR_K_DEFAULT;
                b.origin = 0.0f;
                jumped = false;
                break;
            case ClockEvent::kUp:
            case ClockEvent::kDown:
                bar_reset(now);
                jumped = false;
                break;
            case ClockEvent::kSlip: {   // the strikes before it were folded on the grid half a beat back
                for (int j = 0; j < kBarKs; ++j) {   // np.roll(seg, BAR_BINS // 2)
                    float* seg = b.h + kBarT.off[j];
                    const int nk = BAR_KS[j] * BAR_BINS;
                    std::rotate(seg, seg + nk - BAR_BINS / 2, seg + nk);
                }
                b.origin = pymod(b.origin + kHalf, static_cast<float>(b.k));
                b.target = pymod(b.target + kHalf, static_cast<float>(b.target_k));
                b.catch_ = 1.0f;
                break;
            }
        }
    }
    if (jumped) bar_reset(now);   // a new tempo the clock carried no grid across
    const float keep = std::exp(-dt / BAR_TAU_S);
    for (float& x : b.h) x *= keep;
    b.mass *= keep;
    b.q *= keep * keep;
    for (int a = 0; a < n; ++a) {   // _fold: every k, split between the two nearest places
        const float at = s.theta - age_s[a] * s.rate;
        const float st = strength[a];
        for (int j = 0; j < kBarKs; ++j) {
            const int k = BAR_KS[j];
            const int nk = k * BAR_BINS;
            const float x = bar_frame(at, b.base, static_cast<float>(k)) * static_cast<float>(BAR_BINS);   // (at - base) % k
            const float fi = std::floor(x);
            const int i = static_cast<int>(fi);
            const float f = x - fi;
            float* h = b.h + kBarT.off[j];
            h[pymod_int(i, nk)] += st * (1.0f - f);
            h[pymod_int(i + 1, nk)] += st * f;
        }
        b.mass += st;
        b.q += st * st;
    }
    if (tick) bar_decide(now, bpm);
    const bool pending = b.k != b.target_k || b.origin != b.target;
    if (b.confirmed && !pending) {
        const float x = clampf((bar_peak_of(b.k) - BAR_RELEASE) / (BAR_CONFIRM - BAR_RELEASE), 0.0f, 1.0f);
        b.sure_target = x * x * (3.0f - 2.0f * x) * s.phase_sure;
    } else {
        b.sure_target = 0.0f;
    }
    if (b.sure_target > b.sure) {
        b.sure = std::fmin(b.sure_target, b.sure + dt / BAR_SURE_RISE_S);
    } else {
        b.sure = std::fmax(b.sure_target, b.sure - dt / BAR_SURE_FALL_S);
    }
    if (b.sure < kCatchOff) b.sure = 0.0f;   // the same 1e-3 as the catch's
    if (pending && b.sure == 0.0f) {   // nothing is drawn: the bar may change
        b.k = b.target_k;
        b.origin = b.target;
    }
    const float u = s.shown + b.catch_ * (s.theta - s.shown);
    const float kf = static_cast<float>(b.k);
    b.phase = pymod(bar_frame(u, b.base, kf) - b.origin, kf) / kf;   // ((u - base - origin) % k) / k
}

void KalmanClock::rebase_time(float shift) {
    s_.now -= shift;
    s_.g_now -= shift;
    for (float& t : s_.ghit) t -= shift;  // -inf (never hit) stays -inf
    s_.bar.t0 -= shift;                   // BarMeter._t0 is in the tracker's seconds
}

}  // namespace prph
