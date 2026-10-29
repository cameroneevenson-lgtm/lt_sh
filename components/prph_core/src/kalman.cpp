// prph::KalmanClock -- see kalman.h. Reproduces tempo._LoopClock.step with KalmanClock's hooks (_reset, _reset_rate,
// _offset, _advance, _correct, _update_outputs), LockMeter, and GrooveMeter.step / _add / _places, in the Python's order.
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
    out.nudge = s_.nudge;
    out.sigma = s_.sigma;
    out.trim = s_.trim;
}

// -- KalmanClock hooks

void KalmanClock::reset() {
    s_.r = 0.0f;
    s_.p00 = KF_P0;
    s_.p01 = 0.0f;
    s_.p11 = kP11Start;
    s_.acc = 0.0f;
    s_.rej = 0.0f;
}

void KalmanClock::reset_rate() {   // the phase variance stays
    s_.r = 0.0f;
    s_.p01 = 0.0f;
    s_.p11 = kP11Start;
}

void KalmanClock::advance(float dt) {
    KalmanState& s = s_;
    if (dt <= 0.0f) return;
    const float k = std::exp(-dt / KF_RATE_TAU_S);
    s.r *= k;
    const float p00 = s.p00;
    float p01 = s.p01, p11 = s.p11;
    p11 *= k * k;
    p01 *= k;
    s.p00 = p00 + 2.0f * dt * p01 + dt * dt * p11 + KF_Q_PHASE * dt + KF_Q_RATE * (dt * dt * dt) / 3.0f;
    s.p01 = p01 + dt * p11 + KF_Q_RATE * dt * dt / 2.0f;
    s.p11 = p11 + KF_Q_RATE * dt;
    const float d = std::exp(-dt / KF_REJECT_TAU_S);
    s.acc *= d;
    s.rej *= d;
}

float KalmanClock::correct(float err, float strength) {
    KalmanState& s = s_;
    const float p00 = s.p00, p01 = s.p01, p11 = s.p11;
    const float sd = KF_SIGMA_BEATS / std::fmax(strength, KF_STRENGTH_MIN);
    const float r = sd * sd;
    const float sv = p00 + r;
    const float y = -err;   // the onset is a beat: where the model says it is, minus where it is
    if (y * y / sv > KF_GATE) {
        s.rej += strength;
        if (s.rej > KF_REJECT_MARGIN * s.acc + KF_REJECT_MARGIN) {
            s.p00 = std::fmax(p00, KF_REOPEN_P);
            s.p01 = 0.0f;
            s.rej = 0.0f;
        }
        return 0.0f;
    }
    s.acc += strength;
    const float k0 = p00 / sv, k1 = p01 / sv;
    const float cap = CLOCK_TRIM_MAX * s.bpm / kSecondsPerMinute;
    s.r = std::fmin(cap, std::fmax(-cap, s.r + k1 * y));
    s.p00 = p00 - k0 * p00;
    s.p01 = p01 - k0 * p01;
    s.p11 = p11 - k1 * p01;
    return k0 * y;
}

void KalmanClock::update_outputs() {
    KalmanState& s = s_;
    const float sig = std::sqrt(std::fmax(s.p00, 0.0f));
    const float cov = clampf((KF_SIGMA_OPEN - sig) / (KF_SIGMA_OPEN - KF_SIGMA_LOCKED), 0.0f, 1.0f);
    s.lock = cov * cov * (3.0f - 2.0f * cov) * meter_value_of(s.meter);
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
        s.theta += kHalf;                       // _slip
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
        s.phase = s.lock = s.nudge = s.trim = 0.0f;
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
        const float moved = correct(err, strength);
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
