#include "prph/pitch.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace prph {

namespace {
namespace bw = bass_walk;
namespace mel = melody;
constexpr float kTwoPi = 6.28318530717958647692f;
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

// Float32 vs the Python's float64 timers: k frames of dt summed in float64 land on (or a hair under) k x dt, and the
// "timer <= threshold" tests count that frame in; the same sums in float32 can land a hair over. This much slack
// (harmony.cpp's kTimerEps pattern: ~1000x the float32 rounding of the sums, 2000x smaller than a 0.02 s step) keeps it.
constexpr float kTimerEps = 1e-5f;

// ---- the integer model of the Python's double arithmetic (init only) -----------------------------------------------
// Every value is an integer count of 2^-56 (exact for the doubles here: semis in [0.1, 33), pitches in [50, 84),
// thresholds in [1/16, 64)); rn53 rounds an exact integer to the 53 significant bits a double holds, ties to even.

int bit_length(uint64_t a) {
    int n = 0;
    while (a != 0) {
        ++n;
        a >>= 1;
    }
    return n;
}

int64_t rn53(int64_t x) {
    const bool neg = x < 0;
    uint64_t a = neg ? static_cast<uint64_t>(-x) : static_cast<uint64_t>(x);
    const int n = bit_length(a);
    if (n > 53) {
        const int sh = n - 53;
        uint64_t q = a >> sh;
        const uint64_t r = a & ((uint64_t{1} << sh) - 1);
        const uint64_t half = uint64_t{1} << (sh - 1);
        if (r > half || (r == half && (q & 1) != 0)) ++q;
        a = q << sh;
    }
    return neg ? -static_cast<int64_t>(a) : static_cast<int64_t>(a);
}

uint64_t div_rn(uint64_t num, uint64_t den) {  // num / den to the nearest integer, ties to even
    uint64_t q = num / den;
    const uint64_t r = num % den;
    if (2 * r > den || (2 * r == den && (q & 1) != 0)) ++q;
    return q;
}

// RN(n / den) as a double, in 2^-56 units; the value must lie in [2^-4, 2^6). 0 for n == 0.
int64_t dbl_u56(uint64_t n, uint64_t den) {
    if (n == 0) return 0;
    int e = -4;  // 2^e <= n / den < 2^(e + 1)
    while (e < 5 && (e >= -1 ? n >= (den << (e + 1)) : (n << (-e - 1)) >= den)) ++e;
    const uint64_t m = div_rn(n << (52 - e), den);  // the 53-bit mantissa (2^53 after rounding up is still exact)
    return static_cast<int64_t>(m << (e + 4));
}

// A header constant written in the Python with at most two decimals, as the double Python parsed (x 2^56).
int64_t decimal_u56(float x, bool& ok) {
    const long n = std::lround(x * 100.0f);
    if (n < 0 || static_cast<float>(n) / 100.0f != x) ok = false;
    return dbl_u56(static_cast<uint64_t>(n < 0 ? 0 : n), 100);
}

// A 256-bit unsigned fixed-point number, value = N 2^-128, N in 8 little-endian 32-bit limbs (for lo_midi's log2).
struct Mp {
    uint32_t w[8];
};

Mp mp_zero() {
    Mp a;
    std::memset(a.w, 0, sizeof(a.w));
    return a;
}

Mp mp_from(uint64_t v, int shift) {  // v 2^shift (in units of 2^-128), shift >= 0
    Mp a = mp_zero();
    for (int bit = 0; bit < 64; ++bit) {
        if ((v >> bit) & 1) {
            const int at = bit + shift;
            if (at < 256) a.w[at / 32] |= uint32_t{1} << (at % 32);
        }
    }
    return a;
}

bool mp_nonzero(const Mp& a) {
    for (uint32_t x : a.w) {
        if (x != 0) return true;
    }
    return false;
}

int mp_cmp(const Mp& a, const Mp& b) {
    for (int i = 7; i >= 0; --i) {
        if (a.w[i] != b.w[i]) return a.w[i] < b.w[i] ? -1 : 1;
    }
    return 0;
}

Mp mp_add(const Mp& a, const Mp& b) {
    Mp c;
    uint64_t carry = 0;
    for (int i = 0; i < 8; ++i) {
        const uint64_t s = uint64_t{a.w[i]} + b.w[i] + carry;
        c.w[i] = static_cast<uint32_t>(s);
        carry = s >> 32;
    }
    return c;
}

Mp mp_sub(const Mp& a, const Mp& b) {  // a >= b
    Mp c;
    int64_t borrow = 0;
    for (int i = 0; i < 8; ++i) {
        int64_t d = static_cast<int64_t>(a.w[i]) - static_cast<int64_t>(b.w[i]) - borrow;
        borrow = d < 0 ? 1 : 0;
        if (d < 0) d += int64_t{1} << 32;
        c.w[i] = static_cast<uint32_t>(d);
    }
    return c;
}

Mp mp_div_small(const Mp& a, uint32_t k) {
    Mp q;
    uint64_t rem = 0;
    for (int i = 7; i >= 0; --i) {
        const uint64_t cur = (rem << 32) | a.w[i];
        q.w[i] = static_cast<uint32_t>(cur / k);
        rem = cur % k;
    }
    return q;
}

Mp mp_shr(const Mp& a, int k) {
    Mp c = mp_zero();
    for (int bit = k; bit < 256; ++bit) {
        if ((a.w[bit / 32] >> (bit % 32)) & 1) c.w[(bit - k) / 32] |= uint32_t{1} << ((bit - k) % 32);
    }
    return c;
}

Mp mp_shl1(const Mp& a) {
    Mp c;
    uint32_t carry = 0;
    for (int i = 0; i < 8; ++i) {
        c.w[i] = (a.w[i] << 1) | carry;
        carry = a.w[i] >> 31;
    }
    return c;
}

Mp mp_mul_shr(const Mp& a, uint64_t t, int shr) {  // floor(a t / 2^shr); a t must fit 320 bits
    uint32_t acc[10] = {};
    const uint32_t parts[2] = {static_cast<uint32_t>(t), static_cast<uint32_t>(t >> 32)};
    for (int p = 0; p < 2; ++p) {
        uint64_t carry = 0;
        for (int i = 0; i < 8; ++i) {
            const uint64_t cur = uint64_t{a.w[i]} * parts[p] + acc[i + p] + carry;
            acc[i + p] = static_cast<uint32_t>(cur);
            carry = cur >> 32;
        }
        for (int i = 8 + p; i < 10 && carry != 0; ++i) {
            const uint64_t cur = uint64_t{acc[i]} + carry;
            acc[i] = static_cast<uint32_t>(cur);
            carry = cur >> 32;
        }
    }
    Mp c = mp_zero();
    for (int bit = shr; bit < 320; ++bit) {
        if ((acc[bit / 32] >> (bit % 32)) & 1) {
            const int to = bit - shr;
            if (to < 256) c.w[to / 32] |= uint32_t{1} << (to % 32);
        }
    }
    return c;
}

// melody's self._lo_midi = 69.0 + 12.0 * math.log2(lo_hz / 440.0) as the exact double, x 2^56: each float64 step
// rounded as Python rounds it (q = lo / 440; log2(q), correctly rounded -- the CRT's here is, 0.004 ulp from the
// exact value, measured; 12 x; 69 +). Needs an integer lo_hz with lo / 440 in [1/4, 1/2), i.e. 110 <= lo < 220 Hz.
int64_t exact_lo_midi_u56(float lo_hz, bool& ok) {
    const auto lo = static_cast<uint64_t>(std::lround(lo_hz));
    if (static_cast<float>(lo) != lo_hz || lo < 110 || lo >= 220) {
        ok = false;
        return 0;
    }
    const uint64_t q = div_rn(lo << 54, 440);  // q = Q 2^-54, Q in [2^52, 2^53)
    if (q < (uint64_t{1} << 52) || q >= (uint64_t{1} << 53)) {
        ok = false;
        return 0;
    }
    // log2(q) = -2 + log2(y), y = 4q = 1 + t, t = T 2^-52; ln(1 + t) = t - t^2/2 + t^3/3 ...
    const uint64_t t = q - (uint64_t{1} << 52);
    Mp pos = mp_zero(), neg = mp_zero();
    Mp p = mp_from(t, 128 - 52);
    // until t^k leaves the 128-bit fraction: 88 terms at MEL_LO_HZ 150 (t = 0.36), some 2,000 at 219 Hz (t = 0.99); the
    // old cap of 400 stopped the series short from 212 Hz on (test_pitch checks every integer lo in [110, 220))
    for (uint32_t k = 1; k < (1u << 14) && mp_nonzero(p); ++k) {
        const Mp term = mp_div_small(p, k);
        if (k & 1) {
            pos = mp_add(pos, term);
        } else {
            neg = mp_add(neg, term);
        }
        p = mp_mul_shr(p, t, 52);
    }
    const Mp ln_y = mp_sub(pos, neg);
    Mp ln2 = mp_zero();  // ln 2 = sum 1 / (k 2^k)
    const Mp one = mp_from(1, 128);
    for (uint32_t k = 1; k < 128; ++k) ln2 = mp_add(ln2, mp_div_small(mp_shr(one, static_cast<int>(k)), k));
    // f = log2(y) = ln_y / ln2 in (0, 1), 64 bits by long division; sticky: the remainder
    Mp rem = ln_y;
    uint64_t f = 0;
    for (int i = 0; i < 64; ++i) {
        rem = mp_shl1(rem);
        f <<= 1;
        if (mp_cmp(rem, ln2) >= 0) {
            rem = mp_sub(rem, ln2);
            f |= 1;
        }
    }
    const bool sticky = mp_nonzero(rem);
    // |log2(q)| = 2 - f = 1 + g 2^-64 with g = 2^64 - f (the exact g a hair under when sticky); to 53 bits: 2^52 + g 2^-12
    // f = 0 only at y = 1 (lo = 110 Hz): |log2(q)| = 2 exactly, which has no 64-bit g (2^64 wraps to 0)
    int64_t mant = int64_t{1} << 53;  // |log2(q)| x 2^52
    if (f != 0 || sticky) {
        const uint64_t g = ~f + 1;
        uint64_t m = g >> 12;
        const uint64_t low = g & 0xfff;
        if (low > 0x800 || (low == 0x800 && !sticky && (m & 1) != 0)) ++m;
        mant = static_cast<int64_t>((uint64_t{1} << 52) + m);
    }
    const int64_t m12 = rn53(12 * mant);                               // |12 log2(q)| x 2^52
    const int64_t l52 = rn53((int64_t{69} << 52) - m12);               // 69 + 12 log2(q), x 2^52
    return l52 * 16;
}

// semis[j] = j / MEL_GRID as the double numpy holds, x 2^56
int64_t semis_u56(int j) { return dbl_u56(static_cast<uint64_t>(j), static_cast<uint64_t>(mel::MEL_GRID)); }

float median_of(const float* v, int n) {  // np.median of n <= kWalkMaxHold values
    float tmp[kWalkMaxHold];
    std::copy(v, v + n, tmp);
    std::sort(tmp, tmp + n);
    return (n & 1) ? tmp[n / 2] : (tmp[n / 2 - 1] + tmp[n / 2]) / 2.0f;
}

float ease(float dt, float tau) { return 1.0f - std::exp(-dt / tau); }

// What Melody::init's integer model needs of its constants (exact_lo_midi_u56, decimal_u56, the kin mask), checked where
// a change to them shows: a constant outside these would otherwise run the melody on zeros (exact_ok false).
constexpr bool whole(float x) { return static_cast<float>(static_cast<long>(x)) == x; }
constexpr bool hundredths(float x) {
    return x >= 0.0f && static_cast<float>(static_cast<long>(x * 100.0f + 0.5f)) / 100.0f == x;
}
constexpr bool kin_whole() {
    for (float k : mel::MEL_KIN)
        if (!whole(k)) return false;
    return true;
}
constexpr bool kin_span_on_grid() {
    const float steps = mel::MEL_KIN_SPAN * static_cast<float>(mel::MEL_GRID);
    const float d = steps - static_cast<float>(static_cast<long>(steps + 0.5f));
    return d < 1e-4f && d > -1e-4f;
}
static_assert(whole(mel::MEL_LO_HZ) && mel::MEL_LO_HZ >= 110.0f && mel::MEL_LO_HZ < 220.0f,
              "exact_lo_midi_u56 takes an integer MEL_LO_HZ with MEL_LO_HZ / 440 in [1/4, 1/2)");
static_assert(mel::MEL_HI_HZ / mel::MEL_LO_HZ < 8.0f, "kMelMaxCandidates holds three octaves of the grid");
static_assert(kMelKin <= 16 && kin_whole() && kin_span_on_grid(), "the kin mask: whole MEL_KIN, MEL_KIN_SPAN on the grid");
static_assert(hundredths(mel::MEL_NEAR) && hundredths(mel::MEL_JOIN) && hundredths(mel::MEL_STEADY) &&
                  hundredths(mel::MEL_MAX_STEP) && hundredths(mel::MEL_KIN_SPAN),
              "decimal_u56 takes non-negative hundredths");

}  // namespace

int64_t melody_lo_midi_u56(float lo_hz, bool& ok) { return exact_lo_midi_u56(lo_hz, ok); }

// ---- PitchSpectrum ----------------------------------------------------------------------------------------------------

void PitchSpectrum::init() {
    std::memset(&s_, 0, sizeof(s_));
    for (int i = 0; i < kPitchWindow; ++i) {
        s_.hann[i] = 0.5f - 0.5f * std::cos(kTwoPi * static_cast<float>(i) / static_cast<float>(kPitchWindow - 1));
    }
    s_.rms_db = 20.0f * std::log10(1e-12f);
}

void PitchSpectrum::feed(const float* samples, size_t n) {
    const auto w = static_cast<size_t>(kPitchWindow);
    if (n >= w) {
        std::memcpy(s_.buf, samples + (n - w), w * sizeof(float));
    } else if (n > 0) {
        std::memmove(s_.buf, s_.buf + n, (w - n) * sizeof(float));
        std::memcpy(s_.buf + (w - n), samples, n * sizeof(float));
    }
}

void PitchSpectrum::step(const PitchScratch& scratch) {
    // rms in float64 in the Python: a compensated float sum stays within ~1 ulp of it
    float sum = 0.0f, comp = 0.0f;
    for (int i = 0; i < kPitchWindow; ++i) {
        const float y = s_.buf[i] * s_.buf[i] - comp;
        const float t = sum + y;
        comp = (t - sum) - y;
        sum = t;
    }
    s_.rms_db = 20.0f * std::log10(std::sqrt(sum / static_cast<float>(kPitchWindow)) + 1e-12f);
    for (int i = 0; i < kPitchWindow; ++i) scratch.frame[i] = s_.buf[i] * s_.hann[i];
    fft_.forward(scratch.frame, scratch.work, scratch.out);
    for (int k = 0; k < kPitchBins; ++k) {
        float re = scratch.out[2 * k];
        float im = scratch.out[2 * k + 1];
        if (s_.curve != nullptr) {  // the complex spectrum times a real curve, as the profile does
            re *= s_.curve[k];
            im *= s_.curve[k];
        }
        s_.spectrum[k] = std::sqrt(re * re + im * im);
    }
}

// ---- BassWalk -----------------------------------------------------------------------------------------------------------

void BassWalk::init(float rate, float frame_s) {
    std::memset(&s_, 0, sizeof(s_));
    // np.searchsorted(rfftfreq, f): the first bin whose frequency >= f
    const float bin_hz = rate / static_cast<float>(kPitchWindow);
    auto first_at = [&](float f) {
        int k = 0;
        while (k < kPitchBins && static_cast<float>(k) * bin_hz < f) ++k;
        return k;
    };
    s_.lo = first_at(bw::WALK_LO_HZ);
    s_.hi = std::min(first_at(bw::WALK_HI_HZ) + 1, s_.lo + kWalkMaxBand);
    s_.bin_hz = bin_hz;
    s_.hold = std::min(kWalkMaxHold, frames_spanning(bw::WALK_HOLD_S, frame_s));
    s_.levels_cap = std::min(kWalkMaxLevels, frames_spanning(bw::WALK_ATTACK_DIP_S, frame_s) + 1);
    s_.since_attack = kInf;
    s_.note_age = kInf;
    s_.note = kNaN;
    s_.pitch = kNaN;
}

bool BassWalk::find_pitch(const PitchSpectrum& spectrum, float dt, float& midi, float& db) {
    const float* spec = spectrum.spectrum();
    const float* band = spec + s_.lo;
    const int n = s_.hi - s_.lo;
    float power = 0.0f;
    for (int i = 0; i < n; ++i) power += band[i] * band[i];
    const float level = 10.0f * std::log10(power / static_cast<float>(n) + 1e-20f);
    if (s_.n_levels == s_.levels_cap) {
        std::memmove(s_.levels, s_.levels + 1, static_cast<size_t>(s_.levels_cap - 1) * sizeof(float));
        --s_.n_levels;
    }
    s_.levels[s_.n_levels++] = level;
    float rise = 0.0f;
    if (s_.n_levels > 1) {
        float low = s_.levels[0];
        for (int i = 1; i < s_.n_levels - 1; ++i) low = std::fmin(low, s_.levels[i]);
        rise = level - low;
    }
    s_.since_attack = rise >= bw::WALK_ATTACK_DB ? 0.0f : s_.since_attack + dt;
    bool any = false;
    float top = 0.0f;
    for (int i = 0; i < n; ++i) {
        any = any || band[i] > 0.0f;
        top = std::fmax(top, band[i]);
    }
    if (n < 3 || !any) return false;
    if (spectrum.rms_db() < bw::WALK_FLOOR_DB) return false;
    float sorted[kWalkMaxBand];
    std::copy(band, band + n, sorted);
    std::sort(sorted, sorted + n);
    const float floor = (n & 1) ? sorted[n / 2] : (sorted[n / 2 - 1] + sorted[n / 2]) / 2.0f;
    for (int i = 1; i < n - 1; ++i) {
        if (!(band[i] > band[i - 1] && band[i] >= band[i + 1])) continue;  // a local peak ...
        if (!(band[i] >= bw::WALK_PEAK_SHARE * top && band[i] >= bw::WALK_PROMINENCE * floor)) continue;  // ... strong
        // a, b, c = log(v + 1e-12) of the three bins; a - 2b + c and a - c as logs of ratios, which float32 holds to
        // ~1e-7 where the differences of the logs themselves would cancel (a flat peak: curve near 0)
        const float v0 = band[i - 1] + 1e-12f, v1 = band[i] + 1e-12f, v2 = band[i + 1] + 1e-12f;
        const float curve = std::log(v0 / v1) + std::log(v2 / v1);
        const float shift = curve < 0.0f ? 0.5f * std::log(v0 / v2) / curve : 0.0f;
        const float at = static_cast<float>(s_.lo + i) + shift;  // the peak, in bins
        // _overtone(spec, 2 at): the strongest bin within WALK_OVERTONE_SPAN of twice it
        const float twice = 2.0f * at;
        const int o_lo = static_cast<int>(std::floor(twice * (1.0f - bw::WALK_OVERTONE_SPAN)));
        const int o_hi = static_cast<int>(std::ceil(twice * (1.0f + bw::WALK_OVERTONE_SPAN))) + 1;
        float overtone = 0.0f;
        if (o_hi <= kPitchBins) {
            for (int k = o_lo; k < o_hi; ++k) overtone = std::fmax(overtone, spec[k]);
        }
        if (overtone >= bw::WALK_OVERTONE_SHARE * band[i]) {
            midi = 69.0f + 12.0f * std::log2(at * s_.bin_hz / 440.0f);
            db = 20.0f * std::log10(band[i] + 1e-12f);
            return true;
        }
    }
    return false;
}

float BassWalk::step(const PitchSpectrum& spec, float dt) {
    float found_pitch = 0.0f, found_db = 0.0f;
    const bool found = find_pitch(spec, dt, found_pitch, found_db);
    s_.pitch = found ? found_pitch : kNaN;
    if (!found) {
        s_.n_held = 0;
    } else {
        if (s_.n_held == s_.hold) {
            std::memmove(s_.held_pitch, s_.held_pitch + 1, static_cast<size_t>(s_.hold - 1) * sizeof(float));
            std::memmove(s_.held_db, s_.held_db + 1, static_cast<size_t>(s_.hold - 1) * sizeof(float));
            --s_.n_held;
        }
        s_.held_pitch[s_.n_held] = found_pitch;
        s_.held_db[s_.n_held] = found_db;
        ++s_.n_held;
    }
    bool is_held = false;
    float held = 0.0f;
    if (s_.n_held == s_.hold) {
        const float mid = median_of(s_.held_pitch, s_.n_held);
        float worst = 0.0f;
        for (int i = 0; i < s_.n_held; ++i) worst = std::fmax(worst, std::fabs(s_.held_pitch[i] - mid));
        if (worst <= bw::WALK_HOLD_SEMITONES && s_.held_db[0] - s_.held_db[s_.n_held - 1] <= bw::WALK_DECAY_DB) {
            is_held = true;
            held = mid;
        }
    }
    s_.note_age += dt;
    const bool struck = s_.since_attack <= bw::WALK_ATTACK_S + kTimerEps;
    const bool has_note = !std::isnan(s_.note);
    if (is_held && has_note && s_.note_age <= bw::WALK_SETTLE_S + kTimerEps &&
        std::fabs(held - s_.note) < bw::WALK_LEGATO_STEP) {
        s_.level += held - s_.note;  // the same note, read again as it settles
        s_.note = held;
    } else if (is_held && (!has_note || std::fabs(held - s_.note) >= bw::WALK_LEGATO_STEP ||
                           (struck && std::fabs(held - s_.note) >= bw::WALK_MIN_STEP))) {
        if (has_note) {
            float step = held - s_.note;
            while (step > bw::WALK_MAX_STEP) step -= 12.0f;
            while (step < -bw::WALK_MAX_STEP) step += 12.0f;
            s_.level += step;
            ++s_.steps;
        }
        s_.note = held;
        s_.note_age = 0.0f;
    }
    s_.centre += (s_.level - s_.centre) * ease(dt, bw::WALK_CENTRE_TAU_S);
    const float target = is_held ? 1.0f : 0.0f;
    const float tau = is_held ? bw::WALK_RISE_S : bw::WALK_FADE_S;
    s_.weight += (target - s_.weight) * ease(dt, tau);
    s_.walk = std::fmin(bw::WALK_RANGE, std::fmax(-bw::WALK_RANGE, s_.level - s_.centre));
    return s_.walk;
}

// ---- Melody -------------------------------------------------------------------------------------------------------------

void Melody::init(float rate, float frame_s) {
    std::memset(static_cast<void*>(&s_), 0, sizeof(s_));
    s_.lead = Lead{};
    bool ok = true;
    const int count = static_cast<int>(
        std::lround(12.0f * static_cast<float>(mel::MEL_GRID) * std::log2(mel::MEL_HI_HZ / mel::MEL_LO_HZ))) + 1;
    if (count > kMelMaxCandidates) ok = false;
    s_.count = std::min(count, kMelMaxCandidates);
    const float lo_bins = mel::MEL_LO_HZ * static_cast<float>(kPitchWindow) / rate;
    const int64_t lo_u = exact_lo_midi_u56(mel::MEL_LO_HZ, ok);
    for (int j = 0; j < s_.count; ++j) {
        const float semis = static_cast<float>(j) / static_cast<float>(mel::MEL_GRID);
        s_.cand_bins[j] = lo_bins * std::exp2(semis / 12.0f);
        s_.mid[j] = rn53(semis_u56(j) + lo_u);
    }
    s_.near_u = decimal_u56(mel::MEL_NEAR, ok);
    s_.join_u = decimal_u56(mel::MEL_JOIN, ok);
    s_.steady_u = decimal_u56(mel::MEL_STEADY, ok);
    s_.max_step_u = decimal_u56(mel::MEL_MAX_STEP, ok);
    const int64_t span_u = decimal_u56(mel::MEL_KIN_SPAN, ok);
    const float kin_steps = mel::MEL_KIN_SPAN * static_cast<float>(mel::MEL_GRID);
    s_.kin_steps = static_cast<int>(std::lround(kin_steps));
    if (std::fabs(kin_steps - static_cast<float>(s_.kin_steps)) > 1e-4f || kMelKin > 16) ok = false;
    // The kin mask: |apart - r| < MEL_KIN_SPAN, apart = semis - semis[best]. Off the exact boundary (kin_steps grid steps
    // from r) the answer is the nominal one (margin a tenth of a semitone); on it, the float64 result, kept per best.
    for (int b = 0; b < s_.count; ++b) {
        uint32_t bits = 0;
        for (int r = 0; r < kMelKin; ++r) {
            const float rf = mel::MEL_KIN[r];
            const auto ri = static_cast<int64_t>(std::lround(rf));
            if (static_cast<float>(ri) != rf) ok = false;
            for (int side = 0; side < 2; ++side) {
                const int j = b + static_cast<int>(ri) * mel::MEL_GRID + (side == 0 ? -s_.kin_steps : s_.kin_steps);
                if (j < 0 || j >= s_.count) continue;
                const int64_t apart = rn53(semis_u56(j) - semis_u56(b));
                const int64_t off = rn53(apart - ri * (int64_t{1} << 56));
                if ((off < 0 ? -off : off) < span_u) bits |= uint32_t{1} << (2 * r + side);
            }
        }
        s_.kin_edge[b] = bits;
    }
    s_.hold = std::min(kMelMaxRun, frames_spanning(mel::MEL_HOLD_S, frame_s));
    s_.steady = std::min(kMelMaxRun, frames_spanning(mel::MEL_STEADY_S, frame_s));
    s_.last = -1;
    s_.pitch = -1;
    s_.centre_at = s_.rest_at = s_.note_centre_at = -1;
    s_.rival = 1.0f;
    s_.exact_ok = ok;
}

float Melody::mid_f(int j) const { return std::ldexp(static_cast<float>(s_.mid[j]), -56); }  // exact scaling

float Melody::pitch() const { return s_.pitch < 0 ? kNaN : mid_f(s_.pitch); }

float Melody::lo_midi() const { return mid_f(0); }

void Melody::parts_of(const float* spec, int j, float* parts) const {
    // np.interp(cand x h, rfftfreq, spec): linear between the bins either side
    for (int h = 0; h < kMelPartials; ++h) {
        const float pos = s_.cand_bins[j] * static_cast<float>(h + 1);
        const int k = static_cast<int>(pos);
        const float frac = pos - static_cast<float>(k);
        parts[h] = k + 1 < kPitchBins ? spec[k] + (spec[k + 1] - spec[k]) * frac : spec[kPitchBins - 1];
    }
}

bool Melody::scores(const PitchSpectrum& spectrum) {
    if (spectrum.rms_db() < mel::MEL_FLOOR_DB) return false;
    const float* spec = spectrum.spectrum();
    float top = 0.0f;
    for (int j = 0; j < s_.count; ++j) {
        float parts[kMelPartials];
        parts_of(spec, j, parts);
        float sc = 0.0f;
        for (int h = 0; h < kMelPartials; ++h) sc += parts[h] * mel::MEL_PARTIALS[h];
        s_.scores[j] = sc;
        top = std::fmax(top, sc);
    }
    return top > 0.0f;
}

int Melody::octave(int at, int semitones) const {
    const int mid = at + semitones * mel::MEL_GRID;
    const int lo = mid - mel::MEL_GRID / 2, hi = mid + mel::MEL_GRID / 2 + 1;
    if (lo < 0 || hi > s_.count) return -1;
    int best = lo;
    for (int j = lo + 1; j < hi; ++j) {
        if (s_.scores[j] > s_.scores[best]) best = j;
    }
    return best;
}

int64_t Melody::dist(int a, int b) const {  // |pitch a - pitch b| as the Python's double (exact: Sterbenz), x 2^56
    const int64_t d = s_.mid[a] - s_.mid[b];
    return d < 0 ? -d : d;
}

int Melody::choose(const float* spec) {
    const float* sc = s_.scores;
    int best = 0;
    for (int j = 1; j < s_.count; ++j) {
        if (sc[j] > sc[best]) best = j;  // np.argmax: the first of equals
    }
    if (s_.last < 0) {  // a line starts: the octave above if this is it read low
        const int up = octave(best, 12);
        if (up >= 0) {
            float parts[kMelPartials];
            parts_of(spec, best, parts);
            const float odd = parts[0] + parts[2] + parts[4];   // _parts[best, 0:6:2]
            const float even = parts[1] + parts[3] + parts[5];  // _parts[best, 1:6:2]
            if (odd < mel::MEL_ODD_SHARE * even) best = up;
        }
    } else {
        // near: the candidates within MEL_NEAR of the line (none further than the nominal reach plus a step)
        const int reach = static_cast<int>(mel::MEL_NEAR * static_cast<float>(mel::MEL_GRID)) + 2;
        int k = -1;
        for (int j = std::max(0, s_.last - reach); j <= std::min(s_.count - 1, s_.last + reach); ++j) {
            if (dist(j, s_.last) <= s_.near_u && (k < 0 || sc[j] > sc[k])) k = j;
        }
        if (k >= 0 && sc[k] >= mel::MEL_STICK * sc[best]) {
            best = k;  // the line keeps its voice
        } else {       // a new note: in the octave nearest the line, if it scores close there
            const int first = best;
            int pick = first;
            for (int r : {-24, -12, 12, 24}) {
                const int j = octave(first, r);
                if (j >= 0 && sc[j] >= mel::MEL_OCTAVE_SHARE * sc[first] && dist(j, s_.last) < dist(pick, s_.last)) {
                    pick = j;  // min(): the first of equals
                }
            }
            best = pick;
        }
    }
    // the best rival: a candidate not of the pitch's own ladder (MEL_KIN), as a share of its score
    float rival = -1.0f;
    for (int j = 0; j < s_.count; ++j) {
        const int apart = j - best;
        bool kin = false;
        for (int r = 0; r < kMelKin && !kin; ++r) {
            const int off = apart - static_cast<int>(std::lround(mel::MEL_KIN[r])) * mel::MEL_GRID;
            if (off > -s_.kin_steps && off < s_.kin_steps) {
                kin = true;
            } else if (off == -s_.kin_steps) {
                kin = ((s_.kin_edge[best] >> (2 * r)) & 1) != 0;
            } else if (off == s_.kin_steps) {
                kin = ((s_.kin_edge[best] >> (2 * r + 1)) & 1) != 0;
            }
        }
        if (!kin) rival = std::fmax(rival, sc[j]);
    }
    s_.rival = rival < 0.0f ? 0.0f : std::fmin(1.0f, rival / sc[best]);
    if (s_.n_levels == s_.hold) {
        std::memmove(s_.levels, s_.levels + 1, static_cast<size_t>(s_.hold - 1) * sizeof(float));
        --s_.n_levels;
    }
    s_.levels[s_.n_levels++] = 20.0f * std::log10(sc[best] + 1e-12f);
    return best;
}

Lead Melody::step(const PitchSpectrum& spec, float dt) {
    if (!scores(spec)) {
        s_.pitch = -1;
        s_.rival = 1.0f;
        s_.n_levels = 0;
    } else {
        s_.pitch = choose(spec.spectrum());
    }
    const float clear = std::fmin(
        1.0f, std::fmax(0.0f, (mel::MEL_RIVAL_NONE - s_.rival) / (mel::MEL_RIVAL_NONE - mel::MEL_RIVAL_FULL)));
    bool held = false;
    const int p = s_.pitch;
    if (p >= 0 && s_.last >= 0 && dist(p, s_.last) <= s_.join_u) {
        s_.last = p;  // the line carries on: a slide is followed as it goes
        s_.n_run = 0;
        held = true;
        if (s_.n_recent == s_.steady) {
            std::memmove(s_.recent, s_.recent + 1, static_cast<size_t>(s_.steady - 1) * sizeof(int));
            --s_.n_recent;
        }
        s_.recent[s_.n_recent++] = p;
        if (s_.has_rest && s_.n_recent == s_.steady) {
            int lo = s_.recent[0], hi = s_.recent[0];
            for (int i = 1; i < s_.n_recent; ++i) {
                if (s_.mid[s_.recent[i]] < s_.mid[lo]) lo = s_.recent[i];
                if (s_.mid[s_.recent[i]] > s_.mid[hi]) hi = s_.recent[i];
            }
            if (dist(hi, lo) <= s_.steady_u) {  // np.ptp(recent) <= MEL_STEADY: settled, the bend lets go
                if (p != s_.rest_at) {  // (pitch - rest) x k is exactly 0 when the rest is this very pitch
                    s_.rest += (mid_f(p) - s_.rest) * ease(dt, mel::MEL_RELAX_S);
                    s_.rest_at = -1;
                }
            }
        }
    } else if (p >= 0) {
        if (s_.n_run > 0 && dist(p, s_.run[s_.n_run - 1]) > s_.join_u) s_.n_run = 0;
        if (s_.n_run < kMelMaxRun) s_.run[s_.n_run++] = p;
        if (s_.n_run >= s_.hold) {  // a new note
            new_note(s_.run[0]);
            const int keep = std::min(s_.n_run, s_.steady);  // deque(run, maxlen=steady)
            std::memcpy(s_.recent, s_.run + (s_.n_run - keep), static_cast<size_t>(keep) * sizeof(int));
            s_.n_recent = keep;
            s_.last = s_.run[s_.n_run - 1];
            s_.n_run = 0;
            held = true;
            ++s_.notes;
        }
    } else {
        s_.n_run = 0;
        if (s_.weight < 0.05f) s_.last = -1;  // a breath keeps the line; silence ends it
    }
    if (held && s_.last >= 0) {
        const float last = mid_f(s_.last);
        if (!s_.has_centre) {
            s_.centre = last;
            s_.centre_at = s_.last;
            s_.has_centre = true;
        }
        if (clear != 0.0f && s_.last != s_.centre_at) {  // else the step is exactly 0 and the centre stays a grid pitch
            s_.centre += (last - s_.centre) * ease(dt, mel::MEL_CENTRE_TAU_S) * clear;
            s_.centre_at = -1;
        }
        s_.since_note += dt * clear;
    }
    bool sounding = true;
    if (s_.n_levels >= 2) {
        float top = s_.levels[0];
        for (int i = 1; i < s_.n_levels; ++i) top = std::fmax(top, s_.levels[i]);
        sounding = top - s_.levels[s_.n_levels - 1] <= mel::MEL_DECAY_DB;
    }
    const float target = held && sounding ? clear : 0.0f;
    const float tau = held && sounding ? mel::MEL_RISE_S : mel::MEL_FADE_S;
    s_.weight += (target - s_.weight) * ease(dt, tau);
    Lead out;
    out.weight = s_.weight;
    if (s_.last >= 0 && s_.has_centre && s_.has_rest && s_.has_note_centre) {
        const float last = mid_f(s_.last);
        out.sway = s_.centre_at >= 0 ? fold_exact(s_.last, s_.centre_at) : fold(last - s_.centre);
        out.note = s_.rest_at >= 0 && s_.note_centre_at >= 0 ? fold_exact(s_.rest_at, s_.note_centre_at)
                                                              : fold(s_.rest - s_.note_centre);
        out.bend = std::fmin(mel::MEL_BEND_RANGE, std::fmax(-mel::MEL_BEND_RANGE, last - s_.rest));
    }
    s_.lead = out;
    return out;
}

float Melody::fold(float apart) {  // melody._fold
    while (apart > mel::MEL_MAX_STEP) apart -= 12.0f;
    while (apart < -mel::MEL_MAX_STEP) apart += 12.0f;
    return std::fmin(mel::MEL_RANGE, std::fmax(-mel::MEL_RANGE, apart));
}

// _fold(pitch a - pitch b) for two grid pitches, as the Python's doubles (a centre that has not moved off the grid can sit
// exactly MEL_MAX_STEP from the line, where float32 would fold the other way). Every step is exact in float64 too:
// the difference is a multiple of 2^-47 under 33 in magnitude, and so is it minus 12.
float Melody::fold_exact(int a, int b) const {
    int64_t apart = s_.mid[a] - s_.mid[b];
    const int64_t octave = int64_t{12} << 56;
    while (apart > s_.max_step_u) apart -= octave;
    while (apart < -s_.max_step_u) apart += octave;
    return std::fmin(mel::MEL_RANGE, std::fmax(-mel::MEL_RANGE, std::ldexp(static_cast<float>(apart), -56)));
}

void Melody::new_note(int start) {
    // the note centre takes in where the note just held rested, for as long as it led; the new one rests at `start`
    if (!s_.has_note_centre || !s_.has_rest) {
        s_.note_centre = mid_f(start);
        s_.note_centre_at = start;
        s_.has_note_centre = true;
    } else {
        const float k = ease(s_.since_note, mel::MEL_CENTRE_TAU_S);
        const bool same = s_.rest_at >= 0 && s_.rest_at == s_.note_centre_at;
        if (k != 0.0f && !same) {  // else the step is exactly 0 (no time led, or already there)
            s_.note_centre += (s_.rest - s_.note_centre) * k;
            s_.note_centre_at = -1;
        }
    }
    s_.rest = mid_f(start);
    s_.rest_at = start;
    s_.has_rest = true;
    s_.since_note = 0.0f;
}

}  // namespace prph
