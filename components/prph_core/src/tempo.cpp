// prph::TempoTracker -- see tempo.h. Reproduces tempo.TempoTracker.step / _recompute and the helpers it calls, in the
// Python's order; the pair arrays (_pairs) are never built: each pass walks the onset pairs i < j itself.
#include "prph/tempo.h"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>

#include "prph_constants.h"

namespace prph {

namespace {

using namespace prph::tempo;

constexpr int kRingMask = kTempoOnsetCap - 1;
constexpr float kNegInf = -std::numeric_limits<float>::infinity();

// Inline literals of tempo.py (not module constants, so not in prph_constants.h):
constexpr float kSecondsPerMinute = 60.0f;   // 60.0 / found, 60.0 / half, 60.0 / (idx * HIST_BIN_S)
constexpr float kMultTolS = 0.02f;           // _multiples / _supporters: max(0.02, 0.04 * k * period)
constexpr float kMultTolRel = 0.04f;
constexpr float kCombSide = 0.5f;            // _pick_lag: score = smooth + 0.5 * at_double + 0.5 * at_half
constexpr float kSmoothTap = 1.0f / 3.0f;    // np.convolve(hist, np.ones(3) / 3.0, mode="same")
constexpr float kOctaveUp = 2.0f;            // the octave ratios (0.5, 2.0) and _fold's * 2.0 / / 2.0
constexpr float kOctaveDown = 0.5f;

// Exact time arithmetic: a float time t >= 2^-7 s is an integer number of 2^-30 s (its ulp is at least that), so
// t * 2^30 is exact and differences of such counts are exact. 2^30 is a representation, not a tuning constant.
constexpr float kTickScale = 1073741824.0f;  // 2^30
constexpr int kTickShift = 30;
constexpr int64_t ticks_of(float t) { return static_cast<int64_t>(t * kTickScale); }

// The decimal grid in integers. HIST_BIN_S is 1/100 s; the octave rule halves a bin (1/200 s, the unit `g` of every grid
// period below); the tolerance 0.04 * k * period of such a period is k * g / 5000 s. So 1/5000 s is the unit in which
// every grid comparison of the Python is an integer: 0.02 s = 100, CONF_TOL_S = 150, LAG_MIN_S = 1250, LAG_MAX_S = 7500.
constexpr int round_pos(float x) { return static_cast<int>(x + 0.5f); }
constexpr int kBinsPerS = round_pos(1.0f / HIST_BIN_S);             // 100
constexpr int kHalfBinsPerS = 2 * kBinsPerS;                        // 200: g = 1 is 5 ms
constexpr int kRelDen = round_pos(1.0f / kMultTolRel);              // 25
constexpr int kUnitsPerS = kHalfBinsPerS * kRelDen;                 // 5000
constexpr int kUnitsPerG = kRelDen;                                 // 25 units in one half-bin
constexpr int kTolAbsU = round_pos(kMultTolS * kUnitsPerS);         // 100
constexpr int kConfTolU = round_pos(CONF_TOL_S * kUnitsPerS);       // 150
constexpr int kLagMinU = round_pos(LAG_MIN_S * kUnitsPerS);         // 1250
constexpr int kLagMaxU = round_pos(LAG_MAX_S * kUnitsPerS);         // 7500

constexpr float abs_c(float x) { return x < 0.0f ? -x : x; }
static_assert(abs_c(HIST_BIN_S * static_cast<float>(kBinsPerS) - 1.0f) < 1e-5f, "HIST_BIN_S must be 1/integer");
static_assert(abs_c(kMultTolRel * static_cast<float>(kRelDen) - 1.0f) < 1e-5f, "0.04 must be 1/integer");
static_assert(abs_c(kMultTolS * static_cast<float>(kUnitsPerS) - static_cast<float>(kTolAbsU)) < 1e-3f, "0.02 s on the grid");
static_assert(abs_c(CONF_TOL_S * static_cast<float>(kUnitsPerS) - static_cast<float>(kConfTolU)) < 1e-3f, "CONF_TOL_S on the grid");
static_assert(abs_c(LAG_MIN_S * static_cast<float>(kUnitsPerS) - static_cast<float>(kLagMinU)) < 1e-3f, "LAG_MIN_S on the grid");
static_assert(abs_c(LAG_MAX_S * static_cast<float>(kUnitsPerS) - static_cast<float>(kLagMaxU)) < 1e-3f, "LAG_MAX_S on the grid");

// The spans compared against time differences; all are exact binary fractions (checked by the round trip).
constexpr int64_t kWindowT = ticks_of(WINDOW_S);
constexpr int64_t kRecomputeT = ticks_of(RECOMPUTE_S);
constexpr int64_t kUnknownT = ticks_of(UNKNOWN_AFTER_S);
constexpr int64_t kHoldT = ticks_of(JUMP_HOLD_S);
constexpr int64_t kClearHoldT = ticks_of(JUMP_CLEAR_HOLD_S);
constexpr int64_t kPriorAfterT = ticks_of(PRIOR_AFTER_S);
constexpr int64_t kSparseSpanT = ticks_of(PRIOR_SPARSE_SPAN_S);
constexpr int64_t kLagMinT = ticks_of(LAG_MIN_S);
constexpr int64_t kLagMaxT = ticks_of(LAG_MAX_S);
constexpr int64_t kBlendVoteT = ticks_of(BLEND_VOTE_S);
constexpr bool exact_ticks(float c) { return static_cast<float>(ticks_of(c)) == c * kTickScale; }
static_assert(exact_ticks(WINDOW_S) && exact_ticks(RECOMPUTE_S) && exact_ticks(UNKNOWN_AFTER_S) && exact_ticks(JUMP_HOLD_S) &&
                  exact_ticks(JUMP_CLEAR_HOLD_S) && exact_ticks(PRIOR_AFTER_S) && exact_ticks(PRIOR_SPARSE_SPAN_S) &&
                  exact_ticks(LAG_MIN_S) && exact_ticks(LAG_MAX_S) && exact_ticks(BLEND_VOTE_S),
              "every span compared against a time difference must be a binary fraction (as the Python's float64 has it)");

// Python: lo, hi = int(LAG_MIN_S / HIST_BIN_S), int(LAG_MAX_S / HIST_BIN_S); bins = int(LAG_MAX_S / HIST_BIN_S) + 2.
constexpr int kLo = kLagMinU / (kUnitsPerS / kBinsPerS);             // 25
constexpr int kHi = kLagMaxU / (kUnitsPerS / kBinsPerS);             // 150
static_assert(kHi + 2 == kTempoHistBins, "kTempoHistBins = int(LAG_MAX_S / HIST_BIN_S) + 2");

constexpr float kFoldLo = BPM_MIN * (1.0f - FOLD_SLACK);
constexpr float kFoldHi = BPM_MAX * (1.0f + FOLD_SLACK);

inline bool in_range(float bpm) { return kFoldLo <= bpm && bpm <= kFoldHi; }

inline float fold(float bpm) {
    while (bpm < kFoldLo) bpm *= kOctaveUp;
    while (bpm > kFoldHi) bpm /= kOctaveUp;
    return bpm;
}

// TempoTracker._octave: +1 for twice the reading, -1 for half, 0 for the same or a tempo that does not line up with it.
inline int vote_octave(float ratio) {
    if (std::fabs(ratio / kOctaveUp - 1.0f) < JUMP_NEAR) return 1;
    return std::fabs(ratio * kOctaveUp - 1.0f) < JUMP_NEAR ? -1 : 0;
}

// The Python's votes are a deque trimmed to BLEND_VOTE_S each frame, one push a recompute (RECOMPUTE_S): the ring holds
// them all, with room for the push before the frame's trim.
static_assert(static_cast<int>(BLEND_VOTE_S / RECOMPUTE_S) + 2 <= kTempoVoteCap, "kTempoVoteCap holds the votes of BLEND_VOTE_S");

inline float grid_s(int g) { return static_cast<float>(g) / static_cast<float>(kHalfBinsPerS); }   // g / 200 s, rounded once

inline int64_t abs64(int64_t x) { return x < 0 ? -x : x; }

// numpy.median of a small float array (sorts it in place).
float median_small(float* v, int n) {
    for (int i = 1; i < n; ++i) {
        const float x = v[i];
        int j = i;
        while (j > 0 && v[j - 1] > x) {
            v[j] = v[j - 1];
            --j;
        }
        v[j] = x;
    }
    const int h = n / 2;
    return (n & 1) ? v[h] : (v[h - 1] + v[h]) * 0.5f;
}

}  // namespace

void TempoTracker::init(TempoClock* clock, bool blend) {
    s_ = TempoState{};   // zeroes everything; the clock outputs take TempoClockOut's defaults
    s_.last_onset = kNegInf;
    s_.blend = blend;
    clock_ = clock;
}

void TempoTracker::rebase(float shift) {
    TempoState& s = s_;
    for (float& t : s.on_t) t -= shift;
    s.rival_since -= shift;
    s.now -= shift;
    s.low_since -= shift;
    s.known_since -= shift;
    s.next_from -= shift;
    s.last_onset -= shift;  // -inf stays -inf
    for (float& t : s.vote_t) t -= shift;
}

void TempoTracker::step(float onset_strength, float now, bool has_onset_time, float onset_time, float rise_db) {
    TempoState& s = s_;
    if (onset_strength > 0.0f) {
        const float t = has_onset_time ? onset_time : now;
        if (s.on_n == kTempoOnsetCap) {   // cannot happen at MIN_IOI_S; never write past the ring
            s.on_head = (s.on_head + 1) & kRingMask;
            --s.on_n;
        }
        const int slot = (s.on_head + s.on_n) & kRingMask;
        s.on_t[slot] = t;
        s.on_s[slot] = onset_strength;
        s.on_r[slot] = rise_db;
        ++s.on_n;
        s.last_onset = t;
    }
    // while onsets[0].t < now - WINDOW_S: popleft  (the same for _rises: one ring)
    const int64_t now_t = ticks_of(now);
    while (s.on_n > 0 && now_t - ticks_of(s.on_t[s.on_head]) > kWindowT) {
        s.on_head = (s.on_head + 1) & kRingMask;
        --s.on_n;
    }
    s.now = now;
    s.recomputed = false;
    s.decision = TempoDecision::kNone;
    if (now_t - ticks_of(s.next_from) >= kRecomputeT) {   // now >= self._next, _next = last recompute + RECOMPUTE_S
        s.next_from = now;
        s.recomputed = true;
        s.exact_ties = 0;
        recompute();
    }
    forget_if_unsure();
    if (clock_ != nullptr) {
        const TempoClockIn in{s.bpm, now, onset_strength, has_onset_time, onset_time, s.last_onset};
        clock_->step(in, s.clock);
    }
    if (s.blend) {
        // while votes and (votes[0].t < now - BLEND_VOTE_S or bpm <= 0): popleft
        while (s.vote_n > 0 && (now_t - ticks_of(s.vote_t[s.vote_head]) > kBlendVoteT || s.bpm <= 0.0f)) {
            s.vote_head = (s.vote_head + 1) % kTempoVoteCap;
            --s.vote_n;
        }
        int ups = 0, downs = 0;
        for (int i = 0; i < s.vote_n; ++i) {
            const int v = s.vote_v[(s.vote_head + i) % kTempoVoteCap];
            ups += v == 1;
            downs += v == -1;
        }
        const float n = static_cast<float>(s.vote_n);
        s.up = s.vote_n > 0 ? static_cast<float>(ups) / n : 0.0f;
        s.down = s.vote_n > 0 ? static_cast<float>(downs) / n : 0.0f;
    }
}

void TempoTracker::forget_if_unsure() {
    TempoState& s = s_;
    if (s.confidence >= TEMPO_CONF_MIN || s.bpm <= 0.0f) {
        s.low_set = false;
    } else if (!s.low_set) {
        s.low_set = true;
        s.low_since = s.now;
    } else if (ticks_of(s.now) - ticks_of(s.low_since) >= kUnknownT) {
        s.bpm = 0.0f;
        s.lag = 0.0f;
        s.rival = 0.0f;
        s.low_set = false;
    }
}

void TempoTracker::recompute() {
    TempoState& s = s_;
    const int n = s.on_n;
    if (n < MIN_ONSETS) {   // the pulse is off: `not enough and not pulse`
        s.confidence *= CONF_DECAY;
        s.decision = TempoDecision::kDecay;
        return;
    }
    for (int i = 0; i < n; ++i) {
        const int slot = (s.on_head + i) & kRingMask;
        s.ts[i] = s.on_t[slot];
        s.ss[i] = s.on_s[slot];
        s.ticks[i] = ticks_of(s.on_t[slot]);
    }
    // _pairs: every i < j with LAG_MIN_S <= lag <= LAG_MAX_S, weight ss[i] * ss[j]; straight into the histogram:
    // np.bincount((lag / HIST_BIN_S).astype(int), weights=weight)
    std::memset(s.hist, 0, sizeof(s.hist));
    float total = 0.0f;
    int pairs = 0;
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            const int64_t d = s.ticks[j] - s.ticks[i];
            if (d < kLagMinT || d > kLagMaxT) continue;
            const float w = s.ss[i] * s.ss[j];
            s.hist[(static_cast<int64_t>(kBinsPerS) * d) >> kTickShift] += w;
            total += w;
            ++pairs;
        }
    }
    if (pairs == 0) {
        s.confidence *= CONF_DECAY;
        s.decision = TempoDecision::kDecay;
        return;
    }
    s.sparse = beats_missing();
    const bool held = s.bpm > 0.0f && ticks_of(s.now) - ticks_of(s.known_since) >= kPriorAfterT;
    const float span = s.ts[n - 1] - s.ts[0];
    const float sigma = (s.confidence >= TEMPO_CONF_MIN && !s.sparse) ? PRIOR_SIGMA_OCT : PRIOR_SIGMA_UNSURE_OCT;
    Pick pick = pick_lag(span, held ? s.bpm : 0.0f, sigma, soft_notes_articulated());
    float found = pick.found;
    const float mass = pick.mass;
    const float confidence = mass / total;
    float bpm = fold(kSecondsPerMinute / found);
    if (s.blend && s.bpm > 0.0f) {   // self._votes.append((self._now, self._octave(bpm / self.bpm)))
        if (s.vote_n == kTempoVoteCap) {   // cannot happen (see the static_assert); never write past the ring
            s.vote_head = (s.vote_head + 1) % kTempoVoteCap;
            --s.vote_n;
        }
        const int slot = (s.vote_head + s.vote_n) % kTempoVoteCap;
        s.vote_t[slot] = s.now;
        s.vote_v[slot] = static_cast<int8_t>(vote_octave(bpm / s.bpm));
        ++s.vote_n;
    }
    if (s.bpm <= 0.0f) s.known_since = s.now;
    if (s.bpm <= 0.0f || std::fabs(bpm / s.bpm - 1.0f) < JUMP_NEAR) {
        s.decision = s.bpm > 0.0f ? TempoDecision::kNear : TempoDecision::kTake;
        if (s.bpm > 0.0f) bpm = s.bpm + (bpm - s.bpm) * EMA_NEAR;
        if (s.lag > 0.0f && std::fabs(found / s.lag - 1.0f) < JUMP_NEAR) found = s.lag + (found - s.lag) * EMA_NEAR;
        s.bpm = bpm;
        s.lag = found;
        s.confidence = confidence;
        return;
    }
    const bool octave = std::fabs(bpm / s.bpm / kOctaveDown - 1.0f) < JUMP_NEAR || std::fabs(bpm / s.bpm / kOctaveUp - 1.0f) < JUMP_NEAR;
    const float current = multiples_mass(s.lag);
    if (!octave && mass <= current) {
        s.rival = 0.0f;
        s.decision = TempoDecision::kStands;
        return;
    }
    if (s.rival <= 0.0f || std::fabs(bpm / s.rival - 1.0f) >= JUMP_NEAR) {
        s.rival = bpm;
        s.rival_since = s.now;
    }
    const int64_t hold = (!octave && mass >= JUMP_CLEAR * current) ? kClearHoldT : kHoldT;
    if (supporters(found) < JUMP_MIN_SUPPORT) {
        s.decision = TempoDecision::kUnsupported;
        return;
    }
    if (ticks_of(s.now) - ticks_of(s.rival_since) >= hold) {
        if (s.blend) {   // the votes were counted against the old reading (2: four times or a quarter)
            const int shift = vote_octave(bpm / s.bpm);
            if (shift == 0) {
                s.vote_n = 0;
            } else {
                for (int i = 0; i < s.vote_n; ++i) {
                    int8_t& v = s.vote_v[(s.vote_head + i) % kTempoVoteCap];
                    const int d = v - shift;
                    v = static_cast<int8_t>(v != 2 && std::abs(d) <= 1 ? d : 2);
                }
            }
        }
        s.bpm = bpm;
        s.lag = found;
        s.confidence = confidence;
        s.rival = 0.0f;
        s.decision = TempoDecision::kJump;
        return;
    }
    s.decision = TempoDecision::kHolding;
}

// _beats_missing(np.diff(ts[ts >= now - PRIOR_SPARSE_SPAN_S]))
bool TempoTracker::beats_missing() const {
    const TempoState& s = s_;
    const int n = s.on_n;
    if (s.lag <= 0.0f) return false;
    const int64_t now_t = ticks_of(s.now);
    int first = 0;
    while (first < n && now_t - s.ticks[first] > kSparseSpanT) ++first;
    const int gaps = n - 1 - first;
    if (gaps < 2) return false;
    auto share = [&](float period) {
        const float tol = CONF_TOL_S > JUMP_NEAR * period ? CONF_TOL_S : JUMP_NEAR * period;
        int hit = 0;
        for (int i = first; i + 1 < n; ++i) {
            if (std::fabs((s.ts[i + 1] - s.ts[i]) - period) <= tol) ++hit;
        }
        return static_cast<float>(hit) / static_cast<float>(gaps);
    };
    return share(s.lag) < PRIOR_SPARSE && share(kOctaveUp * s.lag) >= PRIOR_SPARSE_TWO;
}

// sorted((s, r) for _, s, r in rises if isfinite(r)); the softer half's median rise >= ARTIC_DB
bool TempoTracker::soft_notes_articulated() const {
    const TempoState& s = s_;
    float ks[kTempoOnsetCap], kr[kTempoOnsetCap];
    int m = 0;
    for (int i = 0; i < s.on_n; ++i) {
        const int slot = (s.on_head + i) & kRingMask;
        const float r = s.on_r[slot];
        if (!std::isfinite(r)) continue;
        const float st = s.on_s[slot];
        int j = m;   // insertion sort on (strength, rise), as Python orders the tuples
        while (j > 0 && (ks[j - 1] > st || (ks[j - 1] == st && kr[j - 1] > r))) {
            ks[j] = ks[j - 1];
            kr[j] = kr[j - 1];
            --j;
        }
        ks[j] = st;
        kr[j] = r;
        ++m;
    }
    if (m < ARTIC_MIN) return false;
    return median_small(kr, m / 2) >= ARTIC_DB;
}

TempoTracker::Pick TempoTracker::pick_lag(float span, float around, float sigma, bool articulated) {
    TempoState& s = s_;
    float* h = s.hist;
    // smooth = np.convolve(hist, ones(3) / 3, "same"), in place
    float prev = 0.0f;
    for (int i = 0; i < kTempoHistBins; ++i) {
        const float cur = h[i];
        const float next = i + 1 < kTempoHistBins ? h[i + 1] : 0.0f;
        h[i] = prev * kSmoothTap + cur * kSmoothTap + next * kSmoothTap;
        prev = cur;
    }
    // score = smooth + 0.5 * interp(2 i, idx, smooth, right=0) + 0.5 * interp(i / 2, idx, smooth)
    auto score = [h](int i) {
        const float at_double = 2 * i <= kTempoHistBins - 1 ? h[2 * i] : 0.0f;
        const int j = i / 2;
        const float at_half = (i & 1) ? (h[j + 1] - h[j]) * 0.5f + h[j] : h[j];
        return h[i] + kCombSide * at_double + kCombSide * at_half;
    };
    if (around > 0.0f) {
        int best = kLo;
        float best_v = -1.0f;
        for (int i = kLo; i <= kHi; ++i) {
            float b = kSecondsPerMinute / (static_cast<float>(i) / static_cast<float>(kBinsPerS));
            b = b * std::exp2(std::ceil(std::log2(std::fmax(kFoldLo / b, 1.0f))));
            b = b / std::exp2(std::ceil(std::log2(std::fmax(b / kFoldHi, 1.0f))));
            const float z = std::log2(b / around) / sigma;
            const float v = score(i) * std::exp(-0.5f * z * z);
            if (v > best_v) {   // np.argmax: the first of equal maxima
                best_v = v;
                best = i;
            }
        }
        return multiples_grid(2 * best);
    }
    int best = kLo;
    float best_v = score(kLo);
    for (int i = kLo + 1; i <= kHi; ++i) {
        const float v = score(i);
        if (v > best_v) {
            best_v = v;
            best = i;
        }
    }
    const int g = 2 * best;      // period = best * HIST_BIN_S
    const int half = best;       // period / 2
    const int fast = (half * kUnitsPerG >= kLagMinU && in_range(kSecondsPerMinute / grid_s(half))) ? half : g;
    return multiples_grid(beat_not_eighth(fast, span, articulated));
}

// _beat_not_eighth on the grid period g (units of 5 ms); returns g or its double.
int TempoTracker::beat_not_eighth(int g, float span, bool articulated) {
    TempoState& s = s_;
    const int dbl = 2 * g;
    if (dbl * kUnitsPerG > kLagMaxU) return g;
    if (!(in_range(kSecondsPerMinute / grid_s(g)) && in_range(kSecondsPerMinute / grid_s(dbl)))) return g;
    // mass(centre) = weight[|lag - centre| <= CONF_TOL_S].sum() * span / max(span - centre, centre), both centres in one pass
    const int64_t c1 = static_cast<int64_t>(g * kUnitsPerG) << kTickShift;
    const int64_t c2 = static_cast<int64_t>(dbl * kUnitsPerG) << kTickShift;
    const int64_t tol = static_cast<int64_t>(kConfTolU) << kTickShift;
    float m1 = 0.0f, m2 = 0.0f;
    const int n = s.on_n;
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            const int64_t d = s.ticks[j] - s.ticks[i];
            if (d < kLagMinT || d > kLagMaxT) continue;
            const int64_t x = static_cast<int64_t>(kUnitsPerS) * d;
            const int64_t e1 = abs64(x - c1), e2 = abs64(x - c2);
            const float w = s.ss[i] * s.ss[j];
            if (e1 <= tol) m1 += w;
            if (e2 <= tol) m2 += w;
            s.exact_ties += (e1 == tol) + (e2 == tol);
        }
    }
    const float p1 = grid_s(g), p2 = grid_s(dbl);
    m1 = m1 * span / (span - p1 > p1 ? span - p1 : p1);
    m2 = m2 * span / (span - p2 > p2 ? span - p2 : p2);
    return m2 >= (articulated ? ARTIC_OCTAVE_SLOW : OCTAVE_SLOW) * m1 ? dbl : g;
}

// _multiples(lag, weight, period) for a grid period g (units of 5 ms): the refined period and the pair mass on its multiples.
TempoTracker::Pick TempoTracker::multiples_grid(int g) {
    TempoState& s = s_;
    const int kmax = kLagMaxU / (g * kUnitsPerG);   // int(LAG_MAX_S / period)
    float votes = 0.0f, mass = 0.0f;
    const int n = s.on_n;
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            const int64_t d = s.ticks[j] - s.ticks[i];
            if (d < kLagMinT || d > kLagMaxT) continue;
            const int64_t x = static_cast<int64_t>(kUnitsPerS) * d;
            const float w = s.ss[i] * s.ss[j];
            const float lag = s.ts[j] - s.ts[i];
            for (int k = 1; k <= kmax; ++k) {
                // |lag - k P| <= max(0.02, 0.04 k P), P = g / 200 s: |5000 lag - 25 k g| <= max(100, k g) in 1/5000 s
                const int64_t e = abs64(x - (static_cast<int64_t>(k * g * kUnitsPerG) << kTickShift));
                const int tol_u = kTolAbsU > k * g ? kTolAbsU : k * g;
                const int64_t tol = static_cast<int64_t>(tol_u) << kTickShift;
                if (e <= tol) {
                    votes += w * lag / static_cast<float>(k);
                    mass += w;
                }
                s.exact_ties += (e == tol);
            }
        }
    }
    return Pick{mass > 0.0f ? votes / mass : grid_s(g), mass};
}

// _multiples(lag, weight, self._lag)[1]: the mass on the multiples of the reading's own (refined, float) period.
float TempoTracker::multiples_mass(float period) const {
    const TempoState& s = s_;
    const int kmax = static_cast<int>(LAG_MAX_S / period);
    float mass = 0.0f;
    const int n = s.on_n;
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            const int64_t d = s.ticks[j] - s.ticks[i];
            if (d < kLagMinT || d > kLagMaxT) continue;
            const float lag = s.ts[j] - s.ts[i];
            const float w = s.ss[i] * s.ss[j];
            for (int k = 1; k <= kmax; ++k) {
                const float kp = static_cast<float>(k) * period;
                const float tol = kMultTolS > kMultTolRel * kp ? kMultTolS : kMultTolRel * kp;
                if (std::fabs(lag - kp) <= tol) mass += w;
            }
        }
    }
    return mass;
}

// _supporters(ts, period): onsets standing a multiple of `period` (within _multiples' tolerance) from another.
int TempoTracker::supporters(float period) const {
    const TempoState& s = s_;
    const int n = s.on_n;
    if (n < 2) return 0;
    const int kmax = static_cast<int>(LAG_MAX_S / period);
    int backed = 0;
    for (int i = 0; i < n; ++i) {
        bool b = false;
        for (int k = 1; k <= kmax && !b; ++k) {
            const float kp = static_cast<float>(k) * period;
            const float tol = kMultTolS > kMultTolRel * kp ? kMultTolS : kMultTolRel * kp;
            for (int j = 0; j < n && !b; ++j) {
                if (std::fabs(std::fabs(s.ts[i] - s.ts[j]) - kp) <= tol) b = true;
            }
        }
        backed += b;
    }
    return backed;
}

}  // namespace prph
