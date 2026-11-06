// Port of prph_strk/harmony.py (reproduce, do not improve). Comments name the Python it mirrors.
#include "prph/harmony.h"

#include <cmath>

#include "prph_constants.h"

namespace prph {

namespace {

namespace H = prph::harmony;

float ramp(float x, float lo, float hi) {                       // _ramp
    const float r = (x - lo) / (hi - lo);
    return std::fmin(1.0f, std::fmax(0.0f, r));
}

// The Python accumulates its timers in float64, where n steps of 0.04 s reach 0.6 s on the 15th step (and 0.16 on the
// 4th). The same sums in float32 land a hair under (15 x 0.04f = 0.59999996) and would fire a frame late, so every
// "timer >= threshold" test allows this much slack: float32 rounding of a 0.04 s step is ~1e-8 per addition, this is
// 1000x that and 4000x smaller than a 0.04 s step.
constexpr float kTimerEps = 1e-5f;

int mod12(int x) { return ((x % 12) + 12) % 12; }               // Python's % on a possibly negative int

float norm12(const float* v) {                                   // np.linalg.norm of a 12-vector
    float s = 0.0f;
    for (int i = 0; i < 12; ++i) s += v[i] * v[i];
    return std::sqrt(s);
}

}  // namespace

ColourTurns colour_turns(const Harmony& h) {
    // the signature's major tonic, on the circle of fifths
    const auto place = [](int pc, bool minor) { return (((minor ? (pc + 3) % 12 : pc)) * 7) % 12; };
    if (h.key.confidence <= 0.0f) return {0.0f, 0.0f, 0.0f};
    const int home = place(h.key.tonic, h.key.mode == 1);
    float shift = 0.0f;
    if (h.chord.root != H::NO_ROOT) {
        int fifths = mod12(place(h.chord.root, h.chord.quality == H::CHORD_TONES_min) - home + 6) - 6;
        fifths = fifths < -H::COLOUR_REACH_FIFTHS ? -H::COLOUR_REACH_FIFTHS : fifths;
        fifths = fifths > H::COLOUR_REACH_FIFTHS ? H::COLOUR_REACH_FIFTHS : fifths;
        shift = static_cast<float>(fifths) / 12.0f * ramp(h.chord.confidence, H::GATE_CHORD, H::FULL_CHORD);
    }
    return {static_cast<float>(home) / 12.0f, std::fmin(1.0f, h.key.confidence), shift};
}

void HarmonyTracker::init() {
    // _chord_templates: quality-major order, a seventh's flat seventh weighted CHORD_SEVENTH, rows unit length
    for (int q = 0; q < 3; ++q) {
        for (int root = 0; root < 12; ++root) {
            float* row = templates_[q * 12 + root];
            for (int i = 0; i < 12; ++i) row[i] = 0.0f;
            for (int t = 0; t < H::CHORD_TONES_len[q]; ++t) {
                const int interval = H::CHORD_TONES[q][t];
                row[(root + interval) % 12] = (q == H::CHORD_TONES_dom7 && interval == 10) ? H::CHORD_SEVENTH : 1.0f;
            }
            const float n = norm12(row);
            for (int i = 0; i < 12; ++i) row[i] = row[i] / n;
            bias_[q * 12 + root] = H::CHORD_PENALTY[q];
        }
    }
    // _key_profiles: Krumhansl-Kessler, rolled to the tonic, mean removed, unit length; majors then minors
    for (int mode = 0; mode < 2; ++mode) {
        const float* profile = mode == 0 ? H::KS_MAJOR : H::KS_MINOR;
        for (int tonic = 0; tonic < 12; ++tonic) {
            float* row = profiles_[mode * 12 + tonic];
            float mean = 0.0f;
            for (int i = 0; i < 12; ++i) {
                row[(i + tonic) % 12] = profile[i];             // np.roll(profile, tonic)
            }
            for (int i = 0; i < 12; ++i) mean += row[i];
            mean = mean / 12.0f;
            for (int i = 0; i < 12; ++i) row[i] = row[i] - mean;
            const float n = norm12(row);
            for (int i = 0; i < 12; ++i) row[i] = row[i] / n;
        }
    }
    reset();
}

void HarmonyTracker::reset() {
    for (int i = 0; i < 12; ++i) {
        quick_[i] = 0.0f;
        avg_[i] = 0.0f;
        recent_[i] = 0.0f;
    }
    cur_ = -1;
    cur_conf_ = 0.0f;
    cand_ = -1;
    cand_t_ = 0.0f;
    poor_t_ = 0.0f;
    age_ = 0.0f;
    key_ = -1;
    rival_ = -1;
    rival_t_ = 0.0f;
    key_conf_ = 0.0f;
    key_raw_ = 0.0f;
    tau_ = H::KEY_TAU_MAX_S;
    peak_ = 0.0f;
    since_key_ = 0.0f;
    silent_t_ = 0.0f;
}

Harmony HarmonyTracker::step(const float* chroma_now, float tonal, float dt) {
    float sum = 0.0f;
    for (int i = 0; i < 12; ++i) sum += chroma_now[i];
    if (sum <= H::SOUND_FLOOR) {
        silent_t_ += dt;
        poor(dt);
        cand_ = -1;
        if (silent_t_ >= H::KEY_RESET_S - kTimerEps && key_ >= 0) {
            reset();
            silent_t_ = H::KEY_RESET_S;
        }
        key_conf_ -= key_conf_ * std::fmin(1.0f, dt / H::KEY_CONF_TAU_S);
        return publish(tonal);
    }
    silent_t_ = 0.0f;
    chord(chroma_now, dt);
    age_ += dt;
    const float weight = ramp(tonal, 0.0f, H::FULL_TONAL);      // a non-tonal frame barely counts to the key
    const float rate = dt / std::fmax(dt, std::fmin(age_, tau_)) * weight;
    for (int i = 0; i < 12; ++i) avg_[i] += (chroma_now[i] - avg_[i]) * rate;
    const float rate_recent = dt / std::fmax(dt, std::fmin(age_, H::KEY_RECENT_S)) * weight;
    for (int i = 0; i < 12; ++i) recent_[i] += (chroma_now[i] - recent_[i]) * rate_recent;
    since_key_ += dt;
    if (since_key_ >= H::KEY_EVERY_S - kTimerEps) {
        since_key_ = 0.0f;
        update_key();
    }
    key_conf_ += (key_raw_ - key_conf_) * std::fmin(1.0f, dt / H::KEY_CONF_TAU_S);
    return publish(tonal);
}

void HarmonyTracker::poor(float dt) {
    poor_t_ += dt;
    if (poor_t_ >= H::CHORD_LOST_S - kTimerEps) {
        cur_ = -1;
        cur_conf_ = 0.0f;
    }
}

void HarmonyTracker::chord(const float* chroma_now, float dt) {
    const float k = std::fmin(1.0f, dt / H::CHORD_TAU_S);
    for (int i = 0; i < 12; ++i) quick_[i] += (chroma_now[i] - quick_[i]) * k;
    const float norm = std::fmax(norm12(quick_), H::SOUND_FLOOR);
    float unit[12];
    for (int i = 0; i < 12; ++i) unit[i] = quick_[i] / norm;
    float scores[HARMONY_CHORDS];
    int best = 0;
    for (int c = 0; c < HARMONY_CHORDS; ++c) {  // templates @ unit - bias; argmax keeps the first of a tie (within CHORD_TIE)
        float s = 0.0f;
        for (int i = 0; i < 12; ++i) s += templates_[c][i] * unit[i];
        scores[c] = s - bias_[c];
        if (scores[c] > scores[best] + H::CHORD_TIE) best = c;
    }
    if (ramp(scores[best], H::CHORD_FLOOR, H::CHORD_FULL) <= 0.0f) {    // nothing fits (noise, a clash)
        cand_ = -1;
        poor(dt);
        return;
    }
    poor_t_ = 0.0f;
    if (cur_ >= 0 && (best == cur_ || scores[best] - scores[cur_] < H::CHORD_MARGIN)) {
        cand_ = -1;                                             // the current chord still leads, or the lead is too thin
    } else if (cand_ == best) {
        cand_t_ += dt;
        if (cand_t_ >= H::CHORD_HOLD_S - kTimerEps) set_chord(best);
    } else {
        cand_ = best;
        cand_t_ = dt;
    }
    cur_conf_ = cur_ >= 0 ? ramp(scores[cur_], H::CHORD_FLOOR, H::CHORD_FULL) : 0.0f;
}

void HarmonyTracker::set_chord(int index) {
    cur_ = index;
    cand_ = -1;
}

void HarmonyTracker::update_key() {
    float mean = 0.0f;
    for (int i = 0; i < 12; ++i) mean += avg_[i];
    mean = mean / 12.0f;
    float dev[12];
    for (int i = 0; i < 12; ++i) dev[i] = avg_[i] - mean;
    const float spread = norm12(dev);
    if (spread <= H::SOUND_FLOOR) {
        key_raw_ = 0.0f;
        return;
    }
    float r[HARMONY_KEYS];
    int best = 0;
    for (int k = 0; k < HARMONY_KEYS; ++k) {
        float s = 0.0f;
        for (int i = 0; i < 12; ++i) s += profiles_[k][i] * (dev[i] / spread);
        r[k] = s;
        if (r[k] > r[best]) best = k;
    }
    const float r_best = r[best];
    if (key_ < 0) {
        key_ = best;
    } else if (best != key_ && r_best - r[key_] > (relative(best, key_) ? H::KEY_RELATIVE_MARGIN : H::KEY_MARGIN)) {
        if (rival_ == best) {
            rival_t_ += H::KEY_EVERY_S;
        } else {
            rival_ = best;
            rival_t_ = H::KEY_EVERY_S;
        }
        if (rival_t_ >= (relative(best, key_) ? H::KEY_RELATIVE_HOLD_S : H::KEY_HOLD_S)) {
            key_ = best;
            rival_ = -1;
            rival_t_ = 0.0f;
        }
    } else {
        rival_ = -1;
        rival_t_ = 0.0f;
    }
    float total = 0.0f;
    for (int i = 0; i < 12; ++i) total += avg_[i];
    const float clarity = ramp(spread / std::fmax(total, H::SOUND_FLOOR), H::KEY_CLARITY_LO, H::KEY_CLARITY_HI);
    key_raw_ = ramp(r[key_], H::KEY_FLOOR, H::KEY_FULL) * clarity * std::fmin(1.0f, age_ / H::KEY_FADE_S);
    // the match drops: the memory shortens, so a modulation is followed in a phrase, not half a minute
    peak_ = std::fmax(r_best, peak_ - H::KEY_EVERY_S / H::KEY_PEAK_FALL_S);
    float forget = ramp(peak_ - r_best, H::KEY_FORGET_FROM, H::KEY_FORGET_FULL);
    // the recent chroma's best key signature against the current key's (a major key and its relative minor share one):
    // when it leads, the memory shortens too, so a modulation does not pass through the keys between (M5)
    float rmean = 0.0f;
    for (int i = 0; i < 12; ++i) rmean += recent_[i];
    rmean = rmean / 12.0f;
    float rdev[12];
    for (int i = 0; i < 12; ++i) rdev[i] = recent_[i] - rmean;
    const float rspread = norm12(rdev);
    if (rspread > H::SOUND_FLOOR) {
        float sig[12];
        for (int s = 0; s < 12; ++s) sig[s] = -1e30f;
        for (int k = 0; k < HARMONY_KEYS; ++k) {
            float v = 0.0f;
            for (int i = 0; i < 12; ++i) v += profiles_[k][i] * (rdev[i] / rspread);
            const int s = signature(k);
            sig[s] = std::fmax(sig[s], v);
        }
        float top = sig[0];
        for (int s = 1; s < 12; ++s) top = std::fmax(top, sig[s]);
        forget = std::fmax(forget, ramp(top - sig[signature(key_)], H::KEY_DISAGREE_FROM, H::KEY_DISAGREE_FULL));
    }
    tau_ = H::KEY_TAU_MAX_S - (H::KEY_TAU_MAX_S - H::KEY_TAU_MIN_S) * forget;
}

int HarmonyTracker::signature(int k) {
    // a major key's tonic, or a minor key's relative major's (colour_turns' home)
    return k < 12 ? k : mod12(k % 12 + 3);
}

bool HarmonyTracker::relative(int a, int b) const {
    const int ma = a / 12, ta = a % 12, mb = b / 12, tb = b % 12;
    if (ma == mb) return false;
    return ma == 0 ? mod12(ta - tb) == 3 : mod12(tb - ta) == 3;
}

Harmony HarmonyTracker::publish(float tonal) {
    Harmony out;
    if (cur_ >= 0) {
        out.chord = {cur_ % 12, cur_ / 12, cur_conf_};
    } else {
        out.chord = {H::NO_ROOT, -1, 0.0f};
    }
    if (key_ < 0) {
        out.key = {0, 0, 0.0f};
        return out;
    }
    const int tonic = key_ % 12, mode = key_ / 12;
    out.key = {tonic, mode, key_conf_};
    const float weight = ramp(key_conf_, H::GATE_KEY, H::FULL_KEY) * ramp(out.chord.confidence, H::GATE_CHORD, H::FULL_CHORD)
                         * ramp(tonal, H::GATE_TONAL, H::FULL_TONAL);
    if (out.chord.root == H::NO_ROOT) return out;
    out.weight = weight;
    return out;
}

}  // namespace prph
