#include "prph/pitch.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace prph {

namespace {
namespace mel = melody;
namespace res = resonator;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

float ease(float dt, float tau) { return 1.0f - std::exp(-dt / tau); }

constexpr bool power_of_two(int n) { return n > 0 && (n & (n - 1)) == 0; }
static_assert(power_of_two(mel::MEL_GRID), "the grid's pitches are exact in float only on a power-of-two grid");
static_assert(mel::MEL_HI_HZ / mel::MEL_LO_HZ < 8.0f, "kMelMaxCandidates holds three octaves of the grid");
static_assert(kMelIfPartials <= kMelPartials, "the IF partials are among the scored ones");
static_assert(res::RES_BINS <= 255, "the partials' bins are uint8");

// resonator.bin_centres: the bins' centres in double, as the Python's float64
double bin_hz(int k) {
    return static_cast<double>(res::RES_LO_HZ) *
           std::pow(static_cast<double>(res::RES_HI_HZ) / static_cast<double>(res::RES_LO_HZ),
                    static_cast<double>(k) / static_cast<double>(res::RES_BINS - 1));
}

}  // namespace

void Melody::init(float frame_s) {
    std::memset(static_cast<void*>(&s_), 0, sizeof(s_));
    s_.lead = Lead{};
    s_.ok = true;
    const auto grid = static_cast<double>(mel::MEL_GRID);
    const auto midi_of = [](double hz) { return 69.0 + 12.0 * std::log2(hz / 440.0); };
    const int lo = static_cast<int>(std::ceil(grid * midi_of(mel::MEL_LO_HZ)));
    const int hi = static_cast<int>(std::floor(grid * midi_of(mel::MEL_HI_HZ)));
    if (hi - lo + 1 > kMelMaxCandidates) s_.ok = false;
    s_.count = std::min(hi - lo + 1, kMelMaxCandidates);
    s_.first = lo;
    double log_f[res::RES_BINS];
    for (int k = 0; k < res::RES_BINS; ++k) log_f[k] = std::log(bin_hz(k));
    for (int a = 0; a < kMelBelow + s_.count; ++a) {
        const int j = a - kMelBelow;  // the candidate (< 0: under the range)
        const double m = static_cast<double>(lo + j) / grid;
        const double f0 = 440.0 * std::exp2((m - 69.0) / 12.0);
        if (j >= 0) {
            s_.midi[j] = static_cast<float>(m);
            s_.hz[j] = static_cast<float>(f0);
        }
        for (int h = 0; h < kMelPartials; ++h) {
            const double at = std::log(f0 * static_cast<double>(h + 1));
            // np.interp(at, log_f, mag): the bin below `at` (clamped to the axis) and the share of the way to the next
            int k = 0;
            while (k + 2 < res::RES_BINS && log_f[k + 1] <= at) ++k;
            const double frac = std::min(1.0, std::max(0.0, (at - log_f[k]) / (log_f[k + 1] - log_f[k])));
            s_.part_bin[a][h] = static_cast<uint8_t>(k);
            s_.part_frac[a][h] = static_cast<float>(frac);
            if (j >= 0 && h < kMelIfPartials) {  // the nearest bin on the log axis (np.argmin: the first of equals)
                int near = 0;
                for (int b = 1; b < res::RES_BINS; ++b) {
                    if (std::fabs(log_f[b] - at) < std::fabs(log_f[near] - at)) near = b;
                }
                s_.nearest[j][h] = static_cast<uint8_t>(near);
            }
        }
    }
    s_.hold = std::min(kMelMaxRun, frames_spanning(mel::MEL_HOLD_S, frame_s));
    s_.steady = std::min(kMelMaxRun, frames_spanning(mel::MEL_STEADY_S, frame_s));
    s_.rival = 1.0f;
}

float Melody::pitch() const { return s_.has_pitch ? s_.pitch : kNaN; }

void Melody::parts_of(const float* mag, int a, float* parts) const {
    for (int h = 0; h < kMelPartials; ++h) {
        const int k = s_.part_bin[a][h];
        parts[h] = mag[k] + (mag[k + 1] - mag[k]) * s_.part_frac[a][h];
    }
}

bool Melody::scores(const ResSpectrum& spec) {
    if (spec.rms_db < mel::MEL_FLOOR_DB) return false;
    float top = 0.0f;
    for (int a = 0; a < kMelBelow + s_.count; ++a) {
        float parts[kMelPartials];
        parts_of(spec.mag, a, parts);
        float sc = 0.0f;
        for (int h = 0; h < kMelPartials; ++h) sc += parts[h] * mel::MEL_PARTIALS[h];
        s_.scored[a] = sc;
        if (a >= kMelBelow) top = std::fmax(top, sc);  // the candidates' own
    }
    return top > 0.0f;
}

int Melody::octave(int at, int semitones) const {
    const int mid = at + semitones * mel::MEL_GRID;
    const int lo = mid - mel::MEL_GRID / 2, hi = mid + mel::MEL_GRID / 2 + 1;
    if (lo < 0 || hi > s_.count) return -1;
    const float* sc = s_.scored + kMelBelow;
    int best = lo;
    for (int j = lo + 1; j < hi; ++j) {
        if (sc[j] > sc[best]) best = j;
    }
    return best;
}

int Melody::choose(const float* mag) {
    const float* sc = s_.scored + kMelBelow;  // the candidates' own scores
    int best = 0;
    for (int j = 1; j < s_.count; ++j) {
        if (sc[j] > sc[best]) best = j;  // np.argmax: the first of equals
    }
    if (!s_.has_last) {  // a line starts: the octave above if this is it read low
        const int up = octave(best, 12);
        if (up >= 0) {
            float parts[kMelPartials];
            parts_of(mag, best + kMelBelow, parts);
            const float odd = parts[0] + parts[2] + parts[4];   // _parts[best, 0:6:2]
            const float even = parts[1] + parts[3] + parts[5];  // _parts[best, 1:6:2]
            if (odd < mel::MEL_ODD_SHARE * even) best = up;
        }
    } else {
        const float last = s_.last;
        // the best candidate within MEL_NEAR of the grid point the line is at
        const auto grid = static_cast<float>(mel::MEL_GRID);
        const float on_grid = std::floor(last * grid + 0.5f) / grid;
        int k = -1;
        for (int j = 0; j < s_.count; ++j) {
            if (std::fabs(s_.midi[j] - on_grid) <= mel::MEL_NEAR && (k < 0 || sc[j] > sc[k])) k = j;
        }
        if (k >= 0 && sc[k] >= mel::MEL_STICK * sc[best]) {
            best = k;  // the line keeps its voice
        } else {       // a new note: in the octave nearest the line, if it scores close there
            const int first = best;
            int pick = first;
            for (int r : {-24, -12, 12, 24}) {
                const int j = octave(first, r);
                if (j >= 0 && sc[j] >= mel::MEL_OCTAVE_SHARE * sc[first] &&
                    std::fabs(s_.midi[j] - last) < std::fabs(s_.midi[pick] - last)) {
                    pick = j;  // min(): the first of equals
                }
            }
            best = pick;
        }
    }
    // a lower voice's partials (a bass under the range): its candidate MEL_SUB below scores over MEL_SUB_SHARE of this
    bool under = false;
    for (int r : mel::MEL_SUB) {
        const int a = best + kMelBelow - r * mel::MEL_GRID;
        if (a < kMelBelow && s_.scored[a] > mel::MEL_SUB_SHARE * sc[best]) under = true;
    }
    // the best rival: a candidate not of the pitch's own ladder (MEL_KIN), as a share of its score. On the grid
    // |apart - r| < MEL_KIN_SPAN is |grid steps from r| < MEL_KIN_SPAN x MEL_GRID, exactly
    const float span = mel::MEL_KIN_SPAN * static_cast<float>(mel::MEL_GRID);
    float rival = -1.0f;
    for (int j = 0; j < s_.count; ++j) {
        bool kin = false;
        for (int r = 0; r < kMelKin && !kin; ++r) {
            const int off = j - best - static_cast<int>(std::lround(mel::MEL_KIN[r])) * mel::MEL_GRID;
            kin = static_cast<float>(off < 0 ? -off : off) < span;
        }
        if (!kin) rival = std::fmax(rival, sc[j]);
    }
    s_.rival = under ? 1.0f : rival < 0.0f ? 0.0f : std::fmin(1.0f, rival / sc[best]);
    if (s_.n_levels == s_.hold) {
        std::memmove(s_.levels, s_.levels + 1, static_cast<size_t>(s_.hold - 1) * sizeof(float));
        --s_.n_levels;
    }
    s_.levels[s_.n_levels++] = 20.0f * std::log10(sc[best] + 1e-12f);
    return best;
}

// Melody._refine: semitones from candidate `best` to its pitch, the power-weighted mean over its first MEL_IF_PARTIALS
// partials of where each one's nearest bin reads its IF (over the partial's number), of those within MEL_IF_REACH.
float Melody::refine(int best, const ResSpectrum& spec) const {
    float num = 0.0f, den = 0.0f;
    for (int h = 0; h < kMelIfPartials; ++h) {
        const int k = s_.nearest[best][h];
        const float hz = spec.ifreq[k];
        if (!(hz > 0.0f)) continue;  // NaN off the IF bins (and 0 before a bin has read one)
        const float off = 12.0f * std::log2(hz / (s_.hz[best] * static_cast<float>(h + 1)));
        if (std::fabs(off) > mel::MEL_IF_REACH) continue;
        const float w = spec.mag[k] * spec.mag[k];
        num += w * off;
        den += w;
    }
    return den > 0.0f ? num / den : 0.0f;
}

Lead Melody::step(const ResSpectrum& spec, float dt) {
    if (!scores(spec)) {
        s_.has_pitch = false;
        s_.rival = 1.0f;
        s_.n_levels = 0;
    } else {
        const int best = choose(spec.mag);
        s_.pitch = s_.midi[best] + refine(best, spec);
        s_.has_pitch = true;
    }
    const float clear = std::fmin(
        1.0f, std::fmax(0.0f, (mel::MEL_RIVAL_NONE - s_.rival) / (mel::MEL_RIVAL_NONE - mel::MEL_RIVAL_FULL)));
    bool held = false;
    const float p = s_.pitch;
    if (s_.has_pitch && s_.has_last && std::fabs(p - s_.last) <= mel::MEL_JOIN) {
        s_.last = p;  // the line carries on: a slide is followed as it goes
        s_.n_run = 0;
        held = true;
        if (s_.n_recent == s_.steady) {
            std::memmove(s_.recent, s_.recent + 1, static_cast<size_t>(s_.steady - 1) * sizeof(float));
            --s_.n_recent;
        }
        s_.recent[s_.n_recent++] = p;
        if (s_.has_rest && s_.n_recent == s_.steady) {
            float lo = s_.recent[0], hi = s_.recent[0];
            for (int i = 1; i < s_.n_recent; ++i) {
                lo = std::fmin(lo, s_.recent[i]);
                hi = std::fmax(hi, s_.recent[i]);
            }
            if (hi - lo <= mel::MEL_STEADY) {  // np.ptp(recent) <= MEL_STEADY: settled, the bend lets go
                s_.rest += (p - s_.rest) * ease(dt, mel::MEL_RELAX_S);
            }
        }
    } else if (s_.has_pitch) {
        if (s_.n_run > 0 && std::fabs(p - s_.run[s_.n_run - 1]) > mel::MEL_JOIN) s_.n_run = 0;
        if (s_.n_run < kMelMaxRun) s_.run[s_.n_run++] = p;
        if (s_.n_run >= s_.hold) {  // a new note
            new_note(s_.run[0]);
            const int keep = std::min(s_.n_run, s_.steady);  // deque(run, maxlen=steady)
            std::memcpy(s_.recent, s_.run + (s_.n_run - keep), static_cast<size_t>(keep) * sizeof(float));
            s_.n_recent = keep;
            s_.last = s_.run[s_.n_run - 1];
            s_.has_last = true;
            s_.n_run = 0;
            held = true;
            ++s_.notes;
        }
    } else {
        s_.n_run = 0;
        if (s_.weight < 0.05f) s_.has_last = false;  // a breath keeps the line; silence ends it
    }
    if (held && s_.has_last) {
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
    if (s_.has_last && s_.has_rest && s_.has_note_centre) {
        out.note = fold(s_.rest - s_.note_centre);
        out.bend = std::fmin(mel::MEL_BEND_RANGE, std::fmax(-mel::MEL_BEND_RANGE, s_.last - s_.rest));
    }
    s_.lead = out;
    return out;
}

float Melody::fold(float apart) {  // melody._fold
    while (apart > mel::MEL_MAX_STEP) apart -= 12.0f;
    while (apart < -mel::MEL_MAX_STEP) apart += 12.0f;
    return std::fmin(mel::MEL_RANGE, std::fmax(-mel::MEL_RANGE, apart));
}

void Melody::new_note(float start) {
    // the note centre takes in where the note just held rested, for as long as it led; the new one rests at `start`
    if (!s_.has_note_centre || !s_.has_rest) {
        s_.note_centre = start;
        s_.has_note_centre = true;
    } else {
        s_.note_centre += (s_.rest - s_.note_centre) * ease(s_.since_note, mel::MEL_CENTRE_TAU_S);
    }
    s_.rest = start;
    s_.has_rest = true;
    s_.since_note = 0.0f;
}

}  // namespace prph
