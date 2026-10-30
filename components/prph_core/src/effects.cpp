// prph::effects -- port of prph_strk/wled_effects.py (render and the helpers the [wled] defaults use), float only.
//
// The Python is the reference and the order of its state updates is kept exactly, because EffectState is
// order-sensitive. render() runs, in this order (each line is one Python call; the pixel arithmetic between them is
// pure, so it is folded into one per-pixel pass):
//   1. dt, the drop's surge, m                      2. update_solo           3. bass_slow
//   4. move_shadows: speed (groove / beats / free), the eased chase speed, entrance and drop freeze-and-snap, the
//      travel and the flow, the calm sway, _step_with_the_tunes (bass walk, melody), ease_offsets
//   5. tinted_colour: base_hue (the sound's brightness), harmony_tint        6. rainbow_hue
//   7. the pixels: layer A (calm gradient), layer B (spectrum chase in shadows), the mix, layer C (beat ring), the
//      saturation scale and brightness ceiling
//   8. apply_ticks (crash flash, then tick_glow, then the ring), then apply_melody_glow (a no-op unless on)
//      ([wled] clear_hits: the picture ducks, then the melody glow, then the ticks; colour_hits: the mix is drawn in two passes,
//      as the ring and every flash take the hue hit_colours finds from the whole mix; spark_width widens every tick and spark)
//   9. layer E, the drop accent, and the final clip.
//
// With inertia (state.inertia) the drawing runs on springs (inertia.h): the beat ring, crash, drop lift, swell and flash, the
// colour (a circular spring), where the shadows are drawn, and the tick glow behind a rise buffer. The wide hits' sparks
// (the constellation, or with state.interlace the interlaced animation) and the swarm go through one time-keyed queue
// (state.pending), drawn on the draw frame nearest their time.
//
// Not bit for bit with the Python (docs/RENDER_LUT_PLAN.md, W6): the per-pixel Gaussians read a table (gauss(), 1.2e-4 at
// most) and the divides by constants are multiplies by their reciprocals; every decision is still the Python's.
//
// Left out (never on at the defaults): SHADOW_INFO and LOCK_FALLBACK (update_info, ShadowInfo, _ease_lock, the shadow
// count's spacing). The chord-change sway clock (sway_clock, phrase_energy; Config::sway_clock) is in move_shadows:
// Features.change_* below 0 leaves it out, as the Python does. Also left out: the
// Features.nudge / sigma / bar_* reads (only those paths read them). Kept although the defaults never use them,
// being a few lines each: the superimposed `beats`, the `echoes`, the old colour wheel (`colour_clock`), mirror.
#include "prph/effects.h"

#include <cmath>

#include "prph_constants.h"

namespace prph::effects {

namespace W = prph::wled_effects;

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 2.0f * kPi;

// Python's max(a, b) / min(a, b) (b wins only if strictly greater / smaller, so a NaN b loses) -- the Python wraps
// its clamps in these, so a NaN reads as the clamp's first bound exactly as there.
inline float pymax(float a, float b) { return (a < b) ? b : a; }
inline float pymin(float a, float b) { return (b < a) ? b : a; }
inline float clip01(float x) { return pymin(1.0f, pymax(0.0f, x)); }
// np.clip / np.maximum / np.minimum: a NaN passes through.
inline float npclip(float x, float lo, float hi) { return (x < lo) ? lo : ((x > hi) ? hi : x); }
inline float npmax(float a, float b) { return (a != a || b != b) ? (a != a ? a : b) : ((a > b) ? a : b); }
inline float npmin(float a, float b) { return (a != a || b != b) ? (a != a ? a : b) : ((a < b) ? a : b); }

inline float finite(float x) { return std::isfinite(x) ? x : 0.0f; }
// 1 - exp(-dt / tau), to float precision even when dt / tau is small (the Python's double has it to 1e-14).
inline float ease(float dt, float tau) { return -std::expm1(-dt / tau); }

// std::floor bit for bit (a zero's sign too) without libm's call, which is software on the ESP32: the int cast truncates
// toward zero, one step down for a negative non-integer. |x| >= 2^23 (already whole), an infinity and a NaN go to std::floor.
inline float fast_floor(float x) {
    if (!(std::fabs(x) < 8388608.0f)) return std::floor(x);
    const float t = static_cast<float>(static_cast<int32_t>(x));
    return (t > x) ? t - 1.0f : std::copysign(t, x);
}

inline float frac01(float x) { return x - fast_floor(x); }  // x % 1.0

// exp(-u / 2) for u = r^2 in [0, kGaussMaxU), from a table at kGaussSteps entries per unit, linearly interpolated (the
// software expf the per-pixel Gaussians cost on the ESP32, docs/RENDER_LUT_PLAN.md 2c). Its error is at most
// h^2 / 8 x max|f''| = 1.2e-4 (at u = 0); past kGaussMaxU the Gaussian is under 1.2e-7 and reads 0, as a NaN does.
// The table is DRAM .bss (not flash: cache misses), built by init_tables().
constexpr int kGaussSteps = 16;
constexpr float kGaussMaxU = 32.0f;
constexpr int kGaussN = static_cast<int>(kGaussMaxU) * kGaussSteps + 1;  // 513 floats, 2,052 B
float g_gauss[kGaussN];

inline float gauss(float u) {
    if (!(u < kGaussMaxU)) return 0.0f;
    const float k = u * static_cast<float>(kGaussSteps);  // u >= 0, so the cast is the floor; k < 512, so i + 1 <= 512
    const int i = static_cast<int>(k);
    const float fr = k - static_cast<float>(i);
    return g_gauss[i] + (g_gauss[i + 1] - g_gauss[i]) * fr;
}

// The divides by constants as multiplies (an ulp each, 2d).
constexpr float kInvRingWidth = 1.0f / W::RING_WIDTH;
constexpr float kInvCrashSpan = 1.0f / (W::CRASH_FULL - W::CRASH_FROM);
constexpr float kInvMelodyGlowSigma = 1.0f / W::MELODY_GLOW_SIGMA;
constexpr float kThird = 1.0f / 3.0f;

inline float smoothstep(float x) {
    x = pymin(1.0f, pymax(0.0f, x));
    return x * x * (3.0f - 2.0f * x);
}

inline float ramp(float x, float lo, float hi) { return pymin(1.0f, pymax(0.0f, (x - lo) / (hi - lo))); }

// The show-time edges render() tests on float32 times (the freeze's FREEZE_S since the drop, the solo's SOLO_AFTER_S held)
// fall exactly on a draw at every draw rate but 25 fps, where the float64 clock decides them by its own ulps (mostly the
// exact answer) and a float32 one by its grain (3.05e-5 s in [256, 480) s, plus the solo's summed dt): at random. This much
// earlier, they give the exact answer every time, as tools/esp_profile.py's float32 reference does (f32_time_edges). Far
// under any draw period, and over the grain of a show time under 512 s.
constexpr float kTimeEdgeS = 5e-5f;

// np.interp(x, BAND_CENTRES, fp): clamped at both ends, linear between. The two slopes depend on fp alone, so they are
// worked out once (make_interp3) and at() is the same IEEE operations on the same operands as the per-call divide was.
struct Interp3 {
    float slope[2];
    float fp[3];
    float at(float x) const {
        const float* xp = W::BAND_CENTRES;
        if (x <= xp[0]) return fp[0];
        if (x >= xp[2]) return fp[2];
        const int j = (x < xp[1]) ? 0 : 1;
        return slope[j] * (x - xp[j]) + fp[j];
    }
};

constexpr Interp3 make_interp3(float f0, float f1, float f2) {
    const float* xp = W::BAND_CENTRES;
    return Interp3{{(f1 - f0) / (xp[1] - xp[0]), (f2 - f1) / (xp[2] - xp[1])}, {f0, f1, f2}};
}
inline Interp3 make_interp3(const float* fp) { return make_interp3(fp[0], fp[1], fp[2]); }

constexpr Interp3 kMidOnly = make_interp3(0.0f, 1.0f, 0.0f);

// Vectorised HSV -> RGB for one pixel. h in turns (wrapped), s and v 0..1.
inline void hsv_to_rgb(float h, float s, float v, float& r, float& g, float& b) {
    const float h6 = frac01(h) * 6.0f;
    const float fl = fast_floor(h6);
    const int i = static_cast<int>(fl) % 6;
    const float f = h6 - fl;
    const float p = v * (1.0f - s);
    const float q = v * (1.0f - s * f);
    const float t = v * (1.0f - s * (1.0f - f));
    switch (i) {
        case 0: r = v; g = t; b = p; break;
        case 1: r = q; g = v; b = p; break;
        case 2: r = p; g = v; b = t; break;
        case 3: r = p; g = q; b = v; break;
        case 4: r = t; g = p; b = v; break;
        default: r = v; g = p; b = q; break;
    }
}

// -- shadows -------------------------------------------------------------------------------------------------------

struct ShadowCtx {
    Interp3 lv;        // the levels, clipped and expanded by the mood
    Interp3 lift;      // the lift, clipped
    float pinch;       // 1 - SHADOW_BEAT_PINCH * beat
    float travel;      // the shift's part within a wave (the pattern repeats every wave)
    bool offsets;
    float amp, clock;
    Interp3 lead;
};

inline float shadow_width(float centre, const ShadowCtx& c) {
    const float here = c.lv.at(centre);
    float width = W::SHADOW_W_QUIET + (W::SHADOW_W_LOUD - W::SHADOW_W_QUIET) * here;
    width *= c.pinch;
    width *= 1.0f - W::SOLO_GAP_WIDEN * c.lift.at(centre);
    return width;
}

inline float shadow_offset(float centre, const ShadowCtx& c) {
    const float swing = std::sin(kTwoPi * (c.clock + W::OFFSET_SPREAD * centre));
    const float push = c.lead.at(centre);
    return W::OFFSET_MAX_WAVES * c.amp * (W::OFFSET_W_BEAT * swing + W::OFFSET_W_BAND * push);
}

// One gap's shadow: its home (index + 0.5), how far the offsets push it (0 without them) and its width. All three depend
// on the home alone, and a frame's pixels fall in a handful of gaps (pos spans CHASE_CYCLES waves), so they are worked out
// once a frame per gap (Gaps) rather than per pixel: the same operations on the same operands, so bit for bit. The width
// is kept as its reciprocal: a pixel multiplies (an ulp off the divide).
struct Gap {
    float home, shift, inv_width;
};

inline Gap make_gap(float home, const ShadowCtx& c) {
    const float cycles = W::CHASE_CYCLES;
    Gap g;
    g.home = home;
    g.shift = c.offsets ? shadow_offset(npclip((home + c.travel) / cycles, 0.0f, 1.0f), c) : 0.0f;
    // home + 0 is home (a half-integer, never -0), so without offsets this is the Python's (index + 0.5 + travel) / cycles
    g.inv_width = 1.0f / shadow_width(npclip((home + g.shift + c.travel) / cycles, 0.0f, 1.0f), c);
    return g;
}

// The gaps index_min - 1 .. index_max + 1 of a frame, index = floor(pos) for x in [0, 1] (pos rises with x, so these are
// floor(0 - travel) and floor(cycles - travel)); the extra row each side is the neighbours' a pixel takes the darkest of.
constexpr int kMaxGaps = 8;
static_assert(W::CHASE_CYCLES + 4.0f <= static_cast<float>(kMaxGaps), "the gap table holds a frame's gaps");
struct Gaps {
    int lo = 0, n = 0;  // n = 0: no table (a travel too large for the int index), shadows() works each gap out itself
    Gap row[kMaxGaps];
};

void make_gaps(const ShadowCtx& c, Gaps& g) {
    g.n = 0;
    if (!(std::fabs(c.travel) < 4194304.0f)) return;  // 2^22: every pos and its floor fit an int exactly (and not a NaN)
    const float cycles = W::CHASE_CYCLES;
    const int lo = static_cast<int>(fast_floor(cycles * 0.0f - c.travel)) - 1;
    const int hi = static_cast<int>(fast_floor(cycles * 1.0f - c.travel)) + 1;
    if (hi - lo + 1 > kMaxGaps) return;
    g.lo = lo;
    g.n = hi - lo + 1;
    for (int r = 0; r < g.n; ++r) g.row[r] = make_gap(static_cast<float>(lo + r) + 0.5f, c);
}

// Gap index + k from the table, or worked out here when it is not in it (no table, or an x outside [0, 1]).
inline const Gap& gap_at(const Gaps& g, int row, float index, int k, const ShadowCtx& c, Gap& spare) {
    const int r = row + k;
    if (g.n > 0 && r >= 0 && r < g.n) return g.row[r];
    spare = make_gap(index + static_cast<float>(k) + 0.5f, c);
    return spare;
}

// 1 = lit, down to 1 - SHADOW_DEPTH at a shadow's centre (wled_effects.shadows, info = None).
inline float shadows(float x, const ShadowCtx& c, const Gaps& g) {
    const float cycles = W::CHASE_CYCLES;
    const float pos = cycles * x - c.travel;
    const float index = fast_floor(pos);
    const int row = (g.n > 0) ? static_cast<int>(index) - g.lo : -1;  // a table means |travel| < 2^22: the cast is exact
    Gap spare;
    if (!c.offsets) {
        const float d = pos - index - 0.5f;
        const float r = d * gap_at(g, row, index, 0, c, spare).inv_width;
        return 1.0f - W::SHADOW_DEPTH * gauss(r * r);
    }
    // A pixel takes the darkest of its own gap's shadow and both neighbours'.
    float dark = 0.0f;
    for (int k = -1; k <= 1; ++k) {
        const Gap& h = gap_at(g, row, index, k, c, spare);
        const float d = pos - h.home - h.shift;
        const float r = d * h.inv_width;
        dark = npmax(dark, gauss(r * r));
    }
    return 1.0f - W::SHADOW_DEPTH * dark;
}

// -- state updates ---------------------------------------------------------------------------------------------------

void ease_offsets(const Features& f, float dt, EffectState& s) {
    const float loudest = pymax(pymax(f.levels[0], f.levels[1]), f.levels[2]);
    const float want = (1.0f - ramp(f.mood, W::OFFSET_MOOD_FULL, W::OFFSET_MOOD_ZERO))
                       * ramp(f.theory, 0.0f, W::OFFSET_THEORY_FULL)
                       * ramp(loudest, W::OFFSET_LOUD_GATE, W::OFFSET_LOUD_FULL);
    if (want == 0.0f && s.offset_amp == 0.0f) return;
    s.offset_amp += (want - s.offset_amp) * ease(dt, W::OFFSET_TAU_S);
    const float k = ease(dt, W::OFFSET_LEAD_TAU_S);
    for (int b = 0; b < 3; ++b) {
        const float old = s.band_lead[b];
        s.band_lead[b] = old + (clip01(f.pulse[b]) - old) * k;
    }
    if (want == 0.0f && s.offset_amp < 1e-4f) {
        s.offset_amp = 0.0f;
        s.band_lead[0] = s.band_lead[1] = s.band_lead[2] = 0.0f;
    }
}

float update_solo(const Features& f, float dt, EffectState& s) {
    const float need = (s.solo > 0.5f) ? W::SOLO_HOLD_LIFT : W::SOLO_MIN_LIFT;
    s.solo_held = (f.lift[1] >= need && f.lift[0] < W::SOLO_BASS_MAX) ? s.solo_held + dt : 0.0f;
    const float target = (s.solo_held >= W::SOLO_AFTER_S - kTimeEdgeS) ? 1.0f : 0.0f;
    const float tau = (target > s.solo) ? W::SOLO_RISE_S : W::SOLO_FALL_S;
    s.solo += (dt > 0.0f) ? (target - s.solo) * ease(dt, tau) : 0.0f;
    return s.solo;
}

// The bass walk's step and the melody's move on top of the beat's: both 0 without them.
void step_with_the_tunes(const Features& f, float dt, EffectState& s, float lead) {
    const float walk = W::WALK_WAVES_PER_SEMITONE * finite(f.walk) * clip01(finite(f.walk_weight));
    s.walk_waves += (walk - s.walk_waves) * ease(dt, W::WALK_GLIDE_S);
    s.shift_part += s.walk_waves;
    s.beat_part += s.walk_waves;
    float melody;
    if (f.melody_pin) {  // pinned: the note's place, held while it is, and its bend drawn larger
        melody = (W::MELODY_WAVES_PER_SEMITONE * finite(f.melody_note)
                  + W::MELODY_BEND_WAVES_PER_SEMITONE * finite(f.melody_bend)) * lead;
    } else {
        melody = W::MELODY_WAVES_PER_SEMITONE * finite(f.melody) * lead;
    }
    s.melody_waves += (melody - s.melody_waves) * ease(dt, W::MELODY_GLIDE_S);
    s.shift_part += s.melody_waves;
}

// 0..1: how loud the last few seconds are against the quietest and loudest of the last while (a phrase's energy).
float phrase_energy(const Features& f, float dt, EffectState& s) {
    const float loud = clip01(finite(f.loud));
    if (s.phrase < 0.0f) {
        s.phrase = s.phrase_lo = s.phrase_hi = loud;
    } else if (dt > 0.0f) {
        s.phrase += (loud - s.phrase) * ease(dt, W::SWAY_PHRASE_TAU_S);
        const float k = ease(dt, W::SWAY_PHRASE_SPAN_TAU_S);
        s.phrase_hi = pymax(s.phrase, s.phrase_hi + (s.phrase - s.phrase_hi) * k);
        s.phrase_lo = pymin(s.phrase, s.phrase_lo + (s.phrase - s.phrase_lo) * k);
    }
    const float span = s.phrase_hi - s.phrase_lo;
    return span < W::SWAY_PHRASE_MIN_SPAN ? 0.5f : clip01((s.phrase - s.phrase_lo) / span);
}

// Python's round() (halves to the even integer) of x, as a float: the nearest turn the sway is pinned to.
inline float round_half_even(float x) {
    const float fl = std::floor(x);
    const float d = x - fl;
    float r = fl;
    if (d > 0.5f || (d == 0.5f && std::fmod(fl, 2.0f) != 0.0f)) r += 1.0f;
    return r;
}

// (the shadows' pace, the sway's reach) with the chord-change clock in the mix (sway.py; wled_effects.sway_clock). The clock
// takes over only while the tempo is unknown (or the loop clock's lock is low), the harmony has a weight and the mood is
// calm, over SWAY_FADE_S; it paces one wave of travel per CHANGE_PER_WAVE changes and pulls the travel toward a grid pinned
// to the nearest turn when its first change was heard. Anything else returns the pace untouched and reach 1.
// The Python's unbounded `goal - chase_travel` is kept here as whole waves + a part: the travel is kept mod 2 and
// the sway_adv Wave holds what it has advanced since the anchor (see effects.h).
void sway_clock(const Features& f, float dt, EffectState& s, float& speed, float& reach, bool tempo_known) {
    static_assert(prph::sway::CHANGE_PER_WAVE == 1, "the pull's whole/part split assumes one wave of travel per change");
    reach = 1.0f;
    if (f.change_count < 0) return;
    const float energy = phrase_energy(f, dt, s);
    const bool new_change = f.change_count != s.sway_seen;
    s.sway_seen = f.change_count;
    s.sway_gap = f.theory > 0.0f ? 0.0f : s.sway_gap + dt;
    bool wanted = f.change_period > 0.0f && s.sway_gap < W::SWAY_TONAL_HOLD_S && (!tempo_known || f.lock < W::SWAY_LOCK_LOW);
    if (wanted && f.change_coast && s.sway_mix == 0.0f) wanted = false;   // a coast carries on a sway the clock was driving; it does not start one
    const float calm = clip01((W::SWAY_CALM_NONE - smoothstep(f.mood)) / (W::SWAY_CALM_NONE - W::SWAY_CALM_FULL));
    const float target = wanted ? calm * clip01(f.change_weight) : 0.0f;   // a coast fades out by its weight
    if (target == 0.0f && s.sway_mix == 0.0f) {
        s.sway_anchored = false;
        return;
    }
    const float step = dt / W::SWAY_FADE_S;
    s.sway_mix = target > s.sway_mix ? pymin(target, s.sway_mix + step) : pymax(target, s.sway_mix - step);
    float mine;
    if (f.change_period > 0.0f) {
        const float pace = 1.0f / (static_cast<float>(prph::sway::CHANGE_PER_WAVE) * f.change_period);   // waves per second
        if (wanted && new_change && !s.sway_anchored) {
            s.sway_anchored = true;
            s.sway_count0 = f.change_count;
            // the nearest turn (sin(pi * travel) peaks at x.5), kept as its offset from the travel now
            s.sway_base_rel = round_half_even(s.chase_travel - 0.5f) + 0.5f - s.chase_travel;
            s.sway_adv = Wave{};
        }
        mine = pace;
        if (s.sway_anchored) {
            // goal - chase_travel = base_rel + (count - count0 + LEAD / period + clip01(age / period)) - (adv.whole + adv.frac)
            const float whole = static_cast<float>(f.change_count - s.sway_count0 - s.sway_adv.whole);
            const float part = s.sway_base_rel + (W::SWAY_LEAD_S / f.change_period + clip01(f.change_age / f.change_period)) - s.sway_adv.frac;
            const float pull = pymin(W::SWAY_PULL_MAX_HZ, pymax(-W::SWAY_PULL_MAX_HZ, (whole + part) / W::SWAY_LOCK_TAU_S));
            mine = pymax(W::SWAY_MIN_PACE * pace, pace + pull);
        }
    } else {
        mine = speed;
        s.sway_anchored = false;   // a clock that lets go and finds the pace again counts from a new origin
    }
    const float mix = s.sway_mix;
    const float wide = W::SWAY_REACH[0] + (W::SWAY_REACH[1] - W::SWAY_REACH[0]) * energy;
    if (mix == 0.0f) s.sway_anchored = false;
    speed = speed + mix * (mine - speed);
    reach = 1.0f + mix * (wide - 1.0f);
}

void move_shadows(const Features& f, float m, float dt, EffectState& s) {
    const float free_speed = W::CHASE_SPEED_CALM_HZ + (W::CHASE_SPEED_WILD_HZ - W::CHASE_SPEED_CALM_HZ) * m;
    const bool tempo_known = f.bpm > 0.0f && f.confidence >= tempo::TEMPO_CONF_MIN;
    float speed;
    if (tempo_known) {  // locked to the beat
        speed = 0.0f;
        if (f.n_groove > 0) {  // each place's surge for the beat after it comes round, nothing after that
            for (int k = 0; k < f.n_groove; ++k) {
                const float bpm = f.groove[k][0], since = f.groove[k][1], w = f.groove[k][2];
                speed += w * bpm / 60.0f * W::BEAT_STEP * pymax(0.0f, 1.0f - since);
            }
        } else if (f.n_beats > 0) {
            for (int k = 0; k < f.n_beats; ++k) {
                const float bpm = f.beats[k][0], phase = f.beats[k][1], w = f.beats[k][2];
                speed += w * bpm / 60.0f * W::BEAT_STEP * (1.0f - clip01(phase));
            }
        } else {
            speed += 1.0f * f.bpm / 60.0f * W::BEAT_STEP * (1.0f - clip01(f.phase));
        }
    } else {  // no tempo yet: free-running, faster as the mood rises
        speed = free_speed;
    }
    float reach;
    sway_clock(f, dt, s, speed, reach, tempo_known);   // the chord-change clock (Config::sway_clock), else untouched
    if (!s.have_chase_speed) {
        s.chase_speed = speed;
        s.have_chase_speed = true;
    }
    s.chase_speed += (speed - s.chase_speed) * ease(dt, W::CHASE_SPEED_TAU_S);
    if (f.entrance >= 0.99f && 0.99f > s.last_entrance) s.snaps_left = W::ENTRANCE_SNAPS;
    s.last_entrance = f.entrance;
    const bool frozen = s.freezing && (f.t - s.freeze_from) < W::FREEZE_S - kTimeEdgeS;
    if (f.hit >= 0.99f && 0.99f > s.last_hit) {
        s.freezing = true;
        s.freeze_from = f.t;
        s.pending_snap = W::SNAP_WAVES;
        s.flow_dir = -s.flow_dir;
    } else if (f.kick >= W::KICK_SNAP && s.snaps_left > 0 && !frozen && s.pending_snap == 0.0f) {
        s.freezing = true;
        s.freeze_from = f.t;
        s.pending_snap = W::SNAP_WAVES;
        s.snaps_left -= 1;
    }
    s.last_hit = f.hit;
    const float flowing = smoothstep(f.mood);  // the song's own mood: calm sways, wild flows
    const float lead = smoothstep(ramp(finite(f.melody_weight), W::MELODY_YIELD_FROM, W::MELODY_YIELD_FULL));
    const float give = 1.0f - (f.melody_pin ? W::MELODY_PIN_YIELD : W::MELODY_YIELD) * lead;  // 1 exactly without a lead
    s.flow_give = give;
    const bool released = !(s.freezing && (f.t - s.freeze_from) < W::FREEZE_S - kTimeEdgeS);
    if (released) {
        const float travel_step = s.pending_snap + s.chase_speed * dt;
        s.chase_travel += travel_step;
        if (s.sway_anchored) s.sway_adv.add(travel_step);   // the travel since the anchor, kept exactly (the sway clock's pull)
        s.shadow_flow.add(s.flow_dir * (s.pending_snap + give * flowing * s.chase_speed * dt));
        s.beat_flow.add(s.flow_dir * (s.pending_snap + flowing * s.chase_speed * dt));
        s.pending_snap = 0.0f;
    }
    s.chase_travel -= 2.0f * std::floor(s.chase_travel * 0.5f);  // kept mod 2: sin(pi x) and the period-1 swing only
    s.chase_phase = frac01(s.chase_travel);
    const float sway = (1.0f - flowing) * W::SWAY_WAVES * reach * std::sin(kPi * s.chase_travel);
    s.shift_whole = s.shadow_flow.whole;
    s.shift_part = s.shadow_flow.frac + give * sway;
    s.beat_whole = s.beat_flow.whole;
    s.beat_part = s.beat_flow.frac + sway;
    step_with_the_tunes(f, dt, s, lead);
    ease_offsets(f, dt, s);
}

// How far round the wheel the shadows' lurches have pushed the colours (turns), settling back to 0.
float rainbow_hue(const Features& f, float dt, EffectState& s) {
    if (!f.rainbow) {
        s.have_rainbow_from = s.have_beat_from = false;
        s.rainbow_pace = s.rainbow_push = 0.0f;
        s.rainbow_in = 0.0f;
        return 0.0f;
    }
    const float moved = s.have_rainbow_from
                            ? static_cast<float>(s.shift_whole - s.rainbow_from_whole) + (s.shift_part - s.rainbow_from_part)
                            : 0.0f;
    const float beat_moved = s.have_beat_from
                                 ? static_cast<float>(s.beat_whole - s.beat_from_whole) + (s.beat_part - s.beat_from_part)
                                 : 0.0f;
    s.have_rainbow_from = s.have_beat_from = true;
    s.rainbow_from_whole = s.shift_whole;
    s.rainbow_from_part = s.shift_part;
    s.beat_from_whole = s.beat_whole;
    s.beat_from_part = s.beat_part;
    if (dt > 0.0f) {
        s.rainbow_pace += (beat_moved / dt - s.rainbow_pace) * ease(dt, W::RAINBOW_PACE_S);
        if (s.inertia) {  // the push builds over RAINBOW_RISE_S, then settles as before
            inertia::rise_decay(s.rainbow_in, s.rainbow_push,
                                inertia::rise_decay_coeffs(dt, W::RAINBOW_RISE_S, W::RAINBOW_SETTLE_S));
            s.rainbow_in += W::RAINBOW_RISE_GAIN * (moved - s.rainbow_pace * s.flow_give * dt);
        } else {
            s.rainbow_push = (s.rainbow_push * std::exp(-dt / W::RAINBOW_SETTLE_S) + moved)
                             - s.rainbow_pace * s.flow_give * dt;
        }
    }
    return -pymin(W::RAINBOW_MAX, pymax(-W::RAINBOW_MAX, W::RAINBOW_HUE_PER_WAVE * s.rainbow_push));
}

// 0..1: the colour the music picks (or, with colour_clock, the slow wheel pulled toward the harmonic centre), eased
// round the circle.
float base_hue(const Features& f, float dt, EffectState& s) {
    float without, key, w, tau;
    if (f.colour_clock) {  // without a key the wheel's place; with one, the harmonic centre
        const float t = std::fmod(f.t, W::PALETTE_PERIOD_S);  // the wheel repeats every PALETTE_PERIOD_S: keep the angle small
        without = kTwoPi * t / W::PALETTE_PERIOD_S;
        key = kTwoPi * f.key_hue;
        w = W::KEY_WEIGHT * clip01(f.tonal);
        tau = W::HUE_TAU_S;
    } else {  // without a key the sound's brightness; with one, the key's home and the chord's shift
        const float bright = clip01(finite(f.centroid));
        if (!s.have_sound) {
            s.sound = bright;
            s.have_sound = true;
        } else {
            s.sound += (bright - s.sound) * ease(dt, W::SOUND_TAU_S);
        }
        without = kTwoPi * (W::SOUND_DARK_HUE + (W::SOUND_BRIGHT_HUE - W::SOUND_DARK_HUE)
                                                    * ramp(s.sound, W::SOUND_DULL, W::SOUND_BRIGHT));
        key = kTwoPi * (f.key_turn + f.chord_turn);
        w = ramp(f.key_conf, W::KEY_COLOUR_FROM, W::KEY_COLOUR_FULL);
        tau = W::MUSIC_HUE_TAU_S;
    }
    const float tx = (1.0f - w) * std::cos(without) + w * std::cos(key);
    const float ty = (1.0f - w) * std::sin(without) + w * std::sin(key);
    if (s.inertia) {  // a circular spring toward the target's hue, lagging as the ease below does: an S-shaped turn
        inertia::CircularSpring& hue = s.springs.hue;
        hue.set_T(f.colour_clock ? W::CLOCK_HUE_T : W::MUSIC_HUE_T);
        return hue.step(std::atan2(ty, tx) / kTwoPi, dt);
    }
    if (!s.have_hue_vec) {
        s.hue_x = tx;
        s.hue_y = ty;
        s.have_hue_vec = true;
    }
    const float k = ease(dt, tau);
    s.hue_x = s.hue_x + (tx - s.hue_x) * k;
    s.hue_y = s.hue_y + (ty - s.hue_y) * k;
    return frac01(std::atan2(s.hue_y, s.hue_x) / kTwoPi);
}

// Ease the chord's warmth and tension in and out; false when there is nothing to show.
bool harmony_tint(const Features& f, float dt, EffectState& s) {
    const float weight = clip01(f.theory);
    const float want_warm = weight * pymax(-1.0f, pymin(1.0f, f.warmth));
    const float want_tension = weight * clip01(f.tension);
    if (weight == 0.0f && s.warm == 0.0f && s.tension == 0.0f) return false;
    s.warm += (want_warm - s.warm) * ease(dt, W::WARM_TAU_S);
    const float tau = (want_tension > s.tension) ? W::TENSION_RISE_S : W::TENSION_FALL_S;
    s.tension += (want_tension - s.tension) * ease(dt, tau);
    if (weight == 0.0f && std::fabs(s.warm) < 1e-4f && s.tension < 1e-4f) {
        s.warm = s.tension = 0.0f;  // the tail has gone: back to exactly the untinted show
        return false;
    }
    return true;
}

// `turn` pulled toward amber or blue by the warmth and toward crimson by the tension, as vectors on the wheel.
float tint_hue(float turn, float warm, float tension) {
    float x = std::cos(kTwoPi * turn), y = std::sin(kTwoPi * turn);
    const float targets[2] = {(warm >= 0.0f) ? W::WARM_HUE : W::COOL_HUE, W::TENSION_HUE};
    const float pulls[2] = {W::WARM_PULL * std::fabs(warm), W::TENSION_PULL * tension};
    for (int i = 0; i < 2; ++i) {
        x += (std::cos(kTwoPi * targets[i]) - x) * pulls[i];
        y += (std::sin(kTwoPi * targets[i]) - y) * pulls[i];
    }
    return frac01(std::atan2(y, x) / kTwoPi);
}

// colour_hits: pixel i's flash colour, hsv(hit_hue, HIT_SAT, 1) (wled_effects.hit_colours' result).
inline void hit_tint(const EffectState& s, int i, float* out) { hsv_to_rgb(s.hit_hue[i], W::HIT_SAT, 1.0f, out[0], out[1], out[2]); }

// -- ticks -------------------------------------------------------------------------------------------------------------

// For each tick, how many ticks make up its event: neighbours closer than TICK_GROUP_X, chained.
void tick_groups(const Features& f, int n, int* sizes, float* drawn_x) {
    int order[kMaxTicks];
    for (int k = 0; k < n; ++k) order[k] = k;
    for (int a = 1; a < n; ++a) {  // a stable sort by x, as Python's sorted()
        const int v = order[a];
        int b = a - 1;
        while (b >= 0 && f.ticks[order[b]][0] > f.ticks[v][0]) {
            order[b + 1] = order[b];
            --b;
        }
        order[b + 1] = v;
    }
    int start = 0;
    for (int k = 1; k <= n; ++k) {
        if (k < n) {
            const float a = f.ticks[order[k - 1]][0], b = f.ticks[order[k]][0];
            if (b - a <= W::TICK_GROUP_X[(b < 1.0f / 3.0f) ? 0 : 1]) continue;
        }
        for (int j = start; j < k; ++j) {
            sizes[order[j]] = k - start;
            drawn_x[order[j]] = f.ticks[order[j]][0];
        }
        if (k - start > 1) {  // tick_focus: pulled TICK_FOCUS of the way to the event's strength-weighted centre
            float wsum = 0.0f, xsum = 0.0f;
            for (int j = start; j < k; ++j) {
                const float w = npmax(f.ticks[order[j]][1], 1e-6f);
                wsum += w;
                xsum += w * f.ticks[order[j]][0];
            }
            const float centre = xsum / wsum;
            for (int j = start; j < k; ++j)
                drawn_x[order[j]] = centre + (f.ticks[order[j]][0] - centre) * (1.0f - W::TICK_FOCUS);
        }
        start = k;
    }
}

constexpr float kGlowFlush = 1e-20f;  // a glow this faint is 0 (it cannot show; keeps the any-glow test and denormals out)

// -- wide hits, the swarm and the spark queue ----------------------------------------------------------------------------

inline double dbl(float x) { return static_cast<double>(x); }

// Spark k of burst `count`: `anchor` moved by the fixed hash (WIDE_HASH), up to `reach` either side but never less than
// TICK_SIGMA, kept on the strip (the other side where it would leave it) and TICK_SIGMA or more from `centre` (if
// has_centre). With a `side` (+1 or -1) the spark goes that way, between `jitter` x `reach` and `reach` out.
float scatter(float anchor, int count, int k, float reach, bool has_centre = false, float centre = 0.0f, float side = 0.0f,
              float jitter = 0.0f) {
    const int mod = W::WIDE_HASH[2];
    const int hashed = (count * W::WIDE_HASH[0] + k * W::WIDE_HASH[1]) % mod;
    float off = static_cast<float>(hashed) / (static_cast<float>(mod - 1) / 2.0f) - 1.0f;
    if (side != 0.0f) off = std::copysign(jitter + (1.0f - jitter) * std::fabs(off), side);
    float d = off * reach;
    if (std::fabs(d) < W::TICK_SIGMA) d = std::copysign(W::TICK_SIGMA, off);
    float at = (anchor + d >= 0.0f && anchor + d <= 1.0f) ? anchor + d : anchor - d;
    at = pymin(1.0f, pymax(0.0f, at));
    if (has_centre && std::fabs(at - centre) < W::TICK_SIGMA) {
        const float way = (at >= centre) ? 1.0f : -1.0f;
        const float on = centre + way * W::TICK_SIGMA;
        at = (on >= 0.0f && on <= 1.0f) ? on : centre - way * W::TICK_SIGMA;
    }
    return at;
}

// The show time `frames` 50 fps frames after this draw's. At draw rates of 50 or less it falls to the draw frame it lands in
// (rounded down), exactly the old frame-counted queue; faster, the time itself.
double on_grid(const Features& f, const EffectState& s, double frames) {
    if (s.draw_fps <= W::TUNED_FPS) {
        return dbl(f.t) + std::floor(frames * s.draw_fps / W::TUNED_FPS + 1e-9) / s.draw_fps;  // 1e-9: 3 x 3/5 is 1.8
    }
    return dbl(f.t) + frames / W::TUNED_FPS;
}

// The pitch at x along the strip: tempo.x_of_hz turned round (the piano layout, a third for each of TICK_BANDS).
float hz_of_x(float x) {
    int third = static_cast<int>(x * 3.0f);
    third = (third > 2) ? 2 : (third < 0 ? 0 : third);
    const float lo = tempo::TICK_BANDS[third][0], hi = tempo::TICK_BANDS[third][1];
    return lo * std::pow(hi / lo, x * 3.0f - static_cast<float>(third));
}

// The partials' indices in the order they take their turns: by their octave from the centre at `cx`, read back off the
// strip and taken to the nearest of WIDE_PARTIAL_TURNS, in that order (a tie keeps the given order).
void partial_turns(const Features& f, int np, int* order) {
    const float fc = hz_of_x(f.wide_at[0][0]);
    int rank[kMaxWideAt];
    for (int i = 0; i < np; ++i) {
        const float octave = std::log2(hz_of_x(f.wide_at[1 + i][0]) / fc);
        int best = 0;
        float best_d = std::fabs(W::WIDE_PARTIAL_TURNS[0] - octave);
        for (int j = 1; j < 6; ++j) {
            const float d = std::fabs(W::WIDE_PARTIAL_TURNS[j] - octave);
            if (d < best_d) {
                best = j;
                best_d = d;
            }
        }
        rank[i] = best;
        order[i] = i;
    }
    for (int a = 1; a < np; ++a) {  // a stable insertion sort by rank
        const int v = order[a];
        int b = a - 1;
        while (b >= 0 && rank[order[b]] > rank[v]) {
            order[b + 1] = order[b];
            --b;
        }
        order[b + 1] = v;
    }
}

// A spark queued at the draw at show time `now` for `t_due`, stored on the draw the Python's float64 show clock lands it
// on: the first draw j (now + j / draw_fps) with t_due <= its time + half a frame + SPARK_DUE_EPS_S. The Python's draw times
// are k / draw_fps in float64, so its test is exact to 1e-6 s; here Features.t is a float32, whose grain (3.05e-5 s in
// [256, 480) after the show rebase) is 30 x SPARK_DUE_EPS_S, and a glint on a half-frame edge (the 25 ms one at 100 fps,
// four of a 9-glint burst at 200) would land a frame late at random if t_due were compared with the float draw times
// as it is. On the grid, take_due's test has half a frame of margin either side. Every offset the show schedules is either
// exactly on a half-frame edge or 1.2e-4 s or more from one at 25-200 fps, so the decision is the Python's.
double on_draw(const EffectState& s, double now, double t_due) {
    const double fps = static_cast<double>(s.draw_fps);
    const double j = std::ceil((t_due - now - dbl(W::SPARK_DUE_EPS_S)) * fps - 0.5);
    return now + (j > 0.0 ? j : 0.0) / fps;
}

void enqueue(EffectState& s, double now, double t_due, float x, float amount, float sigma, bool glint) {
    if (s.pending_n == kQueueMax) {  // past WIDE_QUEUE_MAX the oldest are dropped
        for (int i = 1; i < kQueueMax; ++i) s.pending[i - 1] = s.pending[i];
        --s.pending_n;
    }
    s.pending[s.pending_n++] = Spark{on_draw(s, now, t_due), x, amount, sigma, glint};
}

// A wide hit's interlaced sparks in show time (the module's WIDE_BURST_* comment): the centre now, the burst's glints
// outward from 5 to 25 ms on alternate sides, the partials taking turns from 10 ms. Queued earliest first.
void schedule_interlaced(const Features& f, EffectState& s, int count, float level, float scale) {
    constexpr int kMax = 1 + W::WIDE_BURST_N_MAX + kMaxWideAt;
    Spark sp[kMax];
    int ns = 0;
    const float cx = f.wide_at[0][0];
    const int np = ((f.n_wide_at < kMaxWideAt) ? f.n_wide_at : kMaxWideAt) - 1;
    const double now = dbl(f.t);
    const float strength = clip01(f.wide);
    sp[ns++] = Spark{now, cx, W::WIDE_GAIN * level, W::WIDE_SIGMA, false};
    const int n = W::WIDE_BURST_N + static_cast<int>(std::nearbyint(static_cast<double>(W::WIDE_BURST_N_MAX - W::WIDE_BURST_N) * dbl(strength)));
    const float reach = W::WIDE_BURST_REACH * (W::WIDE_BURST_SOFT + (1.0f - W::WIDE_BURST_SOFT) * strength);
    const float glint = W::WIDE_GLINT_AMOUNT * level * pymin(1.0f, W::WIDE_GLINT_S * static_cast<float>(s.draw_fps));
    for (int k = 0; k < n; ++k) {
        const double after = dbl(W::WIDE_BURST_FROM_S) + (dbl(W::WIDE_BURST_TO_S) - dbl(W::WIDE_BURST_FROM_S)) * k / (n - 1);
        const float side = ((count + k) % 2 == 0) ? 1.0f : -1.0f;
        const float at = scatter(cx, count, k, reach * static_cast<float>(after) / W::WIDE_BURST_REACH_S, true, cx, side,
                                 W::WIDE_BURST_JITTER);
        sp[ns++] = Spark{now + after, at, glint, W::TICK_SIGMA, true};
    }
    int order[kMaxWideAt];
    partial_turns(f, np, order);
    for (int i = 0; i < np; ++i) {
        const float px = f.wide_at[1 + order[i]][0], ps = f.wide_at[1 + order[i]][1];
        sp[ns++] = Spark{now + dbl(W::WIDE_PARTIAL_FROM_S) + i * dbl(W::WIDE_PARTIAL_STEP_S), px, W::WIDE_GAIN * ps * scale,
                         W::TICK_SIGMA, false};
    }
    for (int a = 1; a < ns; ++a) {  // sorted by time, stable
        const Spark v = sp[a];
        int b = a - 1;
        while (b >= 0 && sp[b].t_due > v.t_due) {
            sp[b + 1] = sp[b];
            --b;
        }
        sp[b + 1] = v;
    }
    for (int i = 0; i < ns; ++i) enqueue(s, now, sp[i].t_due, sp[i].x, sp[i].amount, sp[i].sigma, sp[i].glint);
}

// A wide hit this frame: its sparks queued in show time, as the three-frame constellation or, with interlace, the
// interlaced animation.
void schedule_wide(const Features& f, EffectState& s) {
    if (f.wide <= 0.0f || f.n_wide_at < 1) return;
    s.bursts += 1;
    const int count = s.bursts;
    const float cx = f.wide_at[0][0], cs = f.wide_at[0][1];
    const int np = ((f.n_wide_at < kMaxWideAt) ? f.n_wide_at : kMaxWideAt) - 1;
    // every counted hit shows at least WIDE_DRAW_FLOOR bright, as a tick does (TICK_FLOOR); its partials keep their share
    const float level = W::WIDE_DRAW_FLOOR + (1.0f - W::WIDE_DRAW_FLOOR) * clip01(f.wide);
    const float scale = (cs > 0.0f) ? level / cs : 0.0f;
    if (s.interlace) {
        schedule_interlaced(f, s, count, level, scale);
        return;
    }
    const double now = dbl(f.t), one = on_grid(f, s, 1.0), two = on_grid(f, s, 2.0);
    enqueue(s, now, now, cx, W::WIDE_GAIN * level, W::WIDE_SIGMA, false);
    for (int i = 0; i < np; ++i) {
        enqueue(s, now, (i == 0) ? now : one, f.wide_at[1 + i][0], W::WIDE_GAIN * f.wide_at[1 + i][1] * scale, W::TICK_SIGMA, false);
    }
    for (int k = 0; k < W::WIDE_FILLERS + W::WIDE_FILLERS / 2; ++k) {
        const bool late = k >= W::WIDE_FILLERS;
        const float amount = W::WIDE_FILLER_AMOUNT * level * (late ? 0.5f : 1.0f);
        const int a = k % (np + 1);
        const float anchor = (a == 0) ? cx : f.wide_at[a][0];
        enqueue(s, now, late ? two : one, scatter(anchor, count, k, W::WIDE_SCATTER, true, cx), amount, W::TICK_SIGMA, false);
    }
}

// [wled] swarm: on a beat (the phase wrapping, a tempo on both frames) the clock is sure of, in lively music, SWARM_N tiny
// sparks round the loudest third's centre over three 50 fps frames, in show time.
void schedule_swarm(const Features& f, EffectState& s) {
    if (!f.swarm) {
        s.swarm_phase = -1.0f;
        s.swarm_bpm = 0.0f;
        return;
    }
    const bool wrapped = s.swarm_bpm > 0.0f && f.bpm > 0.0f && f.phase < s.swarm_phase - 0.5f;
    s.swarm_phase = f.phase;
    s.swarm_bpm = f.bpm;
    if (!(wrapped && f.confidence >= W::SWARM_CONF && f.lock >= W::SWARM_LOCK && f.mood >= W::SWARM_MOOD)) return;
    s.bursts += 1;
    int loudest = 0;  // np.argmax: the first of the largest
    for (int b = 1; b < 3; ++b) {
        if (f.levels[b] > f.levels[loudest]) loudest = b;
    }
    const float at = W::BAND_CENTRES[loudest];
    for (int k = 0; k < W::SWARM_N; ++k) {
        enqueue(s, dbl(f.t), on_grid(f, s, 3.0 * k / W::SWARM_N), scatter(at, s.bursts, k, W::SWARM_SCATTER), W::SWARM_AMOUNT, W::TICK_SIGMA,
                false);
    }
}

// The queued sparks due at the draw at show time `now` (within half a draw frame of it, or past), taken off the queue in the
// order they were queued. Returns how many (in `due`).
int take_due(EffectState& s, double now, Spark* due) {
    if (s.pending_n == 0) return 0;
    const double edge = now + 0.5 / s.draw_fps + dbl(W::SPARK_DUE_EPS_S);
    int nd = 0, keep = 0;
    for (int i = 0; i < s.pending_n; ++i) {
        if (s.pending[i].t_due <= edge) {
            due[nd++] = s.pending[i];
        } else {
            s.pending[keep++] = s.pending[i];
        }
    }
    s.pending_n = keep;
    return nd;
}

// The pixels [lo, hi) a hit's Gaussian of `sigma` at `at` can light: the loops below add nothing past 10 sigma (their
// d * d > 100 test), and x is i / (n - 1), rising, so that is at +- 10 sigma and a pixel more each side (a margin of a pixel
// step over float rounding; the test stays in the loop, so the sum is the full loop's exactly). Mirrored (x V-shaped), an
// `at` that is not finite, or one pixel: every pixel.
inline void hit_span(float at, float sigma, int n, bool mirror, int& lo, int& hi) {
    lo = 0;
    hi = n;
    if (mirror || n < 2 || !std::isfinite(at)) return;
    const float last = static_cast<float>(n - 1);
    const float a = npclip((at - 10.0f * sigma) * last, -2.0f, last + 2.0f);
    const float b = npclip((at + 10.0f * sigma) * last, -2.0f, last + 2.0f);
    lo = static_cast<int>(fast_floor(a)) - 1;
    hi = -static_cast<int>(fast_floor(-b)) + 2;  // ceil(b) + 2: one past the last pixel lit, and one to spare
    if (lo < 0) lo = 0;
    if (hi > n) hi = n;
}

// Adds the Gaussian light of the due sparks of one kind (or every kind, kind < 0) to out, dimmed by the mood as the sparks
// are, each `width` (spark_width) x its sigma; with `clear` the brightest spark at a pixel rather than the sum.
void spark_light(const Spark* due, int nd, const float* x, int n, bool mirror, float m, int kind, float width, bool clear,
                 float* out) {
    const float dim = 1.0f - W::WIDE_CALM_FAVOUR * m;
    for (int k = 0; k < nd; ++k) {
        if (kind >= 0 && (due[k].glint ? 1 : 0) != kind) continue;
        const float scale = due[k].amount * dim;
        const float sigma = due[k].sigma * width;
        const float inv_sigma = 1.0f / sigma;
        int lo, hi;
        hit_span(due[k].x, sigma, n, mirror, lo, hi);
        for (int i = lo; i < hi; ++i) {
            const float d = (x[i] - due[k].x) * inv_sigma;
            if (d * d > 100.0f) continue;  // beyond 10 sigma the Gaussian is < 2e-22: nothing to add
            const float v = scale * gauss(d * d);
            out[i] = clear ? ((v > out[i]) ? v : out[i]) : out[i] + v;
        }
    }
}

// One hit's light v into a pixel: added; with clear_hits the brighter of the two, and (the rise path, `glow` given) only
// what it adds above the glow already showing, in impulse units (glow x gain).
inline void put_hit(float& out, float v, bool clear, const float* glow, int i, float gain) {
    if (!clear) {
        out += v;
        return;
    }
    if (glow != nullptr) v -= glow[i] * gain;
    if (v > out) out = v;
}

// Each tick's and echo's Gaussian, added into out with `gain` on top of its own amount (1 without inertia, the rise gain
// with it: a hit goes into the rise buffer, which drains into the glow). clear_hits: the brighter of the hit and what is
// in out, not the sum; `glow` (the rise path only) is the light already showing, which a hit tops up to its own peak
// rather than stacking on (wled_effects._gather_rising).
void add_hits(const Features& f, int n, float m, float gain, const float* x, const EffectState& s, const float* glow,
              float* out) {
    const bool clear = s.clear_hits;
    const float sigma = W::TICK_SIGMA * s.spark_width;
    const float inv_sigma = 1.0f / sigma;
    const int nt = (f.n_ticks < kMaxTicks) ? f.n_ticks : kMaxTicks;
    int group[kMaxTicks];
    float drawn[kMaxTicks];
    tick_groups(f, nt, group, drawn);
    for (int k = 0; k < nt; ++k) {
        const float tick_x = f.ticks[k][0], strength = f.ticks[k][1];
        float amount = W::TICK_FLOOR + (1.0f - W::TICK_FLOOR) * clip01(strength);
        if (!clear) amount /= std::sqrt(static_cast<float>(group[k]));
        const float soloing = s.solo * kMidOnly.at(tick_x);
        amount *= 1.0f + W::SOLO_TICK_BOOST * soloing;
        const float g = gain * amount * (1.0f - W::TICK_CALM_FAVOUR * m * (1.0f - soloing));
        int lo, hi;
        hit_span(drawn[k], sigma, n, s.x_mirror, lo, hi);
        for (int i = lo; i < hi; ++i) {
            const float d = (x[i] - drawn[k]) * inv_sigma;
            if (d * d > 100.0f) continue;  // beyond 10 sigma the Gaussian is < 2e-22: nothing to add
            put_hit(out[i], g * gauss(d * d), clear, glow, i, gain);
        }
    }
    const int ne = (f.n_echoes < kMaxEchoes) ? f.n_echoes : kMaxEchoes;
    for (int k = 0; k < ne; ++k) {
        const float echo_x = f.echoes[k][0], strength = f.echoes[k][1];
        int lo, hi;
        hit_span(echo_x, sigma, n, s.x_mirror, lo, hi);
        for (int i = lo; i < hi; ++i) {
            const float d = (x[i] - echo_x) * inv_sigma;
            if (d * d > 100.0f) continue;
            put_hit(out[i], gain * strength * gauss(d * d), clear, glow, i, gain);
        }
    }
}

// The afterglow for this frame (s.hit_tau): TICK_TAU_S, or with clear_hits DENSE_TAU_SHARE of the eased gap between frames
// carrying a hit (a tick, an echo, a wide hit), DENSE_TAU_MIN..TICK_TAU_S. A pause counts as a long gap at once.
void update_hit_tau(const Features& f, EffectState& s) {
    if (!s.clear_hits) {
        s.hit_tau = W::TICK_TAU_S;
        return;
    }
    if (f.n_ticks > 0 || f.n_echoes > 0 || f.wide > 0.0f) {
        if (s.have_hit_last && f.t > s.hit_last_t) s.hit_gap += (f.t - s.hit_last_t - s.hit_gap) * W::DENSE_GAP_EASE;
        s.hit_last_t = f.t;
        s.have_hit_last = true;
    }
    const float gap = s.have_hit_last ? pymax(s.hit_gap, f.t - s.hit_last_t) : s.hit_gap;
    s.hit_pace = gap;
    s.hit_tau = pymin(W::TICK_TAU_S, pymax(W::DENSE_TAU_MIN, W::DENSE_TAU_SHARE * gap));
}

// Per pixel 0..1: each hit adds a narrow glow at its x, fading over TICK_TAU_S (clear_hits: over hit_tau). Returns the glow as drawn.
const float* tick_glow(const Features& f, int n, float m, float dt, EffectState& s) {
    float* glow = s.tick_glow;
    const float* x = s.x;
    if (s.tick_n != n) {
        for (int i = 0; i < kMaxPixels; ++i) glow[i] = s.tick_in[i] = 0.0f;
        s.tick_n = n;
    }
    update_hit_tau(f, s);
    const bool clear = s.clear_hits;
    if (s.inertia) {
        // Each hit is an impulse into the rise buffer (tick_in), which drains into the glow over TICK_RISE_S while the glow
        // fades over TICK_TAU_S, so a hit grows to today's height ~24 ms on (TICK_RISE_GAIN) rather than popping on. A glint
        // is drawn for this frame only and never stored. The state is never clipped; the copy drawn is.
        const inertia::RiseDecay rd = inertia::rise_decay_coeffs(dt, W::TICK_RISE_S, s.hit_tau);
        // every hit peaks as high at any tau
        const float gain = (s.hit_tau == W::TICK_TAU_S) ? W::TICK_RISE_GAIN : 1.0f / inertia::peak_gain(W::TICK_RISE_S, s.hit_tau);
        float* inflow = s.tick_in;
        for (int i = 0; i < n; ++i) {
            inertia::rise_decay(inflow[i], glow[i], rd);
            if (glow[i] < kGlowFlush) glow[i] = 0.0f;
            if (inflow[i] < kGlowFlush) inflow[i] = 0.0f;
        }
        add_hits(f, n, m, gain, x, s, glow, inflow);
        schedule_swarm(f, s);
        float* out = s.glow_out;
        for (int i = 0; i < n; ++i) out[i] = glow[i];
        if (f.wide > 0.0f || s.pending_n > 0) {  // nothing below runs without a wide hit or a swarm
            schedule_wide(f, s);
            Spark due[kQueueMax];
            const int nd = take_due(s, dbl(f.t), due);
            if (nd > 0) {
                float lit[kMaxPixels] = {};
                spark_light(due, nd, x, n, s.x_mirror, m, 0, s.spark_width, clear, lit);
                for (int i = 0; i < n; ++i) put_hit(inflow[i], gain * lit[i], clear, glow, i, gain);
                for (int i = 0; i < n; ++i) lit[i] = 0.0f;
                spark_light(due, nd, x, n, s.x_mirror, m, 1, s.spark_width, clear, lit);
                for (int i = 0; i < n; ++i) out[i] = clear ? ((lit[i] > glow[i]) ? lit[i] : glow[i]) : glow[i] + lit[i];
            }
        }
        for (int i = 0; i < n; ++i) out[i] = npmin(out[i], 1.0f);
        return out;
    }
    const float decay = std::exp(-dt / s.hit_tau);
    for (int i = 0; i < n; ++i) {
        glow[i] *= decay;
        if (glow[i] < kGlowFlush) glow[i] = 0.0f;
    }
    add_hits(f, n, m, 1.0f, x, s, nullptr, glow);
    schedule_swarm(f, s);
    if (f.wide > 0.0f || s.pending_n > 0) {  // nothing below runs without a wide hit or a swarm: the picture as it was
        schedule_wide(f, s);
        Spark due[kQueueMax];
        const int nd = take_due(s, dbl(f.t), due);
        spark_light(due, nd, x, n, s.x_mirror, m, -1, s.spark_width, clear, glow);  // a glint goes in like any spark here
    }
    for (int i = 0; i < n; ++i) glow[i] = npmin(glow[i], 1.0f);
    return glow;
}

void make_kernel(float sigma_px, int& radius, float* kernel) {
    radius = static_cast<int>(std::ceil(3.0f * sigma_px));
    float sum = 0.0f;
    for (int t = -radius; t <= radius; ++t) {
        const float r = static_cast<float>(t) / sigma_px;
        const float v = std::exp(-0.5f * (r * r));
        kernel[t + radius] = v;
        sum += v;
    }
    for (int t = 0; t < 2 * radius + 1; ++t) kernel[t] /= sum;
}

// np.convolve(v, kernel, mode="same"): zero beyond the ends.
void blur(const float* v, int n, int radius, const float* kernel, float* out) {
    for (int i = 0; i < n; ++i) {
        float acc = 0.0f;
        const int lo = (i - radius > 0) ? i - radius : 0;
        const int hi = (i + radius < n - 1) ? i + radius : n - 1;
        for (int j = lo; j <= hi; ++j) acc += v[j] * kernel[j - i + radius];
        out[i] = acc;
    }
}

// Add the ticks' glow, and take the same light back from the picture in a soft ring around them; a ringing crash
// cymbal flashes the treble end white while the rest of the picture dims, so it stands out.
void apply_ticks(float* rgb, const Features& f, int n, float m, float dt, EffectState& s) {
    const float* x = s.x;
    float c;
    if (s.inertia) {  // the crash springs toward its level: it swells in and rings out
        c = clip01(s.springs.crash.follow((f.crash > 0.0f) ? clip01(f.crash) : 0.0f, dt));
    } else {
        c = (f.crash > 0.0f) ? pymin(1.0f, f.crash) : 0.0f;
    }
    if (c > 0.0f) {
        for (int i = 0; i < n; ++i) {
            float reach = npclip((x[i] - W::CRASH_FROM) * kInvCrashSpan, 0.0f, 1.0f);
            reach = reach * reach * (3.0f - 2.0f * reach);
            const float duck = 1.0f - W::CRASH_DUCK * c * (1.0f - reach);
            float hue[3];
            if (s.have_hit_hue) hit_tint(s, i, hue);  // colour_hits: the crash in the picture's colour where it lands
            const float* crash = s.have_hit_hue ? hue : W::TICK_COLOUR_TREBLE;
            for (int ch = 0; ch < 3; ++ch) {
                rgb[3 * i + ch] = rgb[3 * i + ch] * duck + W::CRASH_GAIN * c * reach * crash[ch];
            }
        }
    }
    const float* glow = tick_glow(f, n, m, dt, s);
    bool any = false;
    for (int i = 0; i < n; ++i) any = any || (glow[i] != 0.0f);
    if (!any) return;
    const float step = (n > 1) ? std::fabs(x[1] - x[0]) : 1.0f;
    const float denom = pymax(step, 1e-9f);
    if (s.kernel_step != denom) {  // the kernels depend on the pixel step (n and mirror), so they are cached on it
        make_kernel(W::TICK_SURROUND_SIGMA / denom, s.kernel_r[0], s.kernel[0]);
        make_kernel(W::TICK_CORE_SIGMA / denom, s.kernel_r[1], s.kernel[1]);
        s.kernel_step = denom;
    }
    blur(glow, n, s.kernel_r[0], s.kernel[0], s.blur_a);
    blur(glow, n, s.kernel_r[1], s.kernel[1], s.blur_b);
    float under = 0.0f;  // the picture's light the ring falls on
    float added = 0.0f;
    const float tick_gain = s.clear_hits ? W::CLEAR_TICK_GAIN : W::TICK_GAIN;
    float hue[3];
    for (int i = 0; i < n; ++i) {
        s.ring[i] = pymax(0.0f, s.blur_a[i] - s.blur_b[i]);
        under += ((rgb[3 * i] + rgb[3 * i + 1] + rgb[3 * i + 2]) * kThird) * s.ring[i];
        const float* tint = (x[i] >= 2.0f / 3.0f) ? W::TICK_COLOUR_TREBLE : W::TICK_COLOUR;
        if (s.have_hit_hue) {
            hit_tint(s, i, hue);
            tint = hue;
        }
        const float g = tick_gain * glow[i];
        added += ((g * tint[0]) + (g * tint[1]) + (g * tint[2])) * kThird;
    }
    float depth = 0.0f;
    const bool dip = under > 1e-9f;
    if (dip) depth = pymin(W::TICK_DIP_MAX, W::TICK_CONSERVE * added / under);
    for (int i = 0; i < n; ++i) {
        const float* tint = (x[i] >= 2.0f / 3.0f) ? W::TICK_COLOUR_TREBLE : W::TICK_COLOUR;
        if (s.have_hit_hue) {
            hit_tint(s, i, hue);
            tint = hue;
        }
        const float g = tick_gain * glow[i];
        const float keep = dip ? npclip(1.0f - depth * s.ring[i], 0.0f, 1.0f) : 1.0f;
        for (int ch = 0; ch < 3; ++ch) rgb[3 * i + ch] = rgb[3 * i + ch] * keep + g * tint[ch];
    }
}

// HSV of an RGB triple: hue (turns), saturation, value. mx == r is tested first (then g, then b).
inline void hue_sat_value(float r, float g, float b, float& h, float& sat, float& val) {
    const float mx = pymax(pymax(r, g), b), mn = pymin(pymin(r, g), b);
    const float d = mx - mn;
    const float safe = (d > 0.0f) ? d : 1.0f;
    float h6;
    if (mx == r) {
        h6 = (g - b) / safe;
        h6 = h6 - 6.0f * std::floor(h6 / 6.0f);  // % 6.0
    } else if (mx == g) {
        h6 = (b - r) / safe + 2.0f;
    } else {
        h6 = (r - g) / safe + 4.0f;
    }
    h = frac01(h6 / 6.0f);
    sat = (mx > 0.0f) ? d / mx : 0.0f;
    val = mx;
}

// The coloured glow's colour at full value: the hue of the picture around a pixel (each channel blurred with sigma
// max(1, 0.06 n) px) turned by lean * MELODY_GLOW_LEAN_HUE, saturation at least MELODY_GLOW_SAT_MIN. glow_colours_begin blurs
// the picture into the scratch (apply_ticks is over, so ring, blur_b and glow_out are free; blur_a holds a channel), then
// GlowColours::at gives a pixel's colour.
struct GlowColours {
    const float* chan[3];
    float mh, ms;
    bool mean_ok;
    float turn;
    void at(int i, float* out) const {
        float h, sat, v;
        hue_sat_value(chan[0][i], chan[1][i], chan[2][i], h, sat, v);
        if (v < 0.02f || sat < 0.08f) {  // nothing coloured near: the strip's own mean hue (amber if that is dull too)
            h = mean_ok ? mh : 0.1f;
            sat = mean_ok ? ms : 0.0f;
        }
        hsv_to_rgb(h + turn, pymax(sat, W::MELODY_GLOW_SAT_MIN), 1.0f, out[0], out[1], out[2]);
    }
};

GlowColours glow_colours_begin(const float* rgb, int n, float lean, EffectState& s) {
    if (s.glow_kernel_n != n) {
        const float sigma = pymax(1.0f, W::MELODY_GLOW_LOCAL_SIGMA * static_cast<float>(n));
        make_kernel(sigma, s.glow_kernel_r, s.glow_kernel);
        s.glow_kernel_n = n;
    }
    GlowColours g;
    float* chan[3] = {s.ring, s.blur_b, s.glow_out};
    float mean[3] = {0.0f, 0.0f, 0.0f};
    for (int c = 0; c < 3; ++c) {
        for (int i = 0; i < n; ++i) {
            s.blur_a[i] = rgb[3 * i + c];
            mean[c] += rgb[3 * i + c];
        }
        blur(s.blur_a, n, s.glow_kernel_r, s.glow_kernel, chan[c]);
        mean[c] /= static_cast<float>(n);
        g.chan[c] = chan[c];
    }
    float mv;
    hue_sat_value(mean[0], mean[1], mean[2], g.mh, g.ms, mv);
    g.mean_ok = mv > 0.01f && g.ms >= 0.08f;
    g.turn = W::MELODY_GLOW_LEAN_HUE * npclip(lean, -1.0f, 1.0f);
    return g;
}

// [wled] colour_hits: per pixel, the colour a flash takes there -- the melody glow's local hue at rest, as a HIT_SAT tint
// (the hue only is kept; hit_tint builds the colour where it is used). The Python's round trip through the colour keeps.
void hit_colours(const float* rgb, int n, EffectState& s) {
    const GlowColours g = glow_colours_begin(rgb, n, 0.0f, s);
    for (int i = 0; i < n; ++i) {
        float c[3], sat, v;
        g.at(i, c);
        hue_sat_value(c[0], c[1], c[2], s.hit_hue[i], sat, v);
    }
}

// The bend's signed speed, eased (up positive), and s.glow_motion, 0..1: how fast the pitch moves, eased with an attack and a
// decay (a bend lights the glow, a held note leaves it dim). Returns the lean, -1..1.
float update_glow_motion(const Features& f, float dt, EffectState& s) {
    const float bend = finite(f.melody_bend);
    if (s.have_glow_bend && dt > 0.0f) {
        const float rate = npclip(100.0f * (bend - s.glow_bend) / dt, -W::MELODY_GLOW_LEAN_MAX_CENTS_S, W::MELODY_GLOW_LEAN_MAX_CENTS_S);
        s.glow_vel += (rate - s.glow_vel) * (1.0f - std::exp(-dt / W::MELODY_GLOW_LEAN_TAU_S));
        const float aim = clip01((std::fabs(s.glow_vel) - W::MELODY_GLOW_MOTION_DEAD_CENTS_S)
                                 / (W::MELODY_GLOW_MOTION_FULL_CENTS_S - W::MELODY_GLOW_MOTION_DEAD_CENTS_S));
        const float tau = (aim > s.glow_motion) ? W::MELODY_GLOW_MOTION_ATTACK_S : W::MELODY_GLOW_MOTION_DECAY_S;
        s.glow_motion += (aim - s.glow_motion) * (1.0f - std::exp(-dt / tau));
    }
    s.glow_bend = bend;
    s.have_glow_bend = true;
    s.glow_lean = npclip(s.glow_vel / W::MELODY_GLOW_LEAN_FULL_CENTS_S, -1.0f, 1.0f);
    return s.glow_lean;
}

// Add the melody glow ([wled] melody_glow): painted along the path it took since last frame, so a fast slide is a
// smear, kept at the brightest of that and its fading trail; exactly the picture as it was without it. With
// melody_glow_colour (s.glow_colour) it is the picture's own hue, leaning with the bend, brighter as the pitch moves.
void apply_melody_glow(float* rgb, const Features& f, int n, float dt, EffectState& s) {
    if (!f.melody_glow) {
        s.have_melody_glow = false;
        s.have_glow_x = false;
#if PRPH_GLOW_COLOUR
        s.have_glow_rgb = false;
#endif
        s.glow_vel = 0.0f;
        s.have_glow_bend = false;
        s.glow_motion = 0.0f;
        s.glow_waves = 0.0f;
        s.glow_lit = false;
        return;
    }
    float* glow = s.melody_glow;
    const float* x = s.x;
    if (!s.have_melody_glow || s.melody_glow_n != n) {
        for (int i = 0; i < kMaxPixels; ++i) glow[i] = 0.0f;
        s.melody_glow_n = n;
#if PRPH_GLOW_COLOUR
        s.have_glow_rgb = false;
#endif
    }
    // clear_hits: a shorter smear in a dense fill (last frame's hit_tau; TICK_TAU_S when off)
    const float decay = std::exp(-dt / (s.clear_hits ? W::MELODY_GLOW_TAIL_S * s.hit_tau / W::TICK_TAU_S : W::MELODY_GLOW_TAIL_S));
    for (int i = 0; i < n; ++i) {
        glow[i] *= decay;
        if (glow[i] < kGlowFlush) glow[i] = 0.0f;
    }
    const float lead = smoothstep(ramp(finite(f.melody_weight), W::MELODY_YIELD_FROM, W::MELODY_YIELD_FULL));
    // The glow's gate is max(lead, MELODY_PRESENT_FLOOR * present); Features.melody_present is PC-only (the device has no
    // such field), so present is 0 here and the gate is the lead.
    const float present = 0.0f;
    const float gate = pymax(lead, W::MELODY_PRESENT_FLOOR * clip01(present));
    float place;
    if (f.melody_pin) {
        place = W::MELODY_WAVES_PER_SEMITONE * finite(f.melody_note) + W::MELODY_BEND_WAVES_PER_SEMITONE * finite(f.melody_bend);
    } else {
        place = W::MELODY_WAVES_PER_SEMITONE * finite(f.melody);
    }
    if (gate <= 0.0f) {  // dark: hold the place, and come back on at it
        s.glow_lit = false;
    } else if (s.glow_lit) {
        s.glow_waves += (place - s.glow_waves) * ease(dt, W::MELODY_GLIDE_S);
    } else {
        s.glow_waves = place;
        s.glow_lit = true;
    }
    const float at = pymin(1.0f - W::MELODY_GLOW_EDGE, pymax(W::MELODY_GLOW_EDGE, 0.5f + W::MELODY_GLOW_REACH * s.glow_waves));
    const bool colour = PRPH_GLOW_COLOUR && s.glow_colour;  // Core::init refuses it when compiled out
    [[maybe_unused]] const float lean = colour ? update_glow_motion(f, dt, s) : 0.0f;  // unused without PRPH_GLOW_COLOUR
    const float bright = colour ? W::MELODY_GLOW_MOTION_FLOOR + (1.0f - W::MELODY_GLOW_MOTION_FLOOR) * s.glow_motion : 1.0f;
    if (gate > 0.0f) {
        const float from = s.have_glow_x ? s.glow_x : at;
        const float lo = (at < from) ? at : from, hi = (at < from) ? from : at;  // sorted((from, at))
#if PRPH_GLOW_COLOUR
        GlowColours fresh{};
        if (colour) {
            if (!s.have_glow_rgb) {
                for (int i = 0; i < kMaxPixels * 3; ++i) s.glow_rgb[i] = 0.0f;
                s.have_glow_rgb = true;
            }
            fresh = glow_colours_begin(rgb, n, lean, s);
        }
#endif
        for (int i = 0; i < n; ++i) {
            const float off = pymax(0.0f, pymax(lo - x[i], x[i] - hi));  // the pixel's distance from the path
            const float d = off * kInvMelodyGlowSigma;
            float lit = 0.0f;
            if (d * d <= 100.0f) lit = W::MELODY_GLOW_LEVEL * gate * bright * gauss(d * d);
#if PRPH_GLOW_COLOUR
            if (colour && lit >= glow[i]) {  // each pixel of the trail keeps the colour it was lit in
                fresh.at(i, s.glow_rgb + 3 * i);
            }
#endif
            glow[i] = npmax(glow[i], lit);
        }
    }
    s.have_melody_glow = true;
    s.glow_x = at;
    s.have_glow_x = gate > 0.0f;
#if PRPH_GLOW_COLOUR
    if (colour && s.have_glow_rgb) {
        for (int i = 0; i < n; ++i) {
            // clear_hits: painted over the picture, so it shows its own colour and never washes it toward white
            const float keep = s.clear_hits ? 1.0f - pymin(glow[i], 1.0f) : 1.0f;
            for (int ch = 0; ch < 3; ++ch) {
                rgb[3 * i + ch] = s.clear_hits ? rgb[3 * i + ch] * keep + glow[i] * s.glow_rgb[3 * i + ch]
                                               : rgb[3 * i + ch] + glow[i] * s.glow_rgb[3 * i + ch];
            }
        }
        return;
    }
#endif
    for (int i = 0; i < n; ++i) {
        const float keep = s.clear_hits ? 1.0f - pymin(glow[i], 1.0f) : 1.0f;
        for (int ch = 0; ch < 3; ++ch) {
            rgb[3 * i + ch] = s.clear_hits ? rgb[3 * i + ch] * keep + glow[i] * W::MELODY_GLOW_COLOUR[ch]
                                           : rgb[3 * i + ch] + glow[i] * W::MELODY_GLOW_COLOUR[ch];
        }
    }
}

}  // namespace

void init_tables() {
    for (int j = 0; j < kGaussN; ++j) g_gauss[j] = std::exp(-0.5f * static_cast<float>(j) / static_cast<float>(kGaussSteps));
}

void Wave::add(float d) {
    frac += d;
    const float k = std::floor(frac);
    frac -= k;
    whole += static_cast<int32_t>(k);
}

void render(const Features& f, int n, bool mirror, EffectState& s, float* rgb) {
    if (n < 1) return;
    if (n > kMaxPixels) n = kMaxPixels;
    float* x = s.x;
    if (s.x_n != n || s.x_mirror != mirror) {  // the pixels' places follow n and mirror alone: kept until either changes
        if (mirror) {
            const float step = (n > 1) ? 2.0f / static_cast<float>(n - 1) : 0.0f;
            for (int i = 0; i < n; ++i) x[i] = std::fabs((i == n - 1 && n > 1) ? 1.0f : -1.0f + static_cast<float>(i) * step);
            for (int i = 0; i < n / 2; ++i) {  // exact float symmetry, not just to rounding
                const float v = (x[i] + x[n - 1 - i]) / 2.0f;
                x[i] = v;
                x[n - 1 - i] = v;
            }
        } else {
            for (int i = 0; i < n; ++i) x[i] = (i == n - 1 && n > 1) ? 1.0f : static_cast<float>(i) / static_cast<float>(n > 1 ? n - 1 : 1);
        }
        s.x_n = n;
        s.x_mirror = mirror;
    }

    const float dt = s.have_last_t ? pymin(W::MAX_DT_S, pymax(0.0f, f.t - s.last_t)) : 0.0f;
    s.last_t = f.t;
    s.have_last_t = true;
    // A drop (drums kicking in) is seen at any mood: it lifts the show toward wild for a few seconds.
    if (s.inertia) {  // the lift springs toward the drop's (decaying) envelope
        s.surge_raw = pymax(pymax(s.surge_raw * std::exp(-dt / W::SURGE_TAU_S), clip01(f.hit)), clip01(f.entrance));
        s.surge = s.springs.surge.follow(s.surge_raw, dt);
    } else {
        s.surge = pymax(pymax(s.surge * std::exp(-dt / W::SURGE_TAU_S), clip01(f.hit)), clip01(f.entrance));
    }
    const float m = pymax(smoothstep(f.mood), W::SURGE_LIFT * s.surge);
    // A band standing out from the rest of the song (a solo, a vocal) lifts its own part of the strip.
    const float lift[3] = {npclip(f.lift[0], 0.0f, 1.0f), npclip(f.lift[1], 0.0f, 1.0f), npclip(f.lift[2], 0.0f, 1.0f)};
    const float solo = update_solo(f, dt, s);
    const float bass = clip01(f.levels[0]);
    if (s.frame == 0 && dt == 0.0f) {
        s.bass_slow = bass;
    } else {
        s.bass_slow += (bass - s.bass_slow) * ease(dt, W::BASS_SLOW_TAU_S);
    }
    move_shadows(f, m, dt, s);

    // tinted_colour, then the rainbow
    float turn = base_hue(f, dt, s);
    const bool tinted = harmony_tint(f, dt, s);
    if (tinted) turn = tint_hue(turn, s.warm, s.tension);
    turn += rainbow_hue(f, dt, s);  // 0 unless [wled] rainbow: the lurches push the colours, which settle back

    // Layer B's inputs: the level curve follows the song's mood, not a drop's lift (which would cancel the drop's brightening)
    const float expo = 1.0f + (W::LEVEL_EXPAND_WILD - 1.0f) * smoothstep(f.mood);
    ShadowCtx ctx;
    float lv[3];
    for (int b = 0; b < 3; ++b) lv[b] = std::pow(npclip(f.levels[b], 0.0f, 1.0f), expo);
    ctx.lv = make_interp3(lv);
    ctx.lift = make_interp3(lift);
    // Where the shadows are drawn, and the beat's strength for their pinch and the ring: with inertia, where the shadows'
    // spring has got to (its error from shift_* kept as whole waves and a part, the pattern repeating every wave) and the
    // beat's sprung strength; else the shift and the beat as they are.
    float pinch_beat = f.beat;
    ctx.travel = s.shift_part;
    if (s.inertia) {
        inertia::Spring& sp = s.springs.shadow;
        if (!s.have_drawn) {  // the first frame starts at the target, at rest
            s.have_drawn = true;
            s.drawn_whole = s.shift_whole;
            s.drawn_part = s.shift_part;
        } else if (dt > 0.0f) {
            const float e0 = static_cast<float>(s.drawn_whole - s.shift_whole) + (s.drawn_part - s.shift_part);
            s.drawn_whole = s.shift_whole;
            s.drawn_part = s.shift_part + sp.advance(e0, dt);
        }
        ctx.travel = s.drawn_part;
        pinch_beat = clip01(s.springs.ring.follow(clip01(f.beat), dt));
    }
    ctx.pinch = 1.0f - W::SHADOW_BEAT_PINCH * clip01(pinch_beat);
    ctx.offsets = s.offset_amp != 0.0f;
    ctx.amp = s.offset_amp;
    ctx.clock = s.chase_travel;
    ctx.lead = make_interp3(s.band_lead);
    Gaps gaps;
    make_gaps(ctx, gaps);
    const Interp3 pulse = make_interp3(npclip(f.pulse[0], 0.0f, 1.0f), npclip(f.pulse[1], 0.0f, 1.0f), npclip(f.pulse[2], 0.0f, 1.0f));
    const float depth = W::PULSE_DEPTH * m * pymin(1.0f, pymax(0.0f, f.perc_share) / W::PERC_FULL);
    const float span = W::SPAN_DULL + (W::SPAN_BRIGHT - W::SPAN_DULL) * pymin(1.0f, pymax(0.0f, f.centroid));
    const float val_a = pymin(1.0f, W::CALM_FLOOR + s.bass_slow);
    const float beat = clip01(f.beat);
    const float front = 1.0f - beat;
    const float amp = s.inertia ? clip01(pinch_beat) : beat;  // inertia: the sprung strength, drawn where the beat itself has got to
    const float ring_gain = amp * (W::RING_BASE + W::RING_MOOD * m);

    // The look of a pixel's colour: the saturation scale (calm = washed toward white) and the brightness ceiling.
    auto look = [&](float xi, float lift_x, float& mx, float& sat, float& top) {
        const float mid_x = kMidOnly.at(xi);
        mx = npmax(npmax(m, W::CONTRAST_LIFT * lift_x), W::SOLO_MX * solo * mid_x);
        sat = W::SAT_CALM + (W::SAT_WILD - W::SAT_CALM) * mx;
        top = W::TOP_CALM + (W::TOP_WILD - W::TOP_CALM) * mx;
        if (tinted) {
            sat = npmin(1.0f, sat + W::TENSION_SAT * s.tension);
            top = npmin(1.0f, top * (1.0f + W::TENSION_GLOW * s.tension));
        }
    };
    // Layer C, the beat ring (white; colour_hits: the picture's colour where it lands, travelling from the bass end), then the
    // saturation scale and the brightness ceiling, into rgb.
    const bool hue = s.colour_hits;
    auto shade = [&](int i, float r, float g, float b, float sat, float top) {
        if (amp > 0.0f) {
            const float q = (x[i] - front) * kInvRingWidth;
            const float flash = ring_gain * gauss(2.0f * (q * q));  // exp(-q^2)
            if (hue) {
                float tint[3];
                hit_tint(s, i, tint);
                r += flash * tint[0];
                g += flash * tint[1];
                b += flash * tint[2];
            } else {
                r += flash;
                g += flash;
                b += flash;
            }
        }
        const float grey = pymax(pymax(r, g), b);
        const float sk = sat / W::CHASE_SAT;
        rgb[3 * i] = (grey + (r - grey) * sk) * top;
        rgb[3 * i + 1] = (grey + (g - grey) * sk) * top;
        rgb[3 * i + 2] = (grey + (b - grey) * sk) * top;
    };

    for (int i = 0; i < n; ++i) {
        const float xi = x[i];
        const float lift_x = ctx.lift.at(xi);
        float mx, sat, top;
        look(xi, lift_x, mx, sat, top);
        // Layer A: calm drifting gradient, brightness breathing with the slow bass
        float ar, ag, ab;
        hsv_to_rgb(turn + 0.15f * xi, W::DRIFT_SAT, val_a, ar, ag, ab);
        // Layer B: spectrum chase, bass on the left third and treble on the right
        const float pulse_x = pulse.at(xi);
        const float beats = 1.0f - depth + depth * pulse_x;  // wild and drum-heavy: dip between hits, flare on them
        const float level = npmax(ctx.lv.at(xi) * beats, W::LIFT_LEVEL * lift_x);  // a band standing out plays up
        const float chase = shadows(xi, ctx, gaps);
        float br, bg, bb;
        hsv_to_rgb(turn + span * xi + W::SOLO_HUE_SHIFT * lift_x, W::CHASE_SAT, level * chase, br, bg, bb);
        float r = (1.0f - mx) * ar + mx * br;
        float g = (1.0f - mx) * ag + mx * bg;
        float b = (1.0f - mx) * ab + mx * bb;
        if (hue) {  // the ring needs every pixel's flash colour, which is a blur of the whole mix: second pass below
            rgb[3 * i] = r;
            rgb[3 * i + 1] = g;
            rgb[3 * i + 2] = b;
        } else {
            shade(i, r, g, b, sat, top);
        }
    }
    s.have_hit_hue = hue;
    if (hue) {  // [wled] colour_hits: per pixel, the hue a flash takes (hit_colours), from the mix before the ring
        hit_colours(rgb, n, s);
        for (int i = 0; i < n; ++i) {
            float mx, sat, top;
            look(x[i], ctx.lift.at(x[i]), mx, sat, top);
            shade(i, rgb[3 * i], rgb[3 * i + 1], rgb[3 * i + 2], sat, top);
        }
    }

    // Layer D: ticks - every hit in any band glows briefly at its pitch, most when the music is sparse.
    // ... and Layer F, the melody glow (nothing without the option). With clear_hits the glow goes first, under the ticks, so
    // their ring carves it round each spark, and the picture dims as the drumming quickens so each hit pops.
    if (s.clear_hits) {
        const float busy = ramp(W::DUCK_FROM_S - s.hit_pace, 0.0f, W::DUCK_FROM_S - W::DUCK_FULL_S);  // last frame's pace: 0 sparse .. 1 busy
        const float duck = 1.0f - W::DENSE_DUCK * busy * pymin(1.0f, pymax(0.0f, f.perc_share) / W::PERC_FULL);
        for (int i = 0; i < 3 * n; ++i) rgb[i] = rgb[i] * duck;
        apply_melody_glow(rgb, f, n, dt, s);
        apply_ticks(rgb, f, n, m, dt, s);
    } else {
        apply_ticks(rgb, f, n, m, dt, s);
        apply_melody_glow(rgb, f, n, dt, s);
    }

    // Layer E: the drop accent. A wild song swells; any other song gets a white flash.
    float hit = clip01(f.hit);
    float swell = pymax(clip01(f.entrance), (f.mood > W::WILD_DROP_MOOD) ? hit : 0.0f);
    if (s.inertia) {  // both spring toward theirs: the drop swells in rather than jumping
        swell = pymax(0.0f, s.springs.swell.follow(swell, dt));
        hit = pymax(0.0f, s.springs.flash.follow(hit, dt));
    }
    const float scale = 1.0f + W::DROP_SWELL * swell;  // an entrance holds the swell about a bar, at any mood
    const bool flash = f.mood <= W::WILD_DROP_MOOD;
    const float white = W::DROP_FLASH * hit;
    const bool defer = s.white_soft || s.colour_hits;  // _final: the clamp comes after the whole-pixel scale / soft clip
    for (int j = 0; j < n; ++j) {
        float tint[3] = {1.0f, 1.0f, 1.0f};
        if (flash && hue) hit_tint(s, j, tint);  // colour_hits: the drop's flash in the picture's colour
        for (int ch = 0; ch < 3; ++ch) {
            float v = rgb[3 * j + ch] * scale;
            if (flash) v += white * tint[ch];
            rgb[3 * j + ch] = defer ? v : npclip(v, 0.0f, 1.0f);
        }
    }
    if (s.colour_hits) {  // a pixel over full is scaled down whole, keeping its hue, not clipped toward pastel
        for (int j = 0; j < n; ++j) {
            float* p = rgb + 3 * j;
            const float mx = pymax(1.0f, pymax(pymax(p[0], p[1]), p[2]));
            p[0] /= mx;
            p[1] /= mx;
            p[2] /= mx;
        }
    }
    if (s.white_soft) {  // [wled] white_soft: soft_clip_white on the final composite, before the 0..1 clamp
        const float span = W::WHITE_SOFT_CEIL - W::WHITE_SOFT_KNEE, inv = 1.0f / span;
        for (int j = 0; j < n; ++j) {
            float* p = rgb + 3 * j;
            const float w = std::fmin(std::fmin(p[0], p[1]), p[2]);
            if (w > W::WHITE_SOFT_KNEE) {
                const float d = W::WHITE_SOFT_KNEE + span * tanhf((w - W::WHITE_SOFT_KNEE) * inv) - w;
                p[0] += d; p[1] += d; p[2] += d;
            }
        }
        for (int i = 0; i < 3 * n; ++i) rgb[i] = npclip(rgb[i], 0.0f, 1.0f);
    } else if (s.colour_hits) {
        for (int i = 0; i < 3 * n; ++i) rgb[i] = npclip(rgb[i], 0.0f, 1.0f);
    }
    s.frame += 1;
}

void rebase(EffectState& s, float shift) {
    s.last_t -= shift;
    s.hit_last_t -= shift;
    s.freeze_from -= shift;
    for (int i = 0; i < s.pending_n; ++i) s.pending[i].t_due -= static_cast<double>(shift);
}

void upsample(const float* rgb, int n_virtual, int n_leds, float* out) {
    if (n_virtual < 1 || n_leds < 1) return;
    if (n_virtual == 1 || n_leds == 1) {
        for (int j = 0; j < n_leds; ++j)
            for (int ch = 0; ch < 3; ++ch) out[3 * j + ch] = rgb[ch];
        return;
    }
    const int num = n_virtual - 1, den = n_leds - 1;
    for (int j = 0; j < n_leds; ++j) {
        const int pos = j * num;
        int i0 = pos / den;
        const int rem = pos % den;
        if (i0 >= n_virtual - 1) {
            i0 = n_virtual - 1;
            for (int ch = 0; ch < 3; ++ch) out[3 * j + ch] = rgb[3 * i0 + ch];
            continue;
        }
        const float fr = static_cast<float>(rem) / static_cast<float>(den);
        for (int ch = 0; ch < 3; ++ch) {
            const float a = rgb[3 * i0 + ch], b = rgb[3 * (i0 + 1) + ch];
            out[3 * j + ch] = a + (b - a) * fr;
        }
    }
}

}  // namespace prph::effects
