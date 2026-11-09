// prph::effects -- port of prph_strk/wled_effects.py (render and every helper it calls), float only.
//
// The Python is the reference and the order of its state updates is kept exactly, because EffectState is
// order-sensitive. render() runs, in this order (each line is one Python call; the pixel arithmetic between them is
// pure, so it is folded into one per-pixel pass):
//   1. dt, update_surge (the drop's lift, sprung), m; the per-pixel energy is max(max(m, rise_energy), CONTRAST_LIFT x the
//      lift there)
//   2. move_shadows: speed (groove / free), the eased chase speed, the drop's freeze-and-snap, the travel and the flow, the
//      calm sway (only the beat moves them: lines are lights)
//   3. base_hue (the music's colour, on a circular spring), then rainbow_hue
//   4. drawn_shadows (the shadows' spring and the sprung beat)
//   5. the pixels: the spectrum chase in its shadows (their depth by the energy), the saturation scale and the brightness
//      ceiling by the energy, all three shaded by the mode (shade_by_mode: the minor key's and chord's shades eased first)
//   6. apply_melody_glow (the glow, its ring taken back from beside it, then its light painted over the picture), then
//      apply_ticks (update_hit_tau, step_dir_hits (the events' strikes and top-ups, the echoes), dir_light:
//      every flash a Dirichlet kernel, the clock's (beat spark, beat ring) stateless per draw; the dark lobes
//      darken the picture, then the brightest light is added)
//   7. drop_accent (the swell, sprung), _final (a pixel over full scaled down whole) and the clip.
//
// The drawing has no options (2026-11-03): it always runs on springs (inertia.h): the beat ring's strength, drop lift and
// swell, the colour (a circular spring) and where the shadows are drawn; every flash takes the picture's own colour; flashes
// combine by max and fade faster as they come faster. Every flash is a DirHit (docs/M3B_PLAN.md 1.4): its kernel's reach, N and
// collapse from the event, its age counted from `key` (the strike's peak), its life from `born`.
//
// Not bit for bit with the Python (docs/RENDER_LUT_PLAN.md, W6): the per-pixel Gaussians read a table (gauss(), 5.4e-7 at
// most) and the divides by constants are multiplies by their reciprocals; every decision is still the Python's.
//
// Kept although the device never sets them, being a few lines: the stereo `echoes` (the struct mirrors the dataclass).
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
// software expf the per-pixel Gaussians cost on the ESP32, docs/RENDER_LUT_PLAN.md 2c), less its curvature term: a chord of
// a convex curve lies above it by fr (1 - fr) h^2 / 2 x f'' and f'' = f / 4 here, so the read subtracts
// lin x fr (1 - fr) x h^2 / 8 (three flops). Without it the error was one-sided, up to h^2 / 8 x max|f''| = 1.2e-4 (at u = 0,
// +5.1e-6 on average): every Gaussian light read a little bright and every shadow a little deep, on the same pixels draw
// after draw, and the locked dither turned that steady bias into runs of same-sign flips wherever a light's fraction
// tracks the threshold's golden step (a glow fading 2.38 levels a draw at 200 fps: G2's 25-draw sum 5 on lead_scoops and
// lead_stepped_drums, 2026-11-04). With it: 5.4e-7 at most, mean 5e-10. Past kGaussMaxU the Gaussian is under 1.2e-7 and
// reads 0, as a NaN does. The table is DRAM .bss (not flash: cache misses), built by init_tables().
constexpr int kGaussSteps = 16;
constexpr float kGaussMaxU = 32.0f;
constexpr int kGaussN = static_cast<int>(kGaussMaxU) * kGaussSteps + 1;  // 513 floats, 2,052 B
float g_gauss[kGaussN];
constexpr float kGaussBow = 1.0f / (8.0f * kGaussSteps * kGaussSteps);  // h^2 / 8: the chord's bow over f = exp(-u / 2)

inline float gauss(float u) {
    if (!(u < kGaussMaxU)) return 0.0f;
    const float k = u * static_cast<float>(kGaussSteps);  // u >= 0, so the cast is the floor; k < 512, so i + 1 <= 512
    const int i = static_cast<int>(k);
    const float fr = k - static_cast<float>(i);
    const float lin = g_gauss[i] + (g_gauss[i + 1] - g_gauss[i]) * fr;
    return lin - lin * fr * (1.0f - fr) * kGaussBow;
}

// The divides by constants as multiplies (an ulp each, 2d).
constexpr float kInvMelodyGlowSigma = 1.0f / W::MELODY_GLOW_SIGMA;
constexpr float kThird = 1.0f / 3.0f;

inline float smoothstep(float x) {
    x = pymin(1.0f, pymax(0.0f, x));
    return x * x * (3.0f - 2.0f * x);
}

inline float ramp(float x, float lo, float hi) { return pymin(1.0f, pymax(0.0f, (x - lo) / (hi - lo))); }

// The show-time edge render() tests on float32 times (the freeze's FREEZE_S since the drop) falls exactly on a draw at
// every draw rate but 25 fps, where the float64 clock decides it by its own ulps (mostly the exact answer) and a float32
// one by its grain (3.05e-5 s in [256, 480) s): at random. This much earlier, it gives the exact answer every time, as
// tools/esp_profile.py's float32 reference does (f32_time_edges). Far under any draw period, and over the grain of a show
// time under 512 s.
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
    float pinch;       // 1 - SHADOW_BEAT_PINCH * beat
    float travel;      // the shift's part within a wave (the pattern repeats every wave)
};

inline float shadow_width(float centre, const ShadowCtx& c) {
    const float here = c.lv.at(centre);
    float width = W::SHADOW_W_QUIET + (W::SHADOW_W_LOUD - W::SHADOW_W_QUIET) * here;
    width *= c.pinch;
    return width;
}

// A gap's shadow width depends on its home (index + 0.5) alone, and a frame's pixels fall in a handful of gaps (pos spans
// CHASE_CYCLES waves), so it is worked out once a frame per gap (Gaps) rather than per pixel: the same operations on the
// same operands, so bit for bit. It is kept as its reciprocal: a pixel multiplies (an ulp off the divide).
inline float gap_inv_width(float home, const ShadowCtx& c) {
    // the Python's (index + 0.5 + travel) / cycles
    return 1.0f / shadow_width(npclip((home + c.travel) / W::CHASE_CYCLES, 0.0f, 1.0f), c);
}

// The gaps of a frame, index = floor(pos) for x in [0, 1] (pos rises with x, so floor(0 - travel) .. floor(cycles - travel)).
constexpr int kMaxGaps = 8;
static_assert(W::CHASE_CYCLES + 2.0f <= static_cast<float>(kMaxGaps), "the gap table holds a frame's gaps");
struct Gaps {
    int lo = 0, n = 0;  // n = 0: no table (a travel too large for the int index), shadows() works each gap out itself
    float inv_width[kMaxGaps];
};

void make_gaps(const ShadowCtx& c, Gaps& g) {
    g.n = 0;
    if (!(std::fabs(c.travel) < 4194304.0f)) return;  // 2^22: every pos and its floor fit an int exactly (and not a NaN)
    const float cycles = W::CHASE_CYCLES;
    const int lo = static_cast<int>(fast_floor(cycles * 0.0f - c.travel));
    const int hi = static_cast<int>(fast_floor(cycles * 1.0f - c.travel));
    if (hi - lo + 1 > kMaxGaps) return;
    g.lo = lo;
    g.n = hi - lo + 1;
    for (int r = 0; r < g.n; ++r) g.inv_width[r] = gap_inv_width(static_cast<float>(lo + r) + 0.5f, c);
}

// 1 = lit, down to 1 - depth at a shadow's centre (wled_effects.shadows; `depth` is SHADOW_DEPTH x the energy's share).
inline float shadows(float x, const ShadowCtx& c, const Gaps& g, float depth) {
    const float pos = W::CHASE_CYCLES * x - c.travel;
    const float index = fast_floor(pos);
    const int row = (g.n > 0) ? static_cast<int>(index) - g.lo : -1;  // a table means |travel| < 2^22: the cast is exact
    const float inv_width = (row >= 0 && row < g.n) ? g.inv_width[row] : gap_inv_width(index + 0.5f, c);
    const float d = pos - index - 0.5f;
    const float r = d * inv_width;
    return 1.0f - depth * gauss(r * r);
}

// -- state updates ---------------------------------------------------------------------------------------------------

// The shadows move only with the beat (the clock, the groove, a drop's freeze and snap): a line of the music is a light
// (the melody glow), never a push of the shadows.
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
        } else {  // the clock's own beat
            speed += 1.0f * f.bpm / 60.0f * W::BEAT_STEP * (1.0f - clip01(f.phase));
        }
    } else {  // no tempo yet: free-running, faster as the mood rises
        speed = free_speed;
    }
    if (!s.have_chase_speed) {
        s.chase_speed = speed;
        s.have_chase_speed = true;
    }
    s.chase_speed += (speed - s.chase_speed) * ease(dt, W::CHASE_SPEED_TAU_S);
    if (f.hit >= 0.99f && 0.99f > s.last_hit) {  // one freeze-and-snap per drop
        s.freezing = true;
        s.freeze_from = f.t;
        s.pending_snap = W::SNAP_WAVES;
        s.flow_dir = -s.flow_dir;
    }
    s.last_hit = f.hit;
    const float flowing = smoothstep(f.mood);  // the song's own mood: calm sways, wild flows
    const bool released = !(s.freezing && (f.t - s.freeze_from) < W::FREEZE_S - kTimeEdgeS);
    if (released) {
        s.chase_travel += s.pending_snap + s.chase_speed * dt;
        s.shadow_flow.add(s.flow_dir * (s.pending_snap + flowing * s.chase_speed * dt));
        s.pending_snap = 0.0f;
    }
    s.chase_travel -= 2.0f * std::floor(s.chase_travel * 0.5f);  // kept mod 2: sin(pi x) and the phase only
    s.chase_phase = frac01(s.chase_travel);
    const float sway = (1.0f - flowing) * W::SWAY_WAVES * std::sin(kPi * s.chase_travel);
    s.shift_whole = s.shadow_flow.whole;
    s.shift_part = s.shadow_flow.frac + sway;
}

// How far round the wheel the shadows' lurches have pushed the colours (turns), settling back to 0. Only the beat moves
// the shadows, so their shift is the beat's: the push is the travel beyond its steady pace.
float rainbow_hue(float dt, EffectState& s) {
    const float moved = s.have_rainbow_from
                            ? static_cast<float>(s.shift_whole - s.rainbow_from_whole) + (s.shift_part - s.rainbow_from_part)
                            : 0.0f;
    s.have_rainbow_from = true;
    s.rainbow_from_whole = s.shift_whole;
    s.rainbow_from_part = s.shift_part;
    if (dt > 0.0f) {
        s.rainbow_pace += (moved / dt - s.rainbow_pace) * ease(dt, W::RAINBOW_PACE_S);
        // the push builds over RAINBOW_RISE_S, then settles over RAINBOW_SETTLE_S
        inertia::rise_decay(s.rainbow_in, s.rainbow_push,
                            inertia::rise_decay_coeffs(dt, W::RAINBOW_RISE_S, W::RAINBOW_SETTLE_S));
        s.rainbow_in += W::RAINBOW_RISE_GAIN * (moved - s.rainbow_pace * dt);
    }
    return -pymin(W::RAINBOW_MAX, pymax(-W::RAINBOW_MAX, W::RAINBOW_HUE_PER_WAVE * s.rainbow_push));
}

// wled_effects.bar_swell: the bar accent's whole-strip scale (docs/BAR_ACCENT_PLAN.md 4): a raised cosine each side of the
// one (the bloom starts BAR_RISE of a bar before it and has faded BAR_FALL after), dimming BAR_SWELL_DEPTH x bar_sure
// between. 1.0 exactly while bar_sure is 0 (today's frame bit for bit) and at the one. The phase and sure are guarded as
// the Python's _finite and _unit.
float bar_swell(const Features& f) {
    const float sure = clip01(f.bar_sure);
    if (sure <= 0.0f) return 1.0f;
    const float p = finite(f.bar_phase);
    const float d = p < 1.0f - W::BAR_RISE ? p : p - 1.0f;
    const float w = d >= 0.0f ? W::BAR_FALL : W::BAR_RISE;
    const float b = 0.5f * (1.0f + std::cos(kPi * pymin(1.0f, std::fabs(d) / w)));
    return 1.0f - W::BAR_SWELL_DEPTH * sure * (1.0f - b);
}

// wled_effects.rise_energy: the energy a rise lifts the whole strip to (docs/DYNAMIC_CONTRAST_PLAN.md 3), RISE_LIFT x rise,
// 0.0 exactly at rise 0.
float rise_energy(const Features& f) { return W::RISE_LIFT * clip01(f.rise); }

// wled_effects.heard_strength: the strength a heard strike is drawn at: its own plus RISE_STRIKE x rise (louder music draws
// brighter hits) plus SWING_STRIKE x max(0, swing), clamped to 0..1; exactly the strike's own at rise 0 and swing 0.
float heard_strength(const Event& e, const Features& f) {
    return clip01(e.strength + W::RISE_STRIKE * clip01(f.rise) + W::SWING_STRIKE * pymax(0.0f, f.swing));
}

// wled_effects.swing_energy / swing_dim / strike_floor (docs/SONG_CONTRAST_PLAN.md 2.1): the energy a loud passage lifts the
// whole strip to, SWING_LIFT x max(0, swing); the share of the chase's ceiling a quiet passage leaves, 1 - SWING_DIM x
// max(0, -swing); the least a strike shows at, TICK_FLOOR x (1 - SWING_STRIKE x max(0, -swing)). At swing 0 they are exactly
// 0.0, 1.0 and TICK_FLOOR (today's frame bit for bit); pymax is the Python's max, so a NaN swing reads as 0 there too.
float swing_energy(const Features& f) { return W::SWING_LIFT * pymax(0.0f, f.swing); }
float swing_dim(const Features& f) { return 1.0f - W::SWING_DIM * pymax(0.0f, -f.swing); }
float strike_floor(const Features& f) { return W::TICK_FLOOR * (1.0f - W::SWING_STRIKE * pymax(0.0f, -f.swing)); }

// -- the five show features' drawer seams (wled_effects.glow_shape, tail_levels, tail_glow_decay, soft_landing,
// recalled_colour; docs/GLOW_TAIL_LANDING_PLAN.md 1.3). Each is an identity at a 0 reading, guarded on the reading so no
// arithmetic runs then: a 0 draws today's frame bit for bit. Workstream B fills glow_shape, C tail_levels and
// tail_glow_decay, D soft_landing, G recalled_colour; the call sites stay.

struct GlowShape {
    float sigma = 1.0f;  // the new glow paint's width scale (the bloom, item 4) ...
    float level = 1.0f;  // ... and its level scale (the bloom's dim, the shimmer's ripple, item 1)
};

// (sigma scale, level scale) for this frame's new glow paint: the bloom (item 4) then the shimmer (item 1); exactly (1, 1)
// at sustain 0 and vibrato 0.
GlowShape glow_shape(const Features& f, float dt, EffectState& s) {
    const float sustain = clip01(finite(f.melody_sustain)), vibrato = clip01(finite(f.melody_vibrato));
    const float bend = finite(f.melody_bend);
    float hp = s.have_shimmer_hp ? s.shimmer_hp : bend;
    hp += (bend - hp) * ease(dt, W::SHIMMER_HP_S);  // tracked always: a vibrato finds its slow part settled
    s.shimmer_hp = hp;
    s.have_shimmer_hp = true;
    GlowShape g;
    if (sustain <= 0.0f && vibrato <= 0.0f && s.bloom <= 0.0f) return g;
    if (sustain > s.bloom) {
        s.bloom += (sustain - s.bloom) * ease(dt, W::BLOOM_IN_S);
    } else {
        s.bloom += (sustain - s.bloom) * ease(dt, W::BLOOM_OUT_S);
        if (sustain <= 0.0f && s.bloom < W::BLOOM_SNAP) s.bloom = 0.0f;
    }
    const float ripple = vibrato * pymin(1.0f, pymax(-1.0f, (bend - hp) * 100.0f / W::SHIMMER_CENTS));
    g.sigma = 1.0f + W::BLOOM_WIDEN * s.bloom;
    g.level = (1.0f - W::BLOOM_DIM * s.bloom) * (1.0f + W::SHIMMER_DEPTH * ripple);
    return g;
}

// The levels the chase and the shadows draw: Features.levels held back by the tail's extra release; exactly f.levels at
// tail 0.
void tail_levels(const Features& f, float dt, EffectState& s, float* levels) {
    (void)dt;
    (void)s;
    for (int b = 0; b < 3; ++b) levels[b] = f.levels[b];
    if (clip01(finite(f.tail)) <= 0.0f) return;
    // workstream C: the release no faster than TAIL_RELEASE_MAX_S x tail
}

// The glow trail's time constant this frame: MELODY_GLOW_TAIL_S x (1 + TAIL_GLOW_GAIN x tail) x hit_tau / TICK_TAU_S;
// exactly today's MELODY_GLOW_TAIL_S x hit_tau / TICK_TAU_S at tail 0.
float tail_glow_decay(const Features& f, const EffectState& s) {
    if (clip01(finite(f.tail)) <= 0.0f) return W::MELODY_GLOW_TAIL_S * s.hit_tau / W::TICK_TAU_S;
    return W::MELODY_GLOW_TAIL_S * s.hit_tau / W::TICK_TAU_S;  // workstream C: x (1 + TAIL_GLOW_GAIN x tail)
}

inline float cooled(float hue, float cool);   // defined below with the other mode-shading helpers

// rgb x (1 - landing) + landing x the latched dim picture (item 5); exactly rgb at landing 0. The picture is the song's last
// colours at SOFT_LEVEL: the base hue (the hue spring's, without the rainbow), the span and the mode's cool are latched on
// the frame landing first rises and let go when it is 0 again; the shadows are the calm strip's (flat levels, no beat,
// energy 0). x is s.x, the strip the frame was laid out on.
void soft_landing(float* rgb, const Features& f, int n, float dt, EffectState& s) {
    (void)dt;
    const float landing = clip01(finite(f.landing));
    if (landing <= 0.0f) {
        s.have_soft = false;
        return;
    }
    if (!s.have_soft) {
        s.have_soft = true;
        s.soft_turn = s.springs.hue.value();
        s.soft_span = W::SPAN_DULL + (W::SPAN_BRIGHT - W::SPAN_DULL) * pymin(1.0f, pymax(0.0f, finite(f.centroid)));
        s.soft_cool = W::MODE_KEY_HUE * s.mode_key + W::MODE_CHORD_HUE * s.mode_chord;
    }
    // The calm strip's shadows, worked out with exp() rather than the render's Gaussian table: the picture sits near one
    // level, where a byte is rounded (not dithered), so a table's 1e-4 would move a rounding edge several draws at 150 and
    // 200 fps against the Python's. Flat levels make the width one number for every gap.
    constexpr float kDepth = W::SHADOW_DEPTH * W::SHADOW_CALM_DEPTH;   // energy 0
    constexpr float kWidth = W::SHADOW_W_QUIET + (W::SHADOW_W_LOUD - W::SHADOW_W_QUIET) * 0.5f;   // levels 0.5, no beat
    const float travel = s.shift_part;   // the shadows' unsprung place (not the spring's: G2 at 150 and 200 fps showed its float lag in this dim picture)
    for (int i = 0; i < n; ++i) {
        const float xi = s.x[i];
        const float pos = W::CHASE_CYCLES * xi - travel;
        const float d = pos - fast_floor(pos) - 0.5f;
        const float sway = 1.0f - kDepth * std::exp(-0.5f * (d / kWidth) * (d / kWidth));
        float r, g, b;
        hsv_to_rgb(cooled(s.soft_turn + s.soft_span * xi, s.soft_cool), W::SAT_CALM, W::SOFT_LEVEL * sway, r, g, b);
        rgb[3 * i] = rgb[3 * i] * (1.0f - landing) + landing * r;
        rgb[3 * i + 1] = rgb[3 * i + 1] * (1.0f - landing) + landing * g;
        rgb[3 * i + 2] = rgb[3 * i + 2] * (1.0f - landing) + landing * b;
    }
}

// (key_turn, key_conf, chord_turn) base_hue reads: the live ones blended toward section_turn by section_weight (item 2);
// exactly the live ones at section_weight 0.
void recalled_colour(const Features& f, float* live) {
    live[0] = f.key_turn;
    live[1] = f.key_conf;
    live[2] = f.chord_turn;
    if (clip01(finite(f.section_weight)) <= 0.0f) return;
    // workstream G: the blend toward the section's remembered colour
}

// wled_effects.bar_colour: (key_turn, key_conf, chord_turn) the hue reads (the colour snap): while a bar is confirmed
// (bar_sure > BAR_SNAP_FROM) the latch takes the live values only on the one (bar_phase fell since the last draw) and holds
// between; with no confirmed bar the live values, and the latch refreshed every frame so a later confirm starts from the
// colour on screen. bar_last is set every frame.
void bar_colour(const Features& f, EffectState& s, float* turns) {
    const float phase = finite(f.bar_phase);
    const bool wrapped = s.have_bar_last && phase < s.bar_last;
    if (clip01(f.bar_sure) <= W::BAR_SNAP_FROM || !s.have_bar_turns || wrapped) {
        float live[3];
        recalled_colour(f, live);  // the live harmony colour, or the section's remembered one blended in (item 2)
        s.bar_turns[0] = live[0];
        s.bar_turns[1] = live[1];
        s.bar_turns[2] = live[2];
        s.have_bar_turns = true;
    }
    s.bar_last = phase;
    s.have_bar_last = true;
    for (int i = 0; i < 3; ++i) turns[i] = s.bar_turns[i];
}

// 0..1: the colour the music picks (the key's home and the chord's shift as far as the key is sure, else the sound's
// brightness), on a circular spring (never the long way): an S-shaped turn.
float base_hue(const Features& f, float dt, EffectState& s) {
    const float bright = clip01(finite(f.centroid));
    if (!s.have_sound) {
        s.sound = bright;
        s.have_sound = true;
    } else {
        s.sound += (bright - s.sound) * ease(dt, W::SOUND_TAU_S);
    }
    const float without = kTwoPi * (W::SOUND_DARK_HUE + (W::SOUND_BRIGHT_HUE - W::SOUND_DARK_HUE)
                                                            * ramp(s.sound, W::SOUND_DULL, W::SOUND_BRIGHT));
    float turns[3];
    bar_colour(f, s, turns);   // (key_turn, key_conf, chord_turn): live, or latched on the one once a bar is confirmed
    const float key = kTwoPi * (turns[0] + turns[2]);
    const float w = ramp(turns[1], W::KEY_COLOUR_FROM, W::KEY_COLOUR_FULL);
    const float tx = (1.0f - w) * std::cos(without) + w * std::cos(key);
    const float ty = (1.0f - w) * std::sin(without) + w * std::sin(key);
    return s.springs.hue.step(std::atan2(ty, tx) / kTwoPi, dt);
}

// wled_effects.shade_by_mode's hue: pulled toward MODE_COOL_HUE by cool x sin(2 pi (MODE_COOL_HUE - hue)) (blue never
// moves); exactly the hue while cool is 0.
inline float cooled(float hue, float cool) {
    return (cool > 0.0f) ? hue + cool * std::sin(kTwoPi * (W::MODE_COOL_HUE - hue)) : hue;
}

// wled_effects._settle: eased toward the target, and there once within MODE_SETTLE of it.
inline float settle(float now, float target, float dt, float tau) {
    now += (target - now) * ease(dt, tau);
    return (std::fabs(target - now) < W::MODE_SETTLE) ? target : now;
}

// Pixel i's flash colour, hsv(the chase's hue there, HIT_SAT, 1) (wled_effects.hit_colours). The hue is
// render()'s own expression, cooled(turn + span * x, cool), on the same operands, so it is the chase's to the bit.
inline void hit_tint(const EffectState& s, int i, float* out) {
    hsv_to_rgb(cooled(s.hit_turn + s.hit_span * s.x[i], s.hit_cool), W::HIT_SAT, 1.0f, out[0], out[1], out[2]);
}

// -- the flashes: Dirichlet kernels ---------------------------------------------------------------------------------------
//
// wled_effects.step_dir_hits / dir_light / clock_kernels / dirichlet_kernel (docs/M3B_PLAN.md 1.4). Every flash
// is a collapsing kernel: a heard event's strike (reach, N end and collapse from the event, its age counted from `key`, its
// life from `born`), a ring top-up of its flash, an echo, and, stateless per draw, the beat spark
// and the beat ring. A hit's age edge (dropped DIR_LIFE_S after its birth) falls on draws at every rate;
// kTimeEdgeS on it, as the float32 reference (esp_profile.f32_time_edges sets DIR_EDGE_EPS_S to it). The kernel runs without
// libm or a divide per pixel: cos u across the pixels by rotation (u steps by pi dx / reach, per kernel: one sin and one cos
// each, in double), from the pixel nearest the flash both ways (the kernel is sharpest there, so the rotation's drift is least
// where it matters); cos(j u) by the Chebyshev recurrence; 1 / (2m + 1) from a table.

constexpr float kDirLifeEdge = W::DIR_LIFE_S - kTimeEdgeS;   // a hit at least this old is dropped
constexpr float kInvBeatLead = 1.0f / W::BEAT_LEAD;
constexpr int kDirTerms = W::DIR_N + 1;                      // S_m up to m = DIR_N + 1 (the blend's upper kernel)
struct InvOdd {
    float v[kDirTerms + 1];
    constexpr InvOdd() : v{} {
        for (int m = 0; m <= kDirTerms; ++m) v[m] = 1.0f / static_cast<float>(2 * m + 1);
    }
};
constexpr InvOdd kInvOdd{};                                  // 1 / (2m + 1)

inline DirHit& dir_hit(EffectState& s, int k) { return s.dir_hits[(s.dir_head + k) % kDirHitsMax]; }

// wled_effects._push_hit: a new hit at the end; past DIR_HITS_MAX the oldest is overwritten.
void push_hit(EffectState& s, const DirHit& h) {
    if (s.dir_count < kDirHitsMax) {
        s.dir_hits[(s.dir_head + s.dir_count) % kDirHitsMax] = h;
        ++s.dir_count;
    } else {
        s.dir_hits[s.dir_head] = h;
        s.dir_head = (s.dir_head + 1) % kDirHitsMax;
    }
}

// The rise filter's gain that makes every hit peak as high at any afterglow tau.
inline float rise_gain(float tau) {
    return (tau == W::TICK_TAU_S) ? W::TICK_RISE_GAIN : 1.0f / inertia::peak_gain(W::TICK_RISE_S, tau);
}

// wled_effects._strike: a new flash for event `e` heard on the frame at show time `t`: born age_s before it with its filter
// stepped that age on, keyed on the strike's peak (t - age - ring_s), the kernel's dials from the event.
void strike(EffectState& s, const Event& e, float t, float amount, float tau) {
    const float age = pymin(pymax(0.0f, e.age_s), W::DIR_LIFE_S - 2.0f * kTimeEdgeS);
    DirHit h;
    h.inflow = amount;
    h.level = 0.0f;
    inertia::rise_decay(h.inflow, h.level, inertia::rise_decay_coeffs(age, W::TICK_RISE_S, tau));
    const float sharp = clip01(e.sharp);
    h.at = e.at;
    h.born = t - age;
    h.reach = pymax(W::DIR_W, W::DIR_WIDTH_GAIN * e.width);
    h.n_end = static_cast<float>(W::DIR_N_SOFT) + static_cast<float>(W::DIR_N - W::DIR_N_SOFT) * sharp;
    h.collapse_s = W::DIR_COLLAPSE_S + W::DIR_COLLAPSE_SOFT_S * (1.0f - sharp);
    h.key = t - age - e.ring_s;
    push_hit(s, h);
}

// wled_effects.top_up: a ring top-up: the newest live flash at the event's place whose strike peaked at t - age_s - ring_s
// (within DIR_MATCH_S) gets only what `amount` adds above the light already on its way (the undrained impulse plus its level,
// in impulse units: level x gain), and its life restarts at the top-up (`born`; `key`, so its collapse, stays).
bool top_up(EffectState& s, const Event& e, float t, float amount, float gain) {
    const float key = t - e.age_s - e.ring_s;
    for (int k = s.dir_count - 1; k >= 0; --k) {
        DirHit& h = dir_hit(s, k);
        if (h.at == e.at && std::fabs(h.key - key) < W::DIR_MATCH_S) {
            h.inflow = pymax(h.inflow, amount - h.level * gain);
            h.born = t - pymax(0.0f, e.age_s);
            return true;
        }
    }
    return false;
}

inline bool shadows_ride_beat(const Features& f) { return f.bpm > 0.0f && f.confidence >= tempo::TEMPO_CONF_MIN; }

// The afterglow for this frame (s.hit_tau): DENSE_TAU_SHARE of the eased gap between frames carrying a strike (a heard
// event's, not a ring top-up, or an echo), DENSE_TAU_MIN..TICK_TAU_S. A pause counts as a long gap at once.
void update_hit_tau(const Features& f, EffectState& s) {
    const int ne = (f.n_events < kMaxEvents) ? f.n_events : kMaxEvents;
    bool strike_now = f.n_echoes > 0;
    for (int k = 0; k < ne && !strike_now; ++k) strike_now = (f.events[k].ring_s == 0.0f);
    if (strike_now) {
        if (s.have_hit_last && f.t > s.hit_last_t) s.hit_gap += (f.t - s.hit_last_t - s.hit_gap) * W::DENSE_GAP_EASE;
        s.hit_last_t = f.t;
        s.have_hit_last = true;
    }
    const float gap = s.have_hit_last ? pymax(s.hit_gap, f.t - s.hit_last_t) : s.hit_gap;
    s.hit_tau = pymin(W::TICK_TAU_S, pymax(W::DENSE_TAU_MIN, W::DENSE_TAU_SHARE * gap));
}

// The live hits' rise filters stepped dt on the frame's afterglow (s.hit_tau, one coefficient set for all), those DIR_LIFE_S
// past their `born` dropped (a top-up moves `born`, so any hit, not only the oldest; the rest keep their order), then this
// frame's events (each at its heard_strength): a strike (ring_s 0) born where it peaked with TICK_FLOOR + strength, dimmed by the
// calm favour; a ring top-up tops its live flash up to its strength (dimmed, no floor) and restarts its life, or, its flash
// gone, is drawn as a strike at that strength; an echo at its own strength, no floor, no dim.
void step_dir_hits(const Features& f, float m, float dt, EffectState& s) {
    const float tau = s.hit_tau;
    if (s.dir_count > 0 && dt > 0.0f) {
        const inertia::RiseDecay rd = inertia::rise_decay_coeffs(dt, W::TICK_RISE_S, tau);
        for (int k = 0; k < s.dir_count; ++k) {
            DirHit& h = dir_hit(s, k);
            inertia::rise_decay(h.inflow, h.level, rd);
        }
    }
    int keep = 0;
    for (int k = 0; k < s.dir_count; ++k) {
        if (f.t - dir_hit(s, k).born < kDirLifeEdge) {
            if (keep != k) dir_hit(s, keep) = dir_hit(s, k);
            ++keep;
        }
    }
    s.dir_count = keep;
    const float gain = rise_gain(tau);
    const float dim = 1.0f - W::TICK_CALM_FAVOUR * m;
    const int ne = (f.n_events < kMaxEvents) ? f.n_events : kMaxEvents;
    for (int k = 0; k < ne; ++k) {
        const Event& e = f.events[k];
        if (e.ring_s > 0.0f) {
            const float amount = gain * heard_strength(e, f) * dim;
            if (!top_up(s, e, f.t, amount, gain)) strike(s, e, f.t, amount, tau);
        } else {
            strike(s, e, f.t, gain * (strike_floor(f) + (1.0f - W::TICK_FLOOR) * heard_strength(e, f)) * dim, tau);
        }
    }
    const int nc = (f.n_echoes < kMaxEvents) ? f.n_echoes : kMaxEvents;
    for (int k = 0; k < nc; ++k) strike(s, f.echoes[k], f.t, gain * f.echoes[k].strength, tau);
}

// One pixel of a kernel: level x the Hann-windowed Dirichlet kernel at cos u = c1, N = lo + fr (fr 0: lo's alone).
inline float dir_value(float c1, int lo, float fr, float level) {
    float c_prev = 1.0f, c = c1;
    float sum = 1.0f + 2.0f * c1;  // S_1
    float s_lo = sum, s_hi = 0.0f;
    const int top = (fr > 0.0f) ? lo + 1 : lo;
    for (int j = 2; j <= top; ++j) {
        const float c_next = 2.0f * c1 * c - c_prev;
        c_prev = c;
        c = c_next;
        sum += 2.0f * c;
        if (j == lo) s_lo = sum;
    }
    if (top > lo) s_hi = sum;
    const float k = (fr > 0.0f) ? (1.0f - fr) * (s_lo * kInvOdd.v[lo]) + fr * (s_hi * kInvOdd.v[lo + 1])
                                : s_lo * kInvOdd.v[lo];
    return 0.5f * (1.0f + c1) * k * level;
}

// One kernel, `level` x dirichlet_kernel(u = pi (x - at) / reach, N = size), max-combined into light (positive lobes) and
// dark (negative lobes) over the pixels with |x - at| < reach.
void paint_kernel(const float* x, int n, float at, float reach, float size, float level, float* light, float* dark) {
    size = pymax(1.0f, size);
    const float fl = fast_floor(size);
    int lo = static_cast<int>(fl);
    float fr = size - fl;
    if (lo >= kDirTerms) {   // N never passes DIR_N; kept inside the table regardless
        lo = kDirTerms - 1;
        fr = 0.0f;
    }
    int i0 = 0, i1 = n;
    if (n > 1) {
        const float last = static_cast<float>(n - 1);
        i0 = static_cast<int>(fast_floor(npclip((at - reach) * last, -2.0f, last + 2.0f))) - 1;
        i1 = -static_cast<int>(fast_floor(-npclip((at + reach) * last, -2.0f, last + 2.0f))) + 2;
        if (i0 < 0) i0 = 0;
        if (i1 > n) i1 = n;
    }
    while (i0 < i1 && !(std::fabs(x[i0] - at) < reach)) ++i0;
    while (i1 > i0 && !(std::fabs(x[i1 - 1] - at) < reach)) --i1;
    if (i0 >= i1) return;
    int ic = (n > 1) ? static_cast<int>(fast_floor(at * static_cast<float>(n - 1) + 0.5f)) : 0;
    ic = (ic < i0) ? i0 : ((ic > i1 - 1) ? i1 - 1 : ic);
    const float uc = (kPi / reach) * (x[ic] - at);
    const float c0 = std::cos(uc), s0 = std::sin(uc);
    float rc = 1.0f, rs = 0.0f;   // the rotation by one pixel step
    if (n > 1) {
        const double step = 3.14159265358979323846 / (static_cast<double>(n - 1) * static_cast<double>(reach));
        rc = static_cast<float>(std::cos(step));
        rs = static_cast<float>(std::sin(step));
    }
    float c = c0, sn = s0;
    for (int i = ic; i < i1; ++i) {   // outward toward the treble end
        const float v = dir_value(c, lo, fr, level);
        light[i] = pymax(light[i], pymax(v, 0.0f));
        dark[i] = pymin(dark[i], pymin(v, 0.0f));
        const float cn = c * rc - sn * rs;
        sn = sn * rc + c * rs;
        c = cn;
    }
    c = c0;
    sn = s0;
    for (int i = ic - 1; i >= i0; --i) {   // and toward the bass end
        const float cn = c * rc + sn * rs;
        sn = sn * rc - c * rs;
        c = cn;
        const float v = dir_value(c, lo, fr, level);
        light[i] = pymax(light[i], pymax(v, 0.0f));
        dark[i] = pymin(dark[i], pymin(v, 0.0f));
    }
}

// wled_effects.dir_kernels + clock_kernels: light (>= 0) and dark (<= 0) per pixel at show time f.t. The live hits' kernels
// (each its envelope x the kernel at its age's N, the age from the strike's peak `key`: N 1 -> n_end over collapse_s, the
// reach grown by DIR_REACH_GROW_S of itself per second of age), and the clock's, stateless per draw: while the shadows ride
// the beat the beat spark (reach DIR_W, N 1 -> DIR_N as it lands) onto the bass end, and
// the beat ring at `ring` bright (reach RING_REACH, N RING_N) where the Analyzer's decaying beat has got to, 1 - beat. The
// positive lobes' brightest and the negative lobes' deepest. Returns whether any pixel is dark.
bool dir_light(const Features& f, int n, EffectState& s, float ring, float* light, float* dark) {
    const float* x = s.x;
    for (int i = 0; i < n; ++i) light[i] = dark[i] = 0.0f;
    for (int k = 0; k < s.dir_count; ++k) {
        const DirHit& h = dir_hit(s, k);
        if (h.level != 0.0f && std::isfinite(h.at)) {   // level 0 (born this frame): the kernel adds nothing
            const float age = f.t - h.key;
            const float a = npclip(age / h.collapse_s, 0.0f, 1.0f);
            const float size = 1.0f + (h.n_end - 1.0f) * a * a * (3.0f - 2.0f * a);
            const float reach = h.reach * (1.0f + W::DIR_REACH_GROW_S * npmax(age, 0.0f));
            paint_kernel(x, n, h.at, reach, size, h.level, light, dark);
        }
    }
    if (shadows_ride_beat(f)) {   // the shadows ride the beat: its spark comes in
        const float lead = (clip01(f.phase) - (1.0f - W::BEAT_LEAD)) * kInvBeatLead;
        const float bright = W::BEAT_LEVEL * lead * clip01(f.phase_sure);
        if (lead > 0.0f && bright > 0.0f)
            paint_kernel(x, n, W::BEAT_FROM * (1.0f - lead), W::DIR_W,
                         1.0f + (static_cast<float>(W::DIR_N) - 1.0f) * smoothstep(lead), bright, light, dark);
    }
    if (ring > 0.0f)
        paint_kernel(x, n, 1.0f - clip01(f.beat), W::RING_REACH, static_cast<float>(W::RING_N), ring, light, dark);
    bool any_dark = false;
    for (int i = 0; i < n; ++i) any_dark = any_dark || (dark[i] != 0.0f);
    return any_dark;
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

// np.convolve(v, kernel, mode="same") at pixel i (zero beyond the ends), v >= 0 and 0 outside [v0, v1]: the window's terms
// in that stretch, in the full window's order (the ones left out are each a +0, which leaves the sum as it was).
inline float blur_at(const float* v, int n, int i, int radius, const float* kernel, int v0, int v1) {
    int lo = (i - radius > 0) ? i - radius : 0;
    int hi = (i + radius < n - 1) ? i + radius : n - 1;
    if (lo < v0) lo = v0;
    if (hi > v1) hi = v1;
    float acc = 0.0f;
    for (int j = lo; j <= hi; ++j) acc += v[j] * kernel[j - i + radius];
    return acc;
}

// wled_effects._take_back: the picture with the light it is about to get (`added`, the sum over the pixels of that light's
// channel mean) taken back TICK_CONSERVE times over in a soft ring around `glow`: the glow blurred by the surround kernel
// less blurred by the core kernel, so it is hollow, nothing taken under the light itself. s.ring, blur_a and blur_b are
// its scratch, written only over the span the ring can reach.
//
// Bit for bit the whole strip's, at a cost that follows the glow's span rather than the strip: the ring is computed only
// from the glow's first lit pixel less the surround radius to its last plus it (beyond, both blurs read only zeros, so the
// ring is exactly 0, adds exactly 0 to `under` and keeps the pixel as it is), and each blur sums only the lit stretch of its
// window (the glow is never negative, so a skipped term is a +0 that leaves the sum where it was). The core radius is
// never wider than the surround's.
void take_back(float* rgb, const float* glow, int n, float added, const float* surround, int surround_r,
               const float* core, int core_r, EffectState& s) {
    int g0 = 0, g1 = n - 1;  // the glow's first and last lit pixel
    while (g0 < n && glow[g0] == 0.0f) ++g0;
    if (g0 == n) return;     // nothing lit: the ring is 0, and so is `under`
    while (glow[g1] == 0.0f) --g1;
    const int i0 = (g0 - surround_r > 0) ? g0 - surround_r : 0;
    const int i1 = (g1 + surround_r < n - 1) ? g1 + surround_r : n - 1;
    float under = 0.0f;  // the picture's light the ring falls on
    for (int i = i0; i <= i1; ++i) {
        s.ring[i] = pymax(0.0f, blur_at(glow, n, i, surround_r, surround, g0, g1) - blur_at(glow, n, i, core_r, core, g0, g1));
        under += ((rgb[3 * i] + rgb[3 * i + 1] + rgb[3 * i + 2]) * kThird) * s.ring[i];
    }
    if (!(under > 1e-9f)) return;
    const float depth = pymin(W::TICK_DIP_MAX, W::TICK_CONSERVE * added / under);
    for (int i = i0; i <= i1; ++i) {
        const float keep = npclip(1.0f - depth * s.ring[i], 0.0f, 1.0f);
        for (int ch = 0; ch < 3; ++ch) rgb[3 * i + ch] = rgb[3 * i + ch] * keep;
    }
}

// The blur kernels' pixel step (x is i / (n - 1)): max(|x[1] - x[0]|, 1e-9), 1 for one pixel.
inline float pixel_step(const float* x, int n) { return pymax((n > 1) ? std::fabs(x[1] - x[0]) : 1.0f, 1e-9f); }

// Draw the flashes, every one a Dirichlet kernel: the heard events and their echoes (step_dir_hits) and the clock's (beat
// spark and the beat ring at `ring`; dir_light). Their negative lobes darken the picture (the deepest at each
// pixel), then the brightest of their positive lobes is added, in the picture's colour where it lands (hit_tint, HIT_SAT).
// The frame's afterglow (update_hit_tau) is set first, from every strike this frame carries.
void apply_ticks(float* rgb, const Features& f, int n, float m, float dt, EffectState& s, float ring) {
    update_hit_tau(f, s);
    step_dir_hits(f, m, dt, s);
    float* light = s.blur_a;   // take_back's scratch, free here
    float* dark = s.blur_b;
    if (dir_light(f, n, s, ring, light, dark)) {   // the negative lobes take light from the picture
        for (int i = 0; i < n; ++i) {
            const float keep = npclip(1.0f + W::DIR_DARK * dark[i], 0.0f, 1.0f);
            for (int ch = 0; ch < 3; ++ch) rgb[3 * i + ch] = rgb[3 * i + ch] * keep;
        }
    }
    for (int i = 0; i < n; ++i) {
        const float lit = npmin(light[i], 1.0f);   // the brighter, never the sum
        if (lit == 0.0f) continue;                  // adds nothing
        float tint[3];
        hit_tint(s, i, tint);
        const float g = W::CLEAR_TICK_GAIN * lit;
        for (int ch = 0; ch < 3; ++ch) rgb[3 * i + ch] = rgb[3 * i + ch] + g * tint[ch];
    }
}

#if PRPH_GLOW_COLOUR
// HSV of an RGB triple: hue (turns), saturation, value. mx == r is tested first (then g, then b).
inline void hue_sat_value(float r, float g, float b, float& h, float& sat, float& val) {
    const float mx = pymax(pymax(r, g), b), mn = pymin(pymin(r, g), b);
    const float d = mx - mn;
    const float safe = (d > 0.0f) ? d : 1.0f;
    float h6;
    if (mx == r) {
        h6 = (g - b) / safe;
        h6 = h6 - 6.0f * fast_floor(h6 / 6.0f);  // % 6.0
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
// max(1, 0.06 n) px) turned by lean * MELODY_GLOW_LEAN_HUE, saturation at least MELODY_GLOW_SAT_MIN. glow_colours_begin
// sets up what the strip shares (the kernel, the strip's mean hue, the lean's turn); GlowColours::at gives a pixel's colour,
// its three channels blurred over that pixel's window alone (the sums the whole strip's blur makes there, in its order), so
// only the pixels the glow lights pay for a blur and an HSV conversion. `rgb` must not change between begin and the last at.
struct GlowColours {
    const float* rgb;
    int n;
    int radius;
    const float* kernel;
    float mh, ms;
    bool mean_ok;
    float turn;
    void at(int i, float* out) const {
        const int lo = (i - radius > 0) ? i - radius : 0;
        const int hi = (i + radius < n - 1) ? i + radius : n - 1;
        float near[3] = {0.0f, 0.0f, 0.0f};
        for (int j = lo; j <= hi; ++j) {
            const float k = kernel[j - i + radius];
            near[0] += rgb[3 * j] * k;
            near[1] += rgb[3 * j + 1] * k;
            near[2] += rgb[3 * j + 2] * k;
        }
        float h, sat, v;
        hue_sat_value(near[0], near[1], near[2], h, sat, v);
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
    g.rgb = rgb;
    g.n = n;
    g.radius = s.glow_kernel_r;
    g.kernel = s.glow_kernel;
    float mean[3] = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i < n; ++i) {
        for (int c = 0; c < 3; ++c) mean[c] += rgb[3 * i + c];
    }
    for (int c = 0; c < 3; ++c) mean[c] /= static_cast<float>(n);
    float mv;
    hue_sat_value(mean[0], mean[1], mean[2], g.mh, g.ms, mv);
    g.mean_ok = mv > 0.01f && g.ms >= 0.08f;
    g.turn = W::MELODY_GLOW_LEAN_HUE * npclip(lean, -1.0f, 1.0f);
    return g;
}


#endif  // PRPH_GLOW_COLOUR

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

// The glow's colour compiled out (PRPH_GLOW_COLOUR 0): warm white, wled_effects.MELODY_GLOW_COLOUR before 2026-11-03
// (the Python no longer has it, so it is held here). Never drawn with PRPH_GLOW_COLOUR 1 (see glow_tint).
constexpr float kWarmGlow[3] = {1.0f, 0.85f, 0.6f};

// A pixel's melody-glow colour: the trail's own (once lit; until then the glow is 0 everywhere, so any colour draws
// nothing), or warm white with PRPH_GLOW_COLOUR 0.
inline const float* glow_tint(const EffectState& s, int i) {
#if PRPH_GLOW_COLOUR
    if (s.have_glow_rgb) return s.glow_rgb + 3 * i;
#else
    (void)s;
    (void)i;
#endif
    return kWarmGlow;
}

// Add the melody glow: painted along the path it took since last frame, so a fast slide is a smear, kept at the
// brightest of that and its fading trail, and its light taken back from beside it (its ring, TICK_SURROUND_SIGMA and
// TICK_CORE_SIGMA widened by MELODY_GLOW_SIGMA / TICK_SIGMA, under the whole trail); exactly the picture as it was while no lead has lit it. It is
// the picture's own hue (warm white with PRPH_GLOW_COLOUR 0), leaning with the bend, brighter as the pitch moves.
void apply_melody_glow(float* rgb, const Features& f, int n, float dt, EffectState& s) {
    float* glow = s.melody_glow;
    const float* x = s.x;
    if (!s.have_melody_glow || s.melody_glow_n != n) {
        for (int i = 0; i < kMaxPixels; ++i) glow[i] = 0.0f;
        s.melody_glow_n = n;
#if PRPH_GLOW_COLOUR
        s.have_glow_rgb = false;
#endif
    }
    // a shorter smear in a dense fill (last frame's hit_tau), a longer one on a reverb-soaked recording (tail_glow_decay)
    const float decay = std::exp(-dt / tail_glow_decay(f, s));
    for (int i = 0; i < n; ++i) {
        glow[i] = pymax((glow[i] + W::MELODY_GLOW_FLOOR) * decay - W::MELODY_GLOW_FLOOR, 0.0f);  // trail ends at the floor
    }
    const float lead = smoothstep(ramp(finite(f.melody_weight), W::MELODY_LEAD_FROM, W::MELODY_LEAD_FULL));
    // The glow's gate is max(lead, MELODY_PRESENT_FLOOR * present); Features.melody_present is PC-only (the device has no
    // such field), so present is 0 here and the gate is the lead.
    const float present = 0.0f;
    const float gate = pymax(lead, W::MELODY_PRESENT_FLOOR * clip01(present));
    // the note's place, held while it is, and its bend drawn larger
    const float place =
        W::MELODY_WAVES_PER_SEMITONE * finite(f.melody_note) + W::MELODY_BEND_WAVES_PER_SEMITONE * finite(f.melody_bend);
    if (gate <= 0.0f) {  // dark: hold the place, and come back on at it
        s.glow_lit = false;
    } else if (s.glow_lit) {
        s.glow_waves += (place - s.glow_waves) * ease(dt, W::MELODY_GLIDE_S);
    } else {
        s.glow_waves = place;
        s.glow_lit = true;
    }
    const float at = pymin(1.0f - W::MELODY_GLOW_EDGE, pymax(W::MELODY_GLOW_EDGE, 0.5f + W::MELODY_GLOW_REACH * s.glow_waves));
    [[maybe_unused]] const float lean = update_glow_motion(f, dt, s);  // unused without PRPH_GLOW_COLOUR
    const float bright = W::MELODY_GLOW_MOTION_FLOOR + (1.0f - W::MELODY_GLOW_MOTION_FLOOR) * s.glow_motion;
    if (gate > 0.0f) {
        const float from = s.have_glow_x ? s.glow_x : at;
        const float lo = (at < from) ? at : from, hi = (at < from) ? from : at;  // sorted((from, at))
#if PRPH_GLOW_COLOUR
        if (!s.have_glow_rgb) {
            for (int i = 0; i < kMaxPixels * 3; ++i) s.glow_rgb[i] = 0.0f;
            s.have_glow_rgb = true;
        }
        const GlowColours fresh = glow_colours_begin(rgb, n, lean, s);
#endif
        // The new glow is cut where it falls to the trail's floor F (0 below F, itself from 2F, 2 (lit - F) between, as the
        // Python), so it lights only the pixels within `reach` of its path, sigma sqrt(2 ln(amp / F)) (amp its peak): the
        // loop runs over those (and a pixel either side, so float32 rounding of the bound never drops one), not the strip.
        // the bloom's and the shimmer's shape (glow_shape; (1, 1) with neither: a multiply or divide by 1.0f is exact)
        const GlowShape shape = glow_shape(f, dt, s);
        const float amp = W::MELODY_GLOW_LEVEL * gate * bright * shape.level;
        const float inv_sigma = kInvMelodyGlowSigma / shape.sigma;
        int i0 = 0, i1 = -1;
        if (amp > W::MELODY_GLOW_FLOOR) {
            const float reach = W::MELODY_GLOW_SIGMA * shape.sigma * std::sqrt(2.0f * std::log(amp / W::MELODY_GLOW_FLOOR));
            if (n > 1) {
                const float last = static_cast<float>(n - 1);
                i0 = static_cast<int>(fast_floor(npclip((lo - reach) * last, -2.0f, last + 2.0f))) - 1;
                i1 = static_cast<int>(-fast_floor(-npclip((hi + reach) * last, -2.0f, last + 2.0f))) + 1;
                if (i0 < 0) i0 = 0;
                if (i1 > n - 1) i1 = n - 1;
            } else {
                i1 = 0;
            }
        }
        for (int i = i0; i <= i1; ++i) {
            const float off = pymax(0.0f, pymax(lo - x[i], x[i] - hi));  // the pixel's distance from the path
            const float d = off * inv_sigma;
            float lit = 0.0f;
            if (d * d <= 100.0f) lit = amp * gauss(d * d);
            if (!(lit >= 2.0f * W::MELODY_GLOW_FLOOR)) lit = pymax(0.0f, 2.0f * (lit - W::MELODY_GLOW_FLOOR));
#if PRPH_GLOW_COLOUR
            // each pixel of the trail keeps the colour it was lit in; one where both are 0 draws nothing, and gets its
            // colour the frame it is lit, so only the pixels the glow lights now pay for one. The light the trail had
            // there keeps its colour and the new glow's excess comes in the fresh one (the mix weighted by light), so the
            // colour is continuous where the two cross
            if (lit >= glow[i] && lit > 0.0f) {
                float c[3];
                fresh.at(i, c);
                float* kept = s.glow_rgb + 3 * i;
                const float keep = glow[i] / lit;
                for (int ch = 0; ch < 3; ++ch) kept[ch] = keep * kept[ch] + (1.0f - keep) * c[ch];
            }
#endif
            glow[i] = npmax(glow[i], lit);
        }
    }
    s.have_melody_glow = true;
    s.glow_x = at;
    s.have_glow_x = gate > 0.0f;
    bool any = false;
    float added = 0.0f;  // the light it adds: each pixel's channel mean, summed
    for (int i = 0; i < n; ++i) {
        const float* c = glow_tint(s, i);
        any = any || (glow[i] != 0.0f);
        added += ((glow[i] * c[0]) + (glow[i] * c[1]) + (glow[i] * c[2])) * kThird;
    }
    if (any) {
        if (s.glow_ring_n != n) {  // the ticks' ring widened to the glow's width, cached on n (the pixel step)
            const float denom = pixel_step(x, n);
            const float wide = W::MELODY_GLOW_SIGMA / W::TICK_SIGMA;
            make_kernel(W::TICK_SURROUND_SIGMA * wide / denom, s.glow_ring_r[0], s.glow_ring_kernel[0]);
            make_kernel(W::TICK_CORE_SIGMA * wide / denom, s.glow_ring_r[1], s.glow_ring_kernel[1]);
            s.glow_ring_n = n;
        }
        take_back(rgb, glow, n, added, s.glow_ring_kernel[0], s.glow_ring_r[0], s.glow_ring_kernel[1], s.glow_ring_r[1],
                  s);
    }
    for (int i = 0; i < n; ++i) {
        const float* c = glow_tint(s, i);
        // painted over the picture, so it shows its own colour and never washes it toward white
        const float keep = 1.0f - pymin(glow[i], 1.0f);
        for (int ch = 0; ch < 3; ++ch) rgb[3 * i + ch] = rgb[3 * i + ch] * keep + glow[i] * c[ch];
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

void render(const Features& f, int n, EffectState& s, float* rgb) {
    if (n < 1) return;
    if (n > kMaxPixels) n = kMaxPixels;
    float* x = s.x;
    if (s.x_n != n) {  // np.linspace(0, 1, n): the pixels' places follow n alone, kept until it changes
        for (int i = 0; i < n; ++i) x[i] = (i == n - 1 && n > 1) ? 1.0f : static_cast<float>(i) / static_cast<float>(n > 1 ? n - 1 : 1);
        s.x_n = n;
    }

    const float dt = s.have_last_t ? pymin(W::MAX_DT_S, pymax(0.0f, f.t - s.last_t)) : 0.0f;
    s.last_t = f.t;
    s.have_last_t = true;
    // update_surge: a drop (a sudden loud entrance or hit) is seen at any mood: it lifts the show toward wild for a few
    // seconds, the lift springing toward the drop's (decaying) envelope.
    s.surge_raw = pymax(pymax(s.surge_raw * std::exp(-dt / W::SURGE_TAU_S), clip01(f.hit)), clip01(f.entrance));
    s.surge = s.springs.surge.follow(s.surge_raw, dt);
    // The energy: the song's mood lifted by a drop (m), then by the whole music standing out (rise), then, per pixel, by a
    // band standing out from the rest of the song. `m` stays the mood alone: the shadows' speed and the pulse's depth read it.
    const float m = pymax(smoothstep(f.mood), W::SURGE_LIFT * s.surge);
    const float lifted = pymax(pymax(m, rise_energy(f)), swing_energy(f));
    const float swing_hush = swing_dim(f);   // the quiet end's hush on the chase's ceiling
    const Interp3 lift = make_interp3(npclip(f.lift[0], 0.0f, 1.0f), npclip(f.lift[1], 0.0f, 1.0f), npclip(f.lift[2], 0.0f, 1.0f));
    move_shadows(f, m, dt, s);
    const float turn = base_hue(f, dt, s) + rainbow_hue(dt, s);  // the music's colour, pushed round by the rainbow

    // The spectrum chase's inputs: the level curve follows the song's own mood, not a drop's lift (which would expand the
    // levels and darken the swell)
    const float expo = 1.0f + (W::LEVEL_EXPAND_WILD - 1.0f) * smoothstep(f.mood);
    ShadowCtx ctx;
    float lv[3];
    tail_levels(f, dt, s, lv);  // the levels held back by the recording's reverb tail: exactly f.levels at tail 0
    for (int b = 0; b < 3; ++b) lv[b] = std::pow(npclip(lv[b], 0.0f, 1.0f), expo);
    ctx.lv = make_interp3(lv);
    const Interp3 pulse = make_interp3(npclip(f.pulse[0], 0.0f, 1.0f), npclip(f.pulse[1], 0.0f, 1.0f), npclip(f.pulse[2], 0.0f, 1.0f));
    const float depth = W::PULSE_DEPTH * m * pymin(1.0f, pymax(0.0f, f.perc_share) / W::PERC_FULL);
    // drawn_shadows: where the shadows are drawn, and the beat's strength for their pinch and the ring: where the shadows'
    // spring has got to (its error from shift_* kept as whole waves and a part, the pattern repeating every wave) and the
    // beat's sprung strength.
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
    const float pinch_beat = clip01(s.springs.ring.follow(clip01(f.beat), dt));
    ctx.pinch = 1.0f - W::SHADOW_BEAT_PINCH * clip01(pinch_beat);
    Gaps gaps;
    make_gaps(ctx, gaps);
    const float span = W::SPAN_DULL + (W::SPAN_BRIGHT - W::SPAN_DULL) * pymin(1.0f, pymax(0.0f, f.centroid));
    // shade_by_mode: the minor key's and the minor chord's shades eased toward theirs; they pull every hue toward
    // MODE_COOL_HUE (cool), lower the saturation (the key's) and the ceiling (the chord's)
    if (dt > 0.0f) {
        const float key_target = clip01(f.key_minor) * ramp(f.key_conf, W::KEY_COLOUR_FROM, W::KEY_COLOUR_FULL);
        s.mode_key = settle(s.mode_key, key_target, dt, W::MODE_KEY_TAU_S);
        s.mode_chord = settle(s.mode_chord, clip01(f.chord_minor), dt, W::MODE_CHORD_TAU_S);
    }
    const float cool = W::MODE_KEY_HUE * s.mode_key + W::MODE_CHORD_HUE * s.mode_chord;
    const float desat = (s.mode_key > 0.0f) ? 1.0f - W::MODE_KEY_DESAT * s.mode_key : 1.0f;
    const float dim = (s.mode_chord > 0.0f) ? 1.0f - W::MODE_CHORD_DIM * s.mode_chord : 1.0f;
    // every flash takes the chase's own (shaded) hue where it lands (hit_tint)
    s.hit_turn = turn;
    s.hit_span = span;
    s.hit_cool = cool;
    const float amp = clip01(pinch_beat);  // the ring's sprung strength, drawn (a kernel) where the beat itself has got to
    const float ring = (amp > 0.0f) ? amp * (W::RING_BASE + W::RING_MOOD * m) : 0.0f;
    constexpr float kCalmDepth = W::SHADOW_CALM_DEPTH, kDepthSpan = 1.0f - W::SHADOW_CALM_DEPTH;

    for (int i = 0; i < n; ++i) {
        const float xi = x[i];
        const float energy = npmax(lifted, W::CONTRAST_LIFT * lift.at(xi));
        // The spectrum chase, bass on the left third and treble on the right, in its shadows (deeper as the energy rises)
        const float pulse_x = pulse.at(xi);
        const float level = ctx.lv.at(xi) * (1.0f - depth + depth * pulse_x);  // drum-heavy: dip between hits, flare on them
        const float shade_depth = W::SHADOW_DEPTH * (kCalmDepth + kDepthSpan * npclip(energy, 0.0f, 1.0f));
        const float chase = shadows(xi, ctx, gaps, shade_depth);
        float r, g, b;
        hsv_to_rgb(cooled(turn + span * xi, cool), W::CHASE_SAT, level * chase, r, g, b);
        // the energy's saturation scale (calm = washed toward white) and brightness ceiling, each shaded by the mode
        const float grey = pymax(pymax(r, g), b);
        const float sk = (W::SAT_CALM + (W::SAT_WILD - W::SAT_CALM) * energy) * desat / W::CHASE_SAT;
        const float top = (W::TOP_CALM + (W::TOP_WILD - W::TOP_CALM) * energy) * dim * swing_hush;
        rgb[3 * i] = (grey + (r - grey) * sk) * top;
        rgb[3 * i + 1] = (grey + (g - grey) * sk) * top;
        rgb[3 * i + 2] = (grey + (b - grey) * sk) * top;
    }

    // The melody glow and its ring first, then the flashes over it, every one a Dirichlet kernel (the heard events most when
    // the music is calm, the beat ring among them): the glow's ring never eats a flash, and the flashes' dark lobes carve the
    // glow round each one.
    apply_melody_glow(rgb, f, n, dt, s);
    apply_ticks(rgb, f, n, m, dt, s, ring);

    // drop_accent: any drop (an entrance, or a sudden loud hit) swells the whole strip, at any mood; it springs toward its
    // envelope, so the drop swells in rather than jumping
    const float swell = pymax(0.0f, s.springs.swell.follow(pymax(clip01(f.entrance), clip01(f.hit)), dt));
    const float scale = 1.0f + W::DROP_SWELL * swell;
    const float bar = bar_swell(f);   // the bar's swell last (after _final), as the Python: a drop's swell rides on it
    for (int j = 0; j < n; ++j) {  // _final: a pixel over full is scaled down whole, keeping its hue, not clipped toward pastel
        float* p = rgb + 3 * j;
        for (int ch = 0; ch < 3; ++ch) p[ch] *= scale;
        const float mx = pymax(1.0f, pymax(pymax(p[0], p[1]), p[2]));
        p[0] = p[0] / mx * bar;
        p[1] = p[1] / mx * bar;
        p[2] = p[2] / mx * bar;
    }
    soft_landing(rgb, f, n, dt, s);  // the song's end eases the whole picture into its dim glow (exactly rgb at 0)
    for (int i = 0; i < 3 * n; ++i) rgb[i] = npclip(rgb[i], 0.0f, 1.0f);
    s.frame += 1;
}

void rebase(EffectState& s, float shift) {
    s.last_t -= shift;
    s.hit_last_t -= shift;
    s.freeze_from -= shift;
    for (int k = 0; k < s.dir_count; ++k) {
        DirHit& h = dir_hit(s, k);
        h.born -= shift;
        h.key -= shift;
    }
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
