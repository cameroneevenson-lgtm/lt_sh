// prph::effects -- port of prph_strk/wled_effects.py (render and every helper it calls), float only.
//
// The Python is the reference and the order of its state updates is kept exactly, because EffectState is
// order-sensitive. render() runs, in this order (each line is one Python call; the pixel arithmetic between them is
// pure, so it is folded into one per-pixel pass):
//   1. dt, update_surge (the drop's lift, sprung), m; the per-pixel energy is max(m, CONTRAST_LIFT x the lift there)
//   2. move_shadows: speed (groove / free), the eased chase speed, the drop's freeze-and-snap, the travel and the flow, the
//      calm sway (only the beat moves them: lines are lights)
//   3. base_hue (the music's colour, on a circular spring), then rainbow_hue
//   4. drawn_shadows (the shadows' spring and the sprung beat)
//   5. the pixels: the spectrum chase in its shadows (their depth by the energy), the beat ring (in the chase's own hue,
//      hit_colours), the saturation scale and the brightness ceiling by the energy
//   6. apply_melody_glow (the glow, its ring taken back from beside it, then its light painted over the picture), then
//      apply_ticks (update_hit_tau, the crash flash, tick_glow (the wide hits' sparks), step_dir_hits, the sparks' ring,
//      dir_light's dark lobes, then the brightest light); the two share take_back
//   7. drop_accent (the swell, sprung), _final (a pixel over full scaled down whole) and the clip.
//
// The drawing has no options (2026-11-03): it always runs on springs (inertia.h): the beat ring, crash, drop lift and
// swell, the colour (a circular spring), where the shadows are drawn, and the tick glow behind a rise buffer; every flash
// takes the picture's own colour; hits combine by max and fade faster as they come faster. The wide hits' interlaced
// sparks go through one time-keyed queue (state.pending), drawn on the draw frame nearest their time.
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
constexpr float kInvRingWidth = 1.0f / W::RING_WIDTH;
constexpr float kInvCrashSpan = 1.0f / (W::CRASH_FULL - W::CRASH_FROM);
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
    const float key = kTwoPi * (f.key_turn + f.chord_turn);
    const float w = ramp(f.key_conf, W::KEY_COLOUR_FROM, W::KEY_COLOUR_FULL);
    const float tx = (1.0f - w) * std::cos(without) + w * std::cos(key);
    const float ty = (1.0f - w) * std::sin(without) + w * std::sin(key);
    return s.springs.hue.step(std::atan2(ty, tx) / kTwoPi, dt);
}

// Pixel i's flash colour, hsv(the chase's hue there, HIT_SAT, 1) (wled_effects.hit_colours). The hue is
// render()'s own expression, turn + span * x, on the same operands, so it is the chase's to the bit.
inline void hit_tint(const EffectState& s, int i, float* out) {
    hsv_to_rgb(s.hit_turn + s.hit_span * s.x[i], W::HIT_SAT, 1.0f, out[0], out[1], out[2]);
}

// -- ticks -------------------------------------------------------------------------------------------------------------

// wled_effects.tick_focus: each tick's drawn x, pulled TICK_FOCUS of the way to its event's strength-weighted centre (its
// event: neighbours closer than TICK_GROUP_X, chained).
void tick_focus(const Features& f, int n, float* drawn_x) {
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
        for (int j = start; j < k; ++j) drawn_x[order[j]] = f.ticks[order[j]][0];
        if (k - start > 1) {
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

// -- wide hits and the spark queue -----------------------------------------------------------------------------------------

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

// The pitch at x along the strip: tempo.x_of_hz turned round (low to high, a third for each of TICK_BANDS).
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

// A wide hit's interlaced sparks in show time (the module's WIDE_* comment): the centre now, the burst's glints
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

// A wide hit this frame: its interlaced sparks queued in show time.
void schedule_wide(const Features& f, EffectState& s) {
    if (f.wide <= 0.0f || f.n_wide_at < 1) return;
    s.bursts += 1;
    const float cs = f.wide_at[0][1];
    // every counted hit shows at least WIDE_DRAW_FLOOR bright, as a tick does (TICK_FLOOR); its partials keep their share
    const float level = W::WIDE_DRAW_FLOOR + (1.0f - W::WIDE_DRAW_FLOOR) * clip01(f.wide);
    const float scale = (cs > 0.0f) ? level / cs : 0.0f;
    schedule_interlaced(f, s, s.bursts, level, scale);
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
// step over float rounding; the test stays in the loop, so the result is the full loop's exactly). An `at` that is not
// finite, or one pixel: every pixel.
inline void hit_span(float at, float sigma, int n, int& lo, int& hi) {
    lo = 0;
    hi = n;
    if (n < 2 || !std::isfinite(at)) return;
    const float last = static_cast<float>(n - 1);
    const float a = npclip((at - 10.0f * sigma) * last, -2.0f, last + 2.0f);
    const float b = npclip((at + 10.0f * sigma) * last, -2.0f, last + 2.0f);
    lo = static_cast<int>(fast_floor(a)) - 1;
    hi = -static_cast<int>(fast_floor(-b)) + 2;  // ceil(b) + 2: one past the last pixel lit, and one to spare
    if (lo < 0) lo = 0;
    if (hi > n) hi = n;
}

// wled_effects.spark_light: the light of the due sparks of one kind (0 glow, 1 glint) into out, dimmed by the mood as the
// ticks are: the brightest spark at each pixel, never their sum.
void spark_light(const Spark* due, int nd, const float* x, int n, float m, int kind, float* out) {
    const float dim = 1.0f - W::TICK_CALM_FAVOUR * m;
    for (int k = 0; k < nd; ++k) {
        if ((due[k].glint ? 1 : 0) != kind) continue;
        const float scale = due[k].amount * dim;
        const float sigma = due[k].sigma;
        const float inv_sigma = 1.0f / sigma;
        int lo, hi;
        hit_span(due[k].x, sigma, n, lo, hi);
        for (int i = lo; i < hi; ++i) {
            const float d = (x[i] - due[k].x) * inv_sigma;
            if (d * d > 100.0f) continue;  // beyond 10 sigma the Gaussian is < 2e-22: nothing to add
            const float v = scale * gauss(d * d);
            out[i] = (v > out[i]) ? v : out[i];
        }
    }
}

// wled_effects._gather_rising for one pixel: a hit's impulse v into the rise buffer, only what it adds above the light
// already on its way (the glow, in impulse units: glow x gain), so it tops a pixel up to its own peak and never stacks.
inline void put_hit(float& inflow, float v, const float* glow, int i, float gain) {
    v -= glow[i] * gain;
    if (v > inflow) inflow = v;
}

// The rise gain that makes every hit peak as high at any afterglow tau (tick_glow's and step_dir_hits').
inline float rise_gain(float tau) {
    return (tau == W::TICK_TAU_S) ? W::TICK_RISE_GAIN : 1.0f / inertia::peak_gain(W::TICK_RISE_S, tau);
}

// -- Dirichlet ticks ---------------------------------------------------------------------------------------------------
//
// wled_effects.step_dir_hits / dir_light / dirichlet_kernel. A hit's age edge (dropped DIR_LIFE_S after its birth; its
// edge) fall on draws at every rate; kTimeEdgeS on it, as the float32 reference
// (esp_profile.f32_time_edges sets DIR_EDGE_EPS_S to it). The kernel runs without libm or a divide per pixel: cos u across
// the pixels by rotation (u steps by pi dx / DIR_W, a constant cached on n), from the pixel nearest the hit both ways (the
// kernel is sharpest there, so the rotation's drift is least where it matters); cos(j u) by the Chebyshev recurrence;
// 1 / (2m + 1) from a table. One sin and one cos per hit per frame.

constexpr float kDirLifeEdge = W::DIR_LIFE_S - kTimeEdgeS;   // a hit at least this old is dropped
constexpr float kPiOverDirW = kPi / W::DIR_W;
constexpr float kInvCollapse = 1.0f / W::DIR_COLLAPSE_S;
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
void push_hit(EffectState& s, float at, float born, float inflow) {
    if (s.dir_count < kDirHitsMax) {
        s.dir_hits[(s.dir_head + s.dir_count) % kDirHitsMax] = DirHit{at, born, inflow, 0.0f};
        ++s.dir_count;
    } else {
        s.dir_hits[s.dir_head] = DirHit{at, born, inflow, 0.0f};
        s.dir_head = (s.dir_head + 1) % kDirHitsMax;
    }
}

// The live hits' rise filters stepped dt on the frame's afterglow (s.hit_tau, one coefficient set for all), those
// DIR_LIFE_S old dropped (born in order, so they are the oldest: a prefix), then this frame's born at f.t: a tick at its
// tick_focus place with TICK_FLOOR + its strength, dimmed by the calm favour; an echo at its own
// strength. A hit is born with its impulse in its inflow (level 0), so it shows from the next frame.
void step_dir_hits(const Features& f, float m, float dt, EffectState& s) {
    const float tau = s.hit_tau;
    if (s.dir_count > 0 && dt > 0.0f) {
        const inertia::RiseDecay rd = inertia::rise_decay_coeffs(dt, W::TICK_RISE_S, tau);
        for (int k = 0; k < s.dir_count; ++k) {
            DirHit& h = dir_hit(s, k);
            inertia::rise_decay(h.inflow, h.level, rd);
        }
    }
    while (s.dir_count > 0 && !(f.t - s.dir_hits[s.dir_head].born < kDirLifeEdge)) {
        s.dir_head = (s.dir_head + 1) % kDirHitsMax;
        --s.dir_count;
    }
    const int nt = (f.n_ticks < kMaxTicks) ? f.n_ticks : kMaxTicks;
    const int ne = (f.n_echoes < kMaxEchoes) ? f.n_echoes : kMaxEchoes;
    if (nt == 0 && ne == 0) return;
    const float gain = rise_gain(tau);
    const float dim = 1.0f - W::TICK_CALM_FAVOUR * m;
    float drawn[kMaxTicks];
    tick_focus(f, nt, drawn);
    for (int k = 0; k < nt; ++k) {
        const float strength = f.ticks[k][1];
        const float su = clip01(strength);
        push_hit(s, drawn[k], f.t, gain * (W::TICK_FLOOR + (1.0f - W::TICK_FLOOR) * su) * dim);
    }
    for (int k = 0; k < ne; ++k) push_hit(s, f.echoes[k][0], f.t, gain * f.echoes[k][1]);
}

// One pixel of a hit's kernel: level x the Hann-windowed Dirichlet kernel at cos u = c1, N = lo + fr (fr 0: lo's alone).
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

// A Gaussian of `sigma` at `c`, `bright` at its peak, max-combined into out (the rings and the beat spark).
void max_gauss(float c, float sigma, float bright, const float* x, int n, float* out) {
    const float inv_sigma = 1.0f / sigma;
    int lo, hi;
    hit_span(c, sigma, n, lo, hi);
    for (int i = lo; i < hi; ++i) {
        const float d = (x[i] - c) * inv_sigma;
        if (d * d > 100.0f) continue;  // beyond 10 sigma the Gaussian is < 2e-22
        const float v = bright * gauss(d * d);
        out[i] = npmax(out[i], v);
    }
}

// wled_effects.dir_kernels and beat_sparks: light (>= 0) and dark (<= 0) per pixel at show time f.t, the live hits'
// kernels (each its envelope x the kernel at its age's N; the positive lobes' brightest, the negative lobes' deepest), and
// apart from them the beat spark in `spark` (the kernels' light is tinted DIR_HIT_SAT, the spark's HIT_SAT). Returns
// whether any pixel is dark.
bool dir_light(const Features& f, int n, EffectState& s, float* light, float* dark, float* spark) {
    const float* x = s.x;
    for (int i = 0; i < n; ++i) light[i] = dark[i] = spark[i] = 0.0f;
    bool any_dark = false;
    if (s.dir_count > 0 && n > 1 && s.dir_rot_n != n) {   // the rotation by one pixel step
        const double step = 3.14159265358979323846 / (static_cast<double>(n - 1) * static_cast<double>(W::DIR_W));
        s.dir_rot_c = static_cast<float>(std::cos(step));
        s.dir_rot_s = static_cast<float>(std::sin(step));
        s.dir_rot_n = n;
    }
    for (int k = 0; k < s.dir_count; ++k) {
        const DirHit& h = dir_hit(s, k);
        const float age = f.t - h.born;
        if (h.level != 0.0f && std::isfinite(h.at)) {   // level 0 (born this frame): the kernel adds nothing
            const float a = npclip(age * kInvCollapse, 0.0f, 1.0f);
            const float size = pymax(1.0f, 1.0f + (static_cast<float>(W::DIR_N) - 1.0f) * a * a * (3.0f - 2.0f * a));
            const float fl = fast_floor(size);
            int lo = static_cast<int>(fl);
            float fr = size - fl;
            if (lo >= kDirTerms) {   // N never passes DIR_N; kept inside the table regardless
                lo = kDirTerms - 1;
                fr = 0.0f;
            }
            // the pixels with |x - at| < DIR_W (|u| < pi): a fifth of the strip
            int i0 = 0, i1 = n;
            if (n > 1) {
                const float last = static_cast<float>(n - 1);
                i0 = static_cast<int>(fast_floor(npclip((h.at - W::DIR_W) * last, -2.0f, last + 2.0f))) - 1;
                i1 = -static_cast<int>(fast_floor(-npclip((h.at + W::DIR_W) * last, -2.0f, last + 2.0f))) + 2;
                if (i0 < 0) i0 = 0;
                if (i1 > n) i1 = n;
            }
            while (i0 < i1 && !(std::fabs(x[i0] - h.at) < W::DIR_W)) ++i0;
            while (i1 > i0 && !(std::fabs(x[i1 - 1] - h.at) < W::DIR_W)) --i1;
            if (i0 < i1) {
                int ic = (n > 1) ? static_cast<int>(fast_floor(h.at * static_cast<float>(n - 1) + 0.5f)) : 0;
                ic = (ic < i0) ? i0 : ((ic > i1 - 1) ? i1 - 1 : ic);
                const float uc = kPiOverDirW * (x[ic] - h.at);
                const float c0 = std::cos(uc), s0 = std::sin(uc);
                const float rc = s.dir_rot_c, rs = s.dir_rot_s;
                float c = c0, sn = s0;
                for (int i = ic; i < i1; ++i) {   // outward toward the treble end
                    const float v = dir_value(c, lo, fr, h.level);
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
                    const float v = dir_value(c, lo, fr, h.level);
                    light[i] = pymax(light[i], pymax(v, 0.0f));
                    dark[i] = pymin(dark[i], pymin(v, 0.0f));
                }
            }
        }
    }
    for (int i = 0; i < n; ++i) any_dark = any_dark || (dark[i] != 0.0f);
    if (f.bpm > 0.0f && f.confidence >= tempo::TEMPO_CONF_MIN) {   // the shadows ride the beat: its spark comes in
        const float lead = (clip01(f.phase) - (1.0f - W::BEAT_LEAD)) * kInvBeatLead;
        const float bright = W::BEAT_LEVEL * lead * clip01(f.phase_sure);
        if (lead > 0.0f && bright > 0.0f) max_gauss(W::BEAT_FROM * (1.0f - lead), 2.0f * W::TICK_SIGMA, bright, x, n, spark);
    }
    return any_dark;
}

// The afterglow for this frame (s.hit_tau): DENSE_TAU_SHARE of the eased gap between frames carrying a hit (a tick, an
// echo, a wide hit), DENSE_TAU_MIN..TICK_TAU_S. A pause counts as a long gap at once.
void update_hit_tau(const Features& f, EffectState& s) {
    if (f.n_ticks > 0 || f.n_echoes > 0 || f.wide > 0.0f) {
        if (s.have_hit_last && f.t > s.hit_last_t) s.hit_gap += (f.t - s.hit_last_t - s.hit_gap) * W::DENSE_GAP_EASE;
        s.hit_last_t = f.t;
        s.have_hit_last = true;
    }
    const float gap = s.have_hit_last ? pymax(s.hit_gap, f.t - s.hit_last_t) : s.hit_gap;
    s.hit_tau = pymin(W::TICK_TAU_S, pymax(W::DENSE_TAU_MIN, W::DENSE_TAU_SHARE * gap));
}

// Per pixel 0..1: each wide hit's spark is an impulse into the rise buffer (tick_in), which drains into the glow over
// TICK_RISE_S while the glow fades over the frame's afterglow (hit_tau, which apply_ticks sets first), so a hit grows to its
// height ~24 ms on (TICK_RISE_GAIN) rather than popping on. A glint is drawn for this frame only and never stored. The
// state is never clipped; the copy drawn is. Returns the glow as drawn. The ticks and echoes are not drawn here (the show
// hands the Python's tick_glow none since 2026-11-03): they are Dirichlet hits (step_dir_hits, dir_light).
const float* tick_glow(const Features& f, int n, float m, float dt, EffectState& s) {
    float* glow = s.tick_glow;
    const float* x = s.x;
    if (s.tick_n != n) {
        for (int i = 0; i < kMaxPixels; ++i) glow[i] = s.tick_in[i] = 0.0f;
        s.tick_n = n;
    }
    const inertia::RiseDecay rd = inertia::rise_decay_coeffs(dt, W::TICK_RISE_S, s.hit_tau);
    const float gain = rise_gain(s.hit_tau);   // every hit peaks as high at any tau
    float* inflow = s.tick_in;
    for (int i = 0; i < n; ++i) {
        inertia::rise_decay(inflow[i], glow[i], rd);
        if (glow[i] < kGlowFlush) glow[i] = 0.0f;
        if (inflow[i] < kGlowFlush) inflow[i] = 0.0f;
    }
    float* out = s.glow_out;
    for (int i = 0; i < n; ++i) out[i] = glow[i];
    if (f.wide > 0.0f || s.pending_n > 0) {  // nothing below runs without a wide hit
        schedule_wide(f, s);
        Spark due[kQueueMax];
        const int nd = take_due(s, dbl(f.t), due);
        if (nd > 0) {
            float lit[kMaxPixels] = {};
            spark_light(due, nd, x, n, m, 0, lit);
            for (int i = 0; i < n; ++i) put_hit(inflow[i], gain * lit[i], glow, i, gain);
            for (int i = 0; i < n; ++i) lit[i] = 0.0f;
            spark_light(due, nd, x, n, m, 1, lit);
            for (int i = 0; i < n; ++i) out[i] = (lit[i] > glow[i]) ? lit[i] : glow[i];
        }
    }
    for (int i = 0; i < n; ++i) out[i] = npmin(out[i], 1.0f);
    return out;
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

// Draw the hits: a ringing crash cymbal flashes the treble end; the wide hits' sparks and glints take their light back from
// the picture in a soft ring around them; the ticks' and echoes' Dirichlet kernels darken it under their negative lobes; then
// the brightest of the sparks, the kernels' positive lobes and the beat spark is added. Every flash
// is in the picture's colour where it lands (hit_tint). The frame's afterglow (update_hit_tau) is set first, from every hit
// this frame carries. dir_light runs after take_back (the Python's runs before it: it reads only the hits, which take_back
// does not touch), so its light, dark and beat spark can use take_back's scratch, blur_a, blur_b and ring.
void apply_ticks(float* rgb, const Features& f, int n, float m, float dt, EffectState& s) {
    const float* x = s.x;
    update_hit_tau(f, s);
    // the crash springs toward its level: it swells in and rings out
    const float c = clip01(s.springs.crash.follow((f.crash > 0.0f) ? clip01(f.crash) : 0.0f, dt));
    float tint[3];
    if (c > 0.0f) {
        for (int i = 0; i < n; ++i) {
            float reach = npclip((x[i] - W::CRASH_FROM) * kInvCrashSpan, 0.0f, 1.0f);
            reach = reach * reach * (3.0f - 2.0f * reach);
            hit_tint(s, i, tint);
            for (int ch = 0; ch < 3; ++ch) {
                rgb[3 * i + ch] = rgb[3 * i + ch] + W::CRASH_GAIN * c * reach * tint[ch];
            }
        }
    }
    // the wide hits' sparks and glints, with the ring that takes their light back; the ticks and echoes are Dirichlet hits
    const float* glow = tick_glow(f, n, m, dt, s);
    step_dir_hits(f, m, dt, s);
    bool any = false;
    for (int i = 0; i < n; ++i) any = any || (glow[i] != 0.0f);
    if (any) {
        if (s.kernel_n != n) {  // the kernels depend on the pixel step, that is on n alone, so they are cached on it
            const float denom = pixel_step(x, n);
            make_kernel(W::TICK_SURROUND_SIGMA / denom, s.kernel_r[0], s.kernel[0]);
            make_kernel(W::TICK_CORE_SIGMA / denom, s.kernel_r[1], s.kernel[1]);
            s.kernel_n = n;
        }
        float added = 0.0f;
        for (int i = 0; i < n; ++i) {
            hit_tint(s, i, tint);
            const float g = W::CLEAR_TICK_GAIN * glow[i];
            added += ((g * tint[0]) + (g * tint[1]) + (g * tint[2])) * kThird;
        }
        take_back(rgb, glow, n, added, s.kernel[0], s.kernel_r[0], s.kernel[1], s.kernel_r[1], s);
    }
    float* light = s.blur_a;   // take_back is done with its scratch
    float* dark = s.blur_b;
    float* spark = s.ring;
    if (dir_light(f, n, s, light, dark, spark)) {   // the negative lobes take light from the picture
        for (int i = 0; i < n; ++i) {
            const float keep = npclip(1.0f + W::DIR_DARK * dark[i], 0.0f, 1.0f);
            for (int ch = 0; ch < 3; ++ch) rgb[3 * i + ch] = rgb[3 * i + ch] * keep;
        }
    }
    constexpr float kDirSat = W::DIR_HIT_SAT / W::HIT_SAT;
    for (int i = 0; i < n; ++i) {
        const float kernel = npmin(light[i], 1.0f);
        const float lit = npmax(glow[i], npmin(npmax(light[i], spark[i]), 1.0f));   // the brighter, never the sum
        if (lit == 0.0f) continue;   // adds nothing (the Python adds 0 x tint, or nothing when no pixel is lit)
        hit_tint(s, i, tint);
        if (kernel > 0.0f) {   // the kernels' share of the light in DIR_HIT_SAT: hsv(h, s, 1) is 1 - s g(h) (dir_tint)
            const float share = kernel / lit;
            for (int ch = 0; ch < 3; ++ch) tint[ch] = tint[ch] + share * ((1.0f - kDirSat * (1.0f - tint[ch])) - tint[ch]);
        }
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
// brightest of that and its fading trail, and its light taken back from beside it (the ticks' ring, widened by
// MELODY_GLOW_SIGMA / TICK_SIGMA, under the whole trail); exactly the picture as it was while no lead has lit it. It is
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
    // a shorter smear in a dense fill (last frame's hit_tau)
    const float decay = std::exp(-dt / (W::MELODY_GLOW_TAIL_S * s.hit_tau / W::TICK_TAU_S));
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
        const float amp = W::MELODY_GLOW_LEVEL * gate * bright;
        int i0 = 0, i1 = -1;
        if (amp > W::MELODY_GLOW_FLOOR) {
            const float reach = W::MELODY_GLOW_SIGMA * std::sqrt(2.0f * std::log(amp / W::MELODY_GLOW_FLOOR));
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
            const float d = off * kInvMelodyGlowSigma;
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
    // The energy: the song's mood lifted by a drop (m), then, per pixel, by a band standing out from the rest of the song.
    const float m = pymax(smoothstep(f.mood), W::SURGE_LIFT * s.surge);
    const Interp3 lift = make_interp3(npclip(f.lift[0], 0.0f, 1.0f), npclip(f.lift[1], 0.0f, 1.0f), npclip(f.lift[2], 0.0f, 1.0f));
    move_shadows(f, m, dt, s);
    const float turn = base_hue(f, dt, s) + rainbow_hue(dt, s);  // the music's colour, pushed round by the rainbow

    // The spectrum chase's inputs: the level curve follows the song's own mood, not a drop's lift (which would expand the
    // levels and darken the swell)
    const float expo = 1.0f + (W::LEVEL_EXPAND_WILD - 1.0f) * smoothstep(f.mood);
    ShadowCtx ctx;
    float lv[3];
    for (int b = 0; b < 3; ++b) lv[b] = std::pow(npclip(f.levels[b], 0.0f, 1.0f), expo);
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
    // every flash takes the chase's own hue where it lands (hit_tint)
    s.hit_turn = turn;
    s.hit_span = span;
    const float beat = clip01(f.beat);
    const float front = 1.0f - beat;
    const float amp = clip01(pinch_beat);  // the ring's sprung strength, drawn where the beat itself has got to
    const float ring_gain = amp * (W::RING_BASE + W::RING_MOOD * m);
    constexpr float kCalmDepth = W::SHADOW_CALM_DEPTH, kDepthSpan = 1.0f - W::SHADOW_CALM_DEPTH;

    for (int i = 0; i < n; ++i) {
        const float xi = x[i];
        const float energy = npmax(m, W::CONTRAST_LIFT * lift.at(xi));
        // The spectrum chase, bass on the left third and treble on the right, in its shadows (deeper as the energy rises)
        const float pulse_x = pulse.at(xi);
        const float level = ctx.lv.at(xi) * (1.0f - depth + depth * pulse_x);  // drum-heavy: dip between hits, flare on them
        const float shade_depth = W::SHADOW_DEPTH * (kCalmDepth + kDepthSpan * npclip(energy, 0.0f, 1.0f));
        const float chase = shadows(xi, ctx, gaps, shade_depth);
        float r, g, b;
        hsv_to_rgb(turn + span * xi, W::CHASE_SAT, level * chase, r, g, b);
        // The beat ring, in the chase's colour where it lands, travelling from the bass end as it decays
        if (amp > 0.0f) {
            const float q = (xi - front) * kInvRingWidth;
            const float flash = ring_gain * gauss(2.0f * (q * q));  // exp(-q^2)
            float tint[3];
            hit_tint(s, i, tint);
            r += flash * tint[0];
            g += flash * tint[1];
            b += flash * tint[2];
        }
        // the energy's saturation scale (calm = washed toward white) and brightness ceiling
        const float grey = pymax(pymax(r, g), b);
        const float sk = (W::SAT_CALM + (W::SAT_WILD - W::SAT_CALM) * energy) / W::CHASE_SAT;
        const float top = W::TOP_CALM + (W::TOP_WILD - W::TOP_CALM) * energy;
        rgb[3 * i] = (grey + (r - grey) * sk) * top;
        rgb[3 * i + 1] = (grey + (g - grey) * sk) * top;
        rgb[3 * i + 2] = (grey + (b - grey) * sk) * top;
    }

    // The melody glow and its ring first, then the hits over it: every hit in any band glows
    // briefly at its pitch, most when the music is calm. The glow's ring never eats a spark, and the ticks' ring carves the
    // glow round each spark.
    apply_melody_glow(rgb, f, n, dt, s);
    apply_ticks(rgb, f, n, m, dt, s);

    // drop_accent: any drop (an entrance, or a sudden loud hit) swells the whole strip, at any mood; it springs toward its
    // envelope, so the drop swells in rather than jumping
    const float swell = pymax(0.0f, s.springs.swell.follow(pymax(clip01(f.entrance), clip01(f.hit)), dt));
    const float scale = 1.0f + W::DROP_SWELL * swell;
    for (int j = 0; j < n; ++j) {  // _final: a pixel over full is scaled down whole, keeping its hue, not clipped toward pastel
        float* p = rgb + 3 * j;
        for (int ch = 0; ch < 3; ++ch) p[ch] *= scale;
        const float mx = pymax(1.0f, pymax(pymax(p[0], p[1]), p[2]));
        p[0] /= mx;
        p[1] /= mx;
        p[2] /= mx;
    }
    for (int i = 0; i < 3 * n; ++i) rgb[i] = npclip(rgb[i], 0.0f, 1.0f);
    s.frame += 1;
}

void rebase(EffectState& s, float shift) {
    s.last_t -= shift;
    s.hit_last_t -= shift;
    s.freeze_from -= shift;
    for (int i = 0; i < s.pending_n; ++i) s.pending[i].t_due -= static_cast<double>(shift);
    for (int k = 0; k < s.dir_count; ++k) dir_hit(s, k).born -= shift;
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
