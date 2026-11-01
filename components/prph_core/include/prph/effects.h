// prph::effects -- port of prph_strk/wled_effects.py `render` and every helper it calls: one spectrum chase with its
// shadows drawn at a per-pixel energy, their movement (the beat's alone: lines are lights), the groove's surges, the
// rainbow, the music's colours (key/chord, colour_clock off; the old wheel is a setting), the melody glow and its ring (a
// setting, off; drawn before the ticks), ticks and their rings, the crash flash and the drop's swell. See the .cpp for the
// order-sensitive update order.
//
// The wide hits' constellation (or, with `interlace`, the interlaced animation) and the spark queue keyed on show time
// live in the ticks' glow; `inertia` adds the springs (ShowSprings), the tick rise buffer and the sprung ring, crash,
// surge, swell, shadows and hue.
//
// Float only, no allocation: EffectState owns every array (fixed capacity kMaxPixels), the caller owns the output.
#pragma once

#include <cstdint>

#include "prph/features.h"
#include "prph/inertia.h"

// PRPH_GLOW_COLOUR (compile-time, default 1): 0 leaves the coloured melody glow (Config::melody_glow_colour) out of the
// build, and with it EffectState's per-pixel trail colour and its blur kernel (about 3.9 kB of Buffers). Core::init then refuses
// a config that asks for it; the white melody glow is unchanged. The host builds keep it; lt_sh builds with 0 (heap).
#ifndef PRPH_GLOW_COLOUR
#define PRPH_GLOW_COLOUR 1
#endif

namespace prph::effects {

constexpr int kMaxPixels = 288;     // the most pixels render() draws (2 x 144 virtual, or every LED of a 288-LED strip)
constexpr int kQueueMax = prph::wled_effects::WIDE_QUEUE_MAX;  // sparks waiting for their frame; past this the oldest drop
constexpr int kMaxKernel = 2 * 24 + 1;  // the widest blur kernel: ceil(3 * 0.027 * (288 - 1)) = 24 taps each side
constexpr int kMaxGlowKernel = 2 * 52 + 1;  // the coloured glow's: sigma 0.06 * 288 px, ceil(3 * 17.28) = 52 taps each side
// The melody glow's ring: the ticks' ring widened by MELODY_GLOW_SIGMA / TICK_SIGMA, its surround sigma 0.027 x 0.02 / 0.009
// = 0.06 of the strip, ceil(3 * 0.06 * (288 - 1)) = 52 taps each side.
constexpr int kMaxGlowRingKernel = 2 * 52 + 1;

// A distance in waves that grows without bound (the shadows' flow), kept as whole waves plus a fraction in [0, 1) so
// float precision does not erode as a song goes on. Everything drawn from it is periodic in the wave (the shadows),
// and the rainbow reads only its per-frame change.
struct Wave {
    int32_t whole = 0;
    float frac = 0.0f;
    void add(float d);
};

// One queued spark (wled_effects.Spark): due at show time t_due (a double, stored on the draw the Python's float64 clock
// lands it on, so the float32 show time's grain cannot move it: effects.cpp on_draw), a Gaussian of `sigma` and `amount`
// at `x`. A glint is lit for one draw frame and never stored.
struct Spark {
    double t_due = 0.0;
    float x = 0.0f, amount = 0.0f, sigma = 0.0f;
    bool glint = false;
};

// The springs inertia draws with (wled_effects.ShowSprings). The amplitudes start at 0, the shadows and the colour unset
// (they start where they first are).
struct ShowSprings {
    inertia::Spring ring{prph::wled_effects::RING_T, 1.0f, 0.0f};
    inertia::Spring crash{prph::wled_effects::CRASH_T, 1.0f, 0.0f};
    inertia::Spring surge{prph::wled_effects::SURGE_T, 1.0f, 0.0f};
    inertia::Spring swell{prph::wled_effects::SURGE_T, 1.0f, 0.0f};
    inertia::Spring shadow{prph::wled_effects::SHADOW_T};   // its error is kept as whole waves and a part (see drawn_*)
    inertia::CircularSpring hue{prph::wled_effects::MUSIC_HUE_T};
};

// Slow accumulators (wled_effects.EffectState), one per show. A default-constructed one is a fresh show.
struct EffectState {
    float chase_phase = 0.0f;
    float chase_travel = 0.0f;       // the beat clock in waves, kept mod 2 (only the calm sway's sin(pi x) and chase_phase read it)
    Wave shadow_flow;                // how far the shadows have flowed (the wild share of the travel, signed)
    float flow_dir = 1.0f;           // +1 toward the treble end, -1 back; a drop flips it
    // The shadows' shift (flow + calm sway) as the Python's one number: whole waves and a part.
    int32_t shift_whole = 0;
    float shift_part = 0.0f;
    bool have_chase_speed = false;   // chase_speed is None until the first frame
    float chase_speed = 0.0f;        // waves per second, eased
    float surge = 0.0f;
    float last_hit = 0.0f;
    bool have_sound = false;
    float sound = 0.0f;              // the sound's brightness (Timbre.centroid), eased
    bool have_rainbow_from = false;
    int32_t rainbow_from_whole = 0;
    float rainbow_from_part = 0.0f;
    float rainbow_pace = 0.0f;
    float rainbow_push = 0.0f;
    // The Python holds `freeze_until = t + FREEZE_S` and tests `t < freeze_until`; here the start is kept and the test is
    // `t - start < FREEZE_S - kTimeEdgeS` (exact in float32, where a rounded sum would flip it by an ulp; the edge falls on
    // a draw, and kTimeEdgeS gives the exact answer there rather than the grain's: effects.cpp).
    bool freezing = false;
    float freeze_from = 0.0f;
    float pending_snap = 0.0f;
    bool have_hue_vec = false;
    float hue_x = 0.0f, hue_y = 0.0f;   // the base hue as a point on the unit circle, eased
    bool have_last_t = false;
    float last_t = 0.0f;
    int32_t frame = 0;

    // Per-pixel layers: the hits' fading glow, and the melody glow with its smear (None while the option is off).
    int tick_n = 0;                  // the pixel count tick_glow was last drawn at (0: not yet)
    float tick_glow[kMaxPixels] = {};
    bool have_melody_glow = false;
    int melody_glow_n = 0;
    float melody_glow[kMaxPixels] = {};
    bool have_glow_x = false;
    float glow_x = 0.0f;
    float glow_waves = 0.0f;         // the glow's own place: the line's note and bend in waves, eased (not scaled by the lead)
    bool glow_lit = false;           // the glow was lit last frame (it snaps to its place when it comes on, and holds while off)
    // The coloured melody glow ([wled] melody_glow_colour, set by Core::restart; off: the white glow): each pixel of the
    // trail keeps the colour it was lit in, the bend's eased speed (glow_vel, cents/s) turns the hue, glow_motion brightens it.
    bool glow_colour = false;
#if PRPH_GLOW_COLOUR
    bool have_glow_rgb = false;
    float glow_rgb[kMaxPixels * 3] = {};
#endif
    // [wled] spark_width / colour_hits / clear_hits (set by Core::restart; off). colour_hits: this frame's flash colour at a
    // pixel is hsv(hit_turn + hit_span * x, HIT_SAT, 1), the chase's own hue (have_hit_hue while it is drawn). hit_gap /
    // hit_tau / hit_last_t: clear_hits' eased gap between frames carrying a hit and the afterglow it gives (TICK_TAU_S when off).
    float spark_width = 1.0f;
    bool colour_hits = false, clear_hits = false;
    float hit_gap = 1.0f, hit_tau = prph::wled_effects::TICK_TAU_S;
    bool have_hit_last = false;
    float hit_last_t = 0.0f;
    bool have_hit_hue = false;
    float hit_turn = 0.0f, hit_span = 0.0f;
    float glow_vel = 0.0f;
    float glow_lean = 0.0f;
    float glow_motion = 0.0f;
    bool have_glow_bend = false;
    float glow_bend = 0.0f;

    // The spark queue (time-keyed, oldest first) and the scatter's hash count.
    int pending_n = 0;
    Spark pending[kQueueMax];
    int32_t bursts = 0;
    // How the show is drawn ([wled] fps, inertia, and the interlaced wide hit that rides on it): set before the first frame.
    int draw_fps = prph::wled_effects::TUNED_FPS;
    bool inertia = false;
    bool interlace = false;
    // Inertia's state: the springs; the hits not yet drained into tick_glow; the drop's lift before its spring; where the
    // shadows are drawn (whole waves + a part, sprung toward shift_*); the rainbow's push not yet built up.
    ShowSprings springs;
    float tick_in[kMaxPixels] = {};
    float surge_raw = 0.0f;
    bool have_drawn = false;
    int32_t drawn_whole = 0;
    float drawn_part = 0.0f;
    float rainbow_in = 0.0f;

    // Scratch the frame needs and does not keep (here so render() never allocates).
    float kernel_step = 0.0f;        // the pixel step the blur kernels were built for (it follows n and mirror; 0: not yet)
    int kernel_r[2] = {0, 0};
    float kernel[2][kMaxKernel] = {};
    float glow_ring_step = 0.0f;     // ... and the melody glow's ring's (its own, wider kernels)
    int glow_ring_r[2] = {0, 0};
    float glow_ring_kernel[2][kMaxGlowRingKernel] = {};
#if PRPH_GLOW_COLOUR
    int glow_kernel_n = 0;            // the pixel count the coloured glow's picture-hue blur kernel was built for (0: not yet)
    int glow_kernel_r = 0;
    float glow_kernel[kMaxGlowKernel] = {};
#endif
    float x[kMaxPixels] = {};
    int x_n = 0;                      // the pixel count and the mirror x was laid out for (0: not yet)
    bool x_mirror = false;            // x is V-shaped (mirror): a hit's Gaussian then spans the whole strip
    float glow_out[kMaxPixels] = {};  // inertia: the glow as drawn (the stored one is never clipped, and glints are not in it)
    float ring[kMaxPixels] = {};
    float blur_a[kMaxPixels] = {};
    float blur_b[kMaxPixels] = {};
};

// Builds the table render() reads its Gaussians from (513 floats of static DRAM, docs/RENDER_LUT_PLAN.md 2c). Call it once
// before the first render(); Core::init does. Building it again rewrites the same values.
void init_tables();

// One frame: n pixels (1..kMaxPixels), rgb = n x 3 floats 0..1 (R, G, B interleaved). Mirrored, pixel i equals n-1-i.
void render(const Features& f, int n, bool mirror, EffectState& state, float* rgb);

// Move the show clock the state holds back by `s` seconds (Core's show-time rebase; s a multiple of the colour clock's
// PALETTE_PERIOD_S): the last frame's time, the freeze's start and every queued spark's due time. render() reads only
// differences of these with Features.t (and t mod PALETTE_PERIOD_S), so a frame drawn after the rebase is the same.
void rebase(EffectState& state, float s);

// np.interp(linspace(0, 1, n_leds), linspace(0, 1, n_virtual), column) for the three columns of an n_virtual x 3 frame:
// the virtual-pixel frame stretched linearly onto the strip, as tools/esp_profile.py does before the output stage.
void upsample(const float* rgb, int n_virtual, int n_leds, float* out);

}  // namespace prph::effects
