// prph::effects -- port of prph_strk/wled_effects.py `render` and every helper it calls: one spectrum chase with its
// shadows drawn at a per-pixel energy, their movement (the beat's alone: lines are lights), the groove's surges, the
// rainbow, the music's colours (the key and chord, else the sound's brightness), the melody glow and its ring (drawn
// before the hits), the ticks and echoes as collapsing Dirichlet kernels (their dark lobes taking light from the picture)
// with the strong ticks' converging rings and the converging beat spark, the wide hits' sparks and their rings, the crash
// flash and the drop's swell, every flash in the picture's own colour.
// The drawing has no options (2026-11-03: Cameron's look is the only one). See the .cpp for the order-sensitive update
// order.
//
// The wide hits' interlaced animation and the spark queue keyed on show time live in the ticks' glow; the drawing runs on
// springs (ShowSprings): the tick rise buffer and the sprung ring, crash, surge, swell, shadows and hue.
//
// Float only, no allocation: EffectState owns every array (fixed capacity kMaxPixels), the caller owns the output.
#pragma once

#include <cstdint>

#include "prph/features.h"
#include "prph/inertia.h"

// PRPH_GLOW_COLOUR (compile-time, default 1; no setting, no Python counterpart): the device's RAM escape hatch. 0 leaves the
// coloured melody glow out of the build, and with it EffectState's per-pixel trail colour and its blur kernel (about 3.9 kB
// of Buffers): the glow is then warm white (kWarmGlow in effects.cpp, the PC's colour before 2026-11-03), and everything
// else, its place, motion and brightness, is unchanged. Parity (G2) runs with 1, as the host builds do; lt_sh builds with 0.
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

// One tick or echo drawn as a collapsing Dirichlet kernel (wled_effects.DirHit): where, when it was heard (show time, rebased
// with the show clock), its own rise filter (inflow, level: TICK_RISE_S into the frame's afterglow; level is the envelope)
// and its converging ring's brightness (0: none).
struct DirHit {
    float at = 0.0f, born = 0.0f, inflow = 0.0f, level = 0.0f, ring = 0.0f;
};
constexpr int kDirHitsMax = prph::wled_effects::DIR_HITS_MAX;  // hits alive at once; a push past it overwrites the oldest

// The springs the drawing runs on (wled_effects.ShowSprings). The amplitudes start at 0, the shadows and the colour unset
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
    bool have_last_t = false;
    float last_t = 0.0f;
    int32_t frame = 0;

    // Per-pixel layers: the hits' fading glow, and the melody glow with its smear.
    int tick_n = 0;                  // the pixel count tick_glow was last drawn at (0: not yet)
    float tick_glow[kMaxPixels] = {};
    bool have_melody_glow = false;
    int melody_glow_n = 0;
    float melody_glow[kMaxPixels] = {};
    bool have_glow_x = false;
    float glow_x = 0.0f;
    float glow_waves = 0.0f;         // the glow's own place: the line's note and bend in waves, eased (not scaled by the lead)
    bool glow_lit = false;           // the glow was lit last frame (it snaps to its place when it comes on, and holds while off)
    // The glow's colour: each pixel of the trail keeps the colour it was lit in (compiled out with PRPH_GLOW_COLOUR 0: warm
    // white); the bend's eased speed (glow_vel, cents/s) turns the hue, glow_motion brightens it.
#if PRPH_GLOW_COLOUR
    bool have_glow_rgb = false;
    float glow_rgb[kMaxPixels * 3] = {};
#endif
    // This frame's flash colour at a pixel is hsv(hit_turn + hit_span * x, HIT_SAT, 1), the chase's own hue. hit_gap /
    // hit_tau / hit_last_t: the eased gap between frames carrying a hit and the afterglow it gives.
    float hit_gap = 1.0f, hit_tau = prph::wled_effects::TICK_TAU_S;
    bool have_hit_last = false;
    float hit_last_t = 0.0f;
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
    // The rate render() is called at ([wled] fps): set before the first frame.
    int draw_fps = prph::wled_effects::TUNED_FPS;
    // The springs' state: the springs; the hits not yet drained into tick_glow; the drop's lift before its spring; where
    // the shadows are drawn (whole waves + a part, sprung toward shift_*); the rainbow's push not yet built up.
    ShowSprings springs;
    float tick_in[kMaxPixels] = {};
    // The ticks and echoes alive as Dirichlet hits (wled_effects.EffectState.dir_hits): a ring buffer in birth order, the
    // oldest at dir_head; a push when full overwrites it (the Python's del hits[0]).
    DirHit dir_hits[kDirHitsMax];
    int dir_head = 0;
    int dir_count = 0;
    float surge_raw = 0.0f;
    bool have_drawn = false;
    int32_t drawn_whole = 0;
    float drawn_part = 0.0f;
    float rainbow_in = 0.0f;

    // Scratch the frame needs and does not keep (here so render() never allocates).
    int kernel_n = 0;                // the pixel count the blur kernels were built for (0: not yet)
    int kernel_r[2] = {0, 0};
    float kernel[2][kMaxKernel] = {};
    int glow_ring_n = 0;             // ... and the melody glow's ring's (its own, wider kernels)
    int glow_ring_r[2] = {0, 0};
    float glow_ring_kernel[2][kMaxGlowRingKernel] = {};
#if PRPH_GLOW_COLOUR
    int glow_kernel_n = 0;            // the pixel count the coloured glow's picture-hue blur kernel was built for (0: not yet)
    int glow_kernel_r = 0;
    float glow_kernel[kMaxGlowKernel] = {};
#endif
    float x[kMaxPixels] = {};
    int x_n = 0;                      // the pixel count x was laid out for (0: not yet)
    int dir_rot_n = 0;                // the pixel count the Dirichlet kernel's per-pixel rotation was set for (0: not yet)
    float dir_rot_c = 1.0f, dir_rot_s = 0.0f;   // cos and sin of pi x (one pixel step) / DIR_W
    float glow_out[kMaxPixels] = {};  // the glow as drawn (the stored one is never clipped, and glints are not in it)
    float ring[kMaxPixels] = {};
    float blur_a[kMaxPixels] = {};   // take_back's scratch; after it, apply_ticks' Dirichlet light ...
    float blur_b[kMaxPixels] = {};   // ... and dark
};

// Builds the table render() reads its Gaussians from (513 floats of static DRAM, docs/RENDER_LUT_PLAN.md 2c). Call it once
// before the first render(); Core::init does. Building it again rewrites the same values.
void init_tables();

// One frame: n pixels (1..kMaxPixels), rgb = n x 3 floats 0..1 (R, G, B interleaved), bass at pixel 0.
void render(const Features& f, int n, EffectState& state, float* rgb);

// Move the show clock the state holds back by `s` seconds (Core's show-time rebase): the last frame's time, the last hit's,
// the freeze's start, every queued spark's due time and every Dirichlet hit's birth. render() reads only differences of
// these with Features.t, so a frame drawn after the rebase is the same.
void rebase(EffectState& state, float s);

// np.interp(linspace(0, 1, n_leds), linspace(0, 1, n_virtual), column) for the three columns of an n_virtual x 3 frame:
// the virtual-pixel frame stretched linearly onto the strip, as tools/esp_profile.py does before the output stage.
void upsample(const float* rgb, int n_virtual, int n_leds, float* out);

}  // namespace prph::effects
