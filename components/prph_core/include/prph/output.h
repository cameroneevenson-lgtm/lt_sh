// Final stages between Core::render and the LEDs: virtual -> physical pixel resample, gamma, brightness, current
// limiter, temporal dither, GRB packing. Port of prph_strk/wled_output.py (to_bytes, to_float, gamma_lut, limit,
// limit_float, LimiterState, Dither, _within_budget, finish) and the upsample in tools/esp_profile.py's draw().
// Parity: tests/test_output_interp.cpp (gamma + limiter) and tests/test_dither.cpp (brightness + dither + budget)
// against tools/unit_vectors/output_interp.py and dither.py.
//
// Three ways out:
//   - finish (the float table, a Dither): the production path, wled_output.finish (gamma, brightness, limiter, the locked
//     dither, the budget). The output stage always dithers (2026-11-03).
//   - finish_bytes (the float table, no dither): wled_output.limit(to_bytes(...)), the pre-dither bytes the unit vectors
//     dump (tools/unit_vectors/output_interp.py), kept to hold the gamma table and the limiter to them.
//   - the uint8-LUT finish is the first port, kept so the callers that still hold a uint8 LUT build unchanged. Its table is
//     rounded to bytes, so it is within one LSB of pow, not exact: see make_gamma_table for what that cost.
#pragma once

#include <cstdint>

#include "prph_constants.h"

namespace prph::output {

constexpr int kMaxLeds = 360;                 // buffers.h kMaxLeds: the largest strip the fixed state covers
constexpr int kMaxChannels = 3 * kMaxLeds;    // one value per pixel and channel (RGB order)
constexpr int kGammaSteps = 1024;                 // intervals in the float gamma table
constexpr int kGammaTableSize = kGammaSteps + 1;  // ... and the end of the last

// 256-entry LUT: floor(255 * (i / 255) ^ gamma + 0.5), wled_output.gamma_lut. The legacy table (see finish below).
void make_gamma_lut(float gamma, uint8_t* lut);

// The float gamma table: table[i] = 255 * (i / kGammaSteps) ^ gamma, unrounded, kGammaSteps + 1 entries (4 KB). finish reads
// it linearly interpolated at kGammaSteps v, within 9e-5 of a level of pow(v, gamma) * 255 at gamma 2.2 (2e-4 at worst for
// 1.8..2.8; tests/test_output_interp.cpp measures it).
//
// Why not the byte table, and why not powf (the decision, with the measured cost of each):
//  - The byte LUT (make_gamma_lut) is rounded, so it is up to a whole level off pow. The current limiter reads the sum of the
//    bytes, feeds its own scale back, and floor(byte * scale) turns a one-level difference into two: over the two test vectors
//    with the wide hits on, one channel byte of 604800 was two levels off and the limiter scale 9.7e-4 off (the 1e-3 limit); at
//    200 fps 19 bytes of 2.4 M. It also leaves the dither nothing to work with: it needs the value between the levels.
//  - powf is as exact, but is 864 transcendentals a frame (173 k a second at 200 fps) on a chip whose draw budget is 5 ms.
//  - A float table with 255 intervals (1 KB) is within 1.3e-3 of a level, which is enough for the limiter (294 bytes of 604800
//    off by one, none by two) but not for the dither: it feeds a rounding difference forward as a shift of its own phase, and
//    the table's 1e-3 moved 6-19 % of the dithered bytes by one level against 0.06-0.17 % with exact pow. 1024 intervals
//    (this table) is 0.3-1.4 % and 4096 (16 KB) is 0.06-0.18 %, the same as pow: not worth 12 KB more.
// So the rule for the dither path is written down and tested (tests/test_dither.cpp): no byte two levels off, at most 3 % of
// the bytes one level off, and each channel's bytes summed over a run within one level of the Python's. Without the dither
// (finish_bytes) the bytes are 99.99 % identical.
void make_gamma_table(float gamma, float* table);

// wled_output.LimiterState plus the limit()'s parameters. scale is the scale applied to the previous frame.
struct Limiter {
    float max_ma = wled_output::MAX_MA_DEFAULT;
    float ma_per_led = wled_output::MA_PER_LED_DEFAULT;  // one LED at full white
    float idle_ma_per_led = wled_output::IDLE_MA_PER_LED_DEFAULT;
    float recover_s = wled_output::RECOVER_TAU_S;  // the applied scale climbs back with this time constant
    double scale = 1.0;  // the applied scale, carried in double as the Python's (limiter_step's recurrence)
};

// wled_output.Dither: temporal dither, locked. apply() takes the float frame in 0..255 units, one value per pixel and
// channel in R, G, B order (after gamma, brightness and the limiter), and returns bytes in the same order. One threshold
// per pixel and frame, shared by its three channels: out = floor(v) + (frac(v) > theta), so they step together and the
// colour stays blended. theta is 32-bit fixed point (2^32 a whole level), stepping by the golden ratio each frame from a
// per-pixel start (kLockPixel), integer arithmetic as the Python's; a pixel whose brightest channel is under
// DITHER_LOCK_FLOOR is rounded. Its only state is the phase and the strip's size: reset() starts both over, as does a frame
// of another size.
struct Dither {
    int channels = 0;    // the channel count of the last frame (0: none yet; the Python's _pixels is None)
    uint32_t phase = 0;  // the next frame's threshold at pixel 0

    // wled_output._LOCK_STEP / _LOCK_PIXEL: int(PHI * 2^32 + 0.5), the same double arithmetic as the Python
    static constexpr uint32_t kLockStep = static_cast<uint32_t>(0.6180339887498949 * 4294967296.0 + 0.5);
    static constexpr uint32_t kLockPixel = static_cast<uint32_t>(0.7548776662466927 * 4294967296.0 + 0.5);

    Dither() { reset(); }
    void reset();
    // v and out: `n` values (a multiple of 3, at most kMaxChannels). v may equal nothing in out.
    void apply(const float* v, int n, uint8_t* out);
    // wled_output.Dither.relock: each pixel with a channel flagged in bit 0 of mark[] has its threshold raised to the
    // largest fraction flagged, so every channel of it with a fraction at or below that, still above floor(v), is lowered a
    // level in out[] and flagged. Only lowers; nothing is paid back. Call it right after the apply() (a Dither that has not
    // applied a frame of n channels does nothing).
    void relock(uint8_t* out, uint8_t* mark, const float* v, int n) const;

  private:
    // frac(v) in 1 / 2^32 of a level: exact (a power-of-two scale of v - floor(v), below 2^32), as the Python's floor
    static uint32_t lock_frac(float v, float base) { return static_cast<uint32_t>((v - base) * 4294967296.0f); }
};

// Scratch for the float path, so a frame allocates nothing. One per output stage.
struct Work {
    float v[kMaxChannels];      // the gamma/brightness/limiter value of each channel, R, G, B order
    uint8_t out[kMaxChannels];  // the dithered (or, finish_bytes, rounded) bytes
    uint8_t mark[kMaxChannels]; // within_budget's flags
};

// wled_output._within_budget: `out` (the dithered frame of the float frame `v`, n = 3 x pixels channels) with the channels
// that rounded up lowered a level each, the largest rounding first (ties by lower index), until the estimated current is
// within max_ma, then Dither::relock lowers their pixels' other channels with them; changes nothing when it already fits.
// mark is n bytes of scratch.
void within_budget(uint8_t* out, const float* v, int n, float max_ma, float ma_per_led, float idle_ma_per_led,
                   const Dither& dither, uint8_t* mark);

// The production finish. rgb: n_virtual x 3 floats (0..1, the Core::render output). Linearly resampled to n_leds pixels
// (np.linspace(0, 1, n) on both ends), gamma-corrected through the float table, scaled by brightness (< 1), limited as
// wled_output.limit_float does, dithered, and held within max_ma. Writes n_leds x 3 bytes in G, R, B wire order. dt =
// seconds since the last call (the draw period). n_leds <= kMaxLeds; nothing is written beyond that.
void finish(const float* rgb, int n_virtual, int n_leds, const float* gamma_table, float brightness, Dither& dither,
            Limiter& limiter, float dt, Work& work, uint8_t* grb);

// wled_output._limiter_scale: the scale a frame gets, given the sum of its channel values (0..255 units); updates
// limiter.scale. The scale this frame needs applies at once; the applied scale climbs back toward 1 with recover_s and
// never exceeds this frame's own requirement. finish() and finish_bytes() call it; test_output_interp drives it alone.
float limiter_step(Limiter& limiter, float total, int n_leds, float dt);

// wled_output.limit(to_bytes(rgb, gamma)): the same resample and gamma, rounded to a byte, then limited on the bytes (floor
// of the scale); no brightness, no dither. The reference the unit vectors dump before the output stage; not the show's path.
void finish_bytes(const float* rgb, int n_virtual, int n_leds, const float* gamma_table, Limiter& limiter, float dt,
                  Work& work, uint8_t* grb);

// The first port, kept for callers that hold a uint8 LUT (Core::init / Buffers::gamma_lut): gamma through the byte LUT
// (linear between its entries, at 255 v), then limited as wled_output.limit does; no brightness, no dither. Within one
// level of the Python on all but ~1e-5 of channel bytes; finish_bytes above is the exact one.
void finish(const float* rgb, int n_virtual, int n_leds, const uint8_t* gamma_lut, Limiter& limiter, float dt,
            uint8_t* grb);

}  // namespace prph::output
