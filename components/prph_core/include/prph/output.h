// Final stages between Core::render and the LEDs: virtual -> physical pixel resample, gamma, brightness, current
// limiter, temporal dither, GRB packing. Port of prph_strk/wled_output.py (to_bytes, to_float, gamma_lut, limit,
// limit_float, LimiterState, Dither, _within_budget, finish) and the upsample in tools/esp_profile.py's draw().
// Parity: tests/test_output_interp.cpp (gamma + limiter) and tests/test_dither.cpp (brightness + dither + budget)
// against tools/unit_vectors/output_interp.py and dither.py.
//
// Two finish() overloads:
//   - the float-table one is the production path. It reproduces wled_output.finish for every setting, with and without
//     dither and brightness; with neither it is exactly limit(to_bytes(...)).
//   - the uint8-LUT one is the first port, kept so the callers that still hold a uint8 LUT build unchanged. Its table is
//     rounded to bytes, so it is within one LSB of pow, not exact: see make_gamma_table for what that cost.
#pragma once

#include <cstdint>

#include "prph_constants.h"

namespace prph::output {

constexpr int kMaxLeds = 360;                 // buffers.h kMaxLeds: the largest strip the fixed state covers
constexpr int kMaxChannels = 3 * kMaxLeds;    // the dither's residual: one float per pixel and channel (RGB order)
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
// the bytes one level off, and each channel's bytes summed over a run within one level of the Python's: the residual carries
// the difference, nothing is lost. Without the dither the bytes are 99.99 % identical.
void make_gamma_table(float gamma, float* table);

// wled_output.LimiterState plus the limit()'s parameters. scale is the scale applied to the previous frame.
struct Limiter {
    float max_ma = wled_output::MAX_MA_DEFAULT;
    float ma_per_led = wled_output::MA_PER_LED_DEFAULT;  // one LED at full white
    float idle_ma_per_led = wled_output::IDLE_MA_PER_LED_DEFAULT;
    float recover_s = wled_output::RECOVER_TAU_S;  // the applied scale climbs back with this time constant
    float scale = 1.0f;
};

// wled_output.Dither: temporal (error-feedback) dither. apply() takes the float frame in 0..255 units, one value per
// pixel and channel in R, G, B order (after gamma, brightness and the limiter), and returns bytes in the same order.
// Each channel carries the rounding error of its last frame into the next. The state is one float per channel, fixed
// size, and is rebuilt (the phase pattern) whenever the channel count changes or reset() is called.
//
// lock (Config::dither_lock, wled_output.Dither(lock=True)): one threshold per pixel and frame, shared by its three
// channels: out = floor(v) + (frac(v) > theta), so they step together. theta is 32-bit fixed point (2^32 a whole level),
// stepping by the golden ratio each frame from a per-pixel start (kLockPixel), integer arithmetic as the Python's; a pixel
// whose brightest channel is under DITHER_LOCK_FLOOR is rounded. Its only state is `phase` (residual[] is unused).
// lock is a setting: reset() keeps it.
struct Dither {
    float residual[kMaxChannels];
    int channels = 0;  // 0: no state yet (Python's _residual is None)
    bool lock = false;
    uint32_t phase = 0;  // locked: this frame's threshold at pixel 0

    // wled_output._LOCK_STEP / _LOCK_PIXEL: int(PHI * 2^32 + 0.5), the same double arithmetic as the Python
    static constexpr uint32_t kLockStep = static_cast<uint32_t>(0.6180339887498949 * 4294967296.0 + 0.5);
    static constexpr uint32_t kLockPixel = static_cast<uint32_t>(0.7548776662466927 * 4294967296.0 + 0.5);

    Dither() { reset(); }
    void reset();
    // v and out: `n` values (a multiple of 3, at most kMaxChannels). v may equal nothing in out.
    void apply(const float* v, int n, uint8_t* out);
    // The channels flagged in bit 0 of mark[] were sent a level lower than apply() gave: carry that level into their
    // residual, clamped as apply() clamps it, so the dither makes it up later. `v` as passed to apply(). Locked: nothing
    // (relock carried it).
    void lowered(const uint8_t* mark, const float* v, int n);
    // Locked only (wled_output.Dither.relock): each pixel with a channel flagged in bit 0 of mark[] has its threshold raised
    // to the largest fraction flagged, so every channel of it with a fraction at or below that, still above floor(v), is
    // lowered a level in out[] and flagged. Only lowers; nothing is paid back. Call it right after the apply().
    void relock(uint8_t* out, uint8_t* mark, const float* v, int n) const;

  private:
    void apply_locked(const float* v, int n, uint8_t* out);
    // frac(v) in 1 / 2^32 of a level: exact (a power-of-two scale of v - floor(v), below 2^32), as the Python's floor
    static uint32_t lock_frac(float v, float base) { return static_cast<uint32_t>((v - base) * 4294967296.0f); }
};

// Scratch for the float path, so a frame allocates nothing. One per output stage.
struct Work {
    float v[kMaxChannels];      // the gamma/brightness/limiter value of each channel, R, G, B order
    uint8_t out[kMaxChannels];  // the rounded (or dithered) bytes
    uint8_t mark[kMaxChannels]; // within_budget's flags
};

// wled_output._within_budget: `out` (the rounded frame of the float frame `v`, n = 3 x pixels channels) with the channels
// that rounded up lowered a level each, the largest rounding first (ties by lower index), until the estimated current is
// within max_ma; changes nothing when it already fits. mark is n bytes of scratch. When `dither` is given the lowered
// channels are carried into its residual (locked, after Dither::relock has lowered their pixels' channels together).
void within_budget(uint8_t* out, const float* v, int n, float max_ma, float ma_per_led, float idle_ma_per_led,
                   Dither* dither, uint8_t* mark);

// The production finish. rgb: n_virtual x 3 floats (0..1, the Core::render output). Linearly resampled to n_leds pixels
// (np.linspace(0, 1, n) on both ends), gamma-corrected through the float table, scaled by brightness (< 1), limited as
// wled_output.limit_float does, quantised (through `dither` if given), and held within max_ma. With no dither and
// brightness >= 1 the value is rounded to a byte right after the gamma and limited as wled_output.limit does (bytes,
// floor of the scale), exactly the Python fast path. Writes n_leds x 3 bytes in G, R, B wire order. dt = seconds since the
// last call (the draw period). n_leds <= kMaxLeds; nothing is written beyond that.
void finish(const float* rgb, int n_virtual, int n_leds, const float* gamma_table, float brightness, Dither* dither,
            Limiter& limiter, float dt, Work& work, uint8_t* grb);

// The first port, kept for callers that hold a uint8 LUT (Core::init / Buffers::gamma_lut): gamma through the byte LUT
// (linear between its entries, at 255 v), then limited as wled_output.limit does; no brightness, no dither. Within one
// level of the Python on all but ~1e-5 of channel bytes; the float-table overload above is the one to move to.
void finish(const float* rgb, int n_virtual, int n_leds, const uint8_t* gamma_lut, Limiter& limiter, float dt,
            uint8_t* grb);

}  // namespace prph::output
