#include "prph/output.h"

#include <cmath>
#include <cstring>

#include "prph/buffers.h"

namespace prph::output {

namespace {

// wled_output.to_bytes(v, gamma) through the byte table (the legacy overload): the LUT is linear-interpolated at 255 v,
// not indexed by the rounded value. Indexing by round(255 v) moved 11 % of channel bytes by one LSB and 0.4 % by two
// against the Python (tools/unit_vectors/output_interp.py, measured); the interpolated table stays within one LSB of it.
uint8_t gamma_byte(const uint8_t* lut, float v) {
    if (!(v > 0.0f)) return 0;
    if (v >= 1.0f) return 255;
    const float x = v * 255.0f;
    const int i = static_cast<int>(x);  // 0..254 here
    const float y = static_cast<float>(lut[i]) + (static_cast<float>(lut[i + 1]) - static_cast<float>(lut[i])) * (x - static_cast<float>(i));
    return static_cast<uint8_t>(y + 0.5f);
}

static_assert(kMaxLeds == prph::kMaxLeds, "output::kMaxLeds is Buffers' kMaxLeds");

// The local double copies of wled_output.DITHER_PHI / DITHER_PHI_CHANNEL: the header's are float32, whose 1.6e-8 error is
// 5e-6 of a phase by pixel 287. Held equal to the header's by the casts below.
constexpr double kPhi = 0.6180339887498949;
constexpr double kPhiChannel = 0.7548776662466927;
static_assert(static_cast<float>(kPhi) == wled_output::DITHER_PHI, "DITHER_PHI drifted from the generated header");
static_assert(static_cast<float>(kPhiChannel) == wled_output::DITHER_PHI_CHANNEL, "DITHER_PHI_CHANNEL drifted");
static_assert(Dither::kLockStep == 2654435769u && Dither::kLockPixel == 3242174889u, "the locked dither's steps (wled_output)");

// The gamma curve, float, at v in 0..1: the table linear-interpolated at kGammaSteps v (unrounded, 0..255 units).
float gamma_float(const float* table, float v) {
    if (!(v > 0.0f)) return 0.0f;
    if (v >= 1.0f) return 255.0f;
    const float x = v * static_cast<float>(kGammaSteps);
    const int i = static_cast<int>(x);  // 0..kGammaSteps - 1 (kGammaSteps if v * steps rounds up to it: an entry follows)
    return table[i] + (table[i + 1] - table[i]) * (x - static_cast<float>(i));
}

// floorf / ceilf without libm (software on the ESP32, hundreds of cycles): the same value for |x| < 2^23, which holds for
// every use here (0..256.5 units). Only the sign of a zero result can differ (floorf(-0) is -0, this is +0); every caller
// casts the result to a byte or clamps it where -0 and +0 give the same byte, and Dither::apply's v <= 0 branch overrides
// the one place a signed zero could reach the residual. test_dither / test_output_interp hold it exact.
inline float fast_floor(float x) {
    const float t = static_cast<float>(static_cast<int>(x));
    return t > x ? t - 1.0f : t;
}
inline float fast_ceil(float x) {
    const float t = static_cast<float>(static_cast<int>(x));
    return t < x ? t + 1.0f : t;
}

// The virtual strip's value on LED `i` of `n_leds`: np.linspace(0, 1, n) on both ends, linear. Not called when
// n_virtual == n_leds (see copy_or_resample).
void resample_pixel(const float* rgb, int n_virtual, int n_leds, int i, float* c) {
    const float pos = (n_leds > 1) ? static_cast<float>(i) * static_cast<float>(n_virtual - 1) /
                                         static_cast<float>(n_leds - 1)
                                   : 0.0f;
    int i0 = static_cast<int>(pos);
    if (i0 > n_virtual - 1) i0 = n_virtual - 1;
    const int i1 = (i0 + 1 < n_virtual) ? i0 + 1 : i0;
    const float fr = pos - static_cast<float>(i0);
    for (int ch = 0; ch < 3; ++ch) c[ch] = rgb[3 * i0 + ch] * (1.0f - fr) + rgb[3 * i1 + ch] * fr;
}

// resample_pixel, with the one-to-one strip (the desk unit renders 288 onto 288) as a copy: there pos = i * (n - 1) /
// (n - 1) is i exactly (small integers, one correctly rounded divide) and fr = 0, so the blend is rgb[i] * 1 + rgb[i + 1]
// * 0 = rgb[i] for every finite neighbour (only the sign of a zero may differ, which gamma reads as 0 either way); Core's
// final clip never passes a NaN or an infinity, the one case where the copy would differ.
inline void copy_or_resample(const float* rgb, int n_virtual, int n_leds, int i, float* c) {
    if (n_virtual == n_leds) {
        c[0] = rgb[3 * i];
        c[1] = rgb[3 * i + 1];
        c[2] = rgb[3 * i + 2];
    } else {
        resample_pixel(rgb, n_virtual, n_leds, i, c);
    }
}

// wled_output._limiter_scale: the scale this frame gets, given the sum of its channel values (0..255 units). The scale
// this frame needs applies at once; the applied scale climbs back toward 1 with recover_s, and never exceeds this frame's
// own requirement.
float limiter_step(Limiter& limiter, float total, int n_leds, float dt) {
    const float idle = static_cast<float>(n_leds) * limiter.idle_ma_per_led;
    const float est = idle + (limiter.ma_per_led / 3.0f / 255.0f) * total;
    float target = 1.0f;
    if (est > limiter.max_ma && est > idle) {
        target = (limiter.max_ma - idle) / (est - idle);
        if (target < 0.0f) target = 0.0f;
    }
    float applied;
    if (target < limiter.scale) {
        applied = target;
    } else {
        const float step = (dt > 0.0f ? dt : 0.0f) / limiter.recover_s;
        applied = limiter.scale + (target - limiter.scale) * (1.0f - std::exp(-step));
        if (applied > target) applied = target;
    }
    limiter.scale = applied;
    return applied;
}

float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

constexpr int kBuckets = 64;  // within_budget's coarse ordering of the roundings: 1/32 of a level apiece
int bucket_of(float up) {
    const int b = static_cast<int>(up * 32.0f);
    return b >= kBuckets ? kBuckets - 1 : b;
}

}  // namespace

void make_gamma_lut(float gamma, uint8_t* lut) {
    for (int i = 0; i < 256; ++i) {
        const float x = static_cast<float>(i) / 255.0f;
        lut[i] = static_cast<uint8_t>(std::pow(x, gamma) * 255.0f + 0.5f);
    }
}

void make_gamma_table(float gamma, float* table) {
    // double: the table is built once, and it is what the interpolation is held to
    for (int i = 0; i < kGammaTableSize; ++i) {
        const double x = static_cast<double>(i) / static_cast<double>(kGammaSteps);
        table[i] = static_cast<float>(std::pow(x, static_cast<double>(gamma)) * 255.0);
    }
}

// -- Dither --------------------------------------------------------------------------------------------------------

void Dither::reset() {
    channels = 0;
    phase = 0;
    for (float& r : residual) r = 0.0f;
}

void Dither::apply(const float* v_in, int n, uint8_t* out) {
    if (n <= 0 || n > kMaxChannels) return;
    if (lock) {
        apply_locked(v_in, n, out);
        return;
    }
    if (channels != n) {
        // _phase_pattern: a fixed, blue-noise-like start residual in [-0.5, 0.5) per pixel and channel
        for (int k = 0; k < n; ++k) {
            const double index = static_cast<double>(k / 3) * kPhi + static_cast<double>(k % 3) * kPhiChannel;
            residual[k] = static_cast<float>(index - std::floor(index) - 0.5);
        }
        channels = n;
    }
    for (int k = 0; k < n; ++k) {
        const float v = clampf(v_in[k], 0.0f, 255.0f);
        const float total = v + residual[k];
        float o = clampf(fast_floor(total + 0.5f), 0.0f, 255.0f);
        const bool low = v < wled_output::DITHER_LOW;
        // a dim pixel may only alternate between the two levels either side of its value, never strobe wider
        if (low) o = clampf(o, fast_floor(v), fast_ceil(v));
        const float lim = low ? wled_output::DITHER_LOW_RESIDUAL : wled_output::DITHER_RESIDUAL;
        float r = clampf(total - o, -lim, lim);
        // steady black and steady white never flicker: nothing to dither, so nothing carried
        if (v <= 0.0f) {
            o = 0.0f;
            r = 0.0f;
        } else if (v >= 255.0f) {
            o = 255.0f;
            r = 0.0f;
        }
        out[k] = static_cast<uint8_t>(o);
        residual[k] = r;
    }
}

// The locked dither (wled_output.Dither._apply_locked / relock): one threshold per pixel and frame in 32-bit fixed point,
// integer arithmetic, so the decisions are the Python's bit for bit wherever the float values agree. Nothing is carried
// but the phase.
void Dither::apply_locked(const float* v_in, int n, uint8_t* out) {
    if (channels != n) {  // a new strip: the phase from the start
        phase = 0;
        channels = n;
    }
    constexpr float floor_ = wled_output::DITHER_LOCK_FLOOR;
    for (int p = 0; p + 2 < n; p += 3) {
        float v[3];
        for (int c = 0; c < 3; ++c) v[c] = clampf(v_in[p + c], 0.0f, 255.0f);
        const bool rounded = v[0] < floor_ && v[1] < floor_ && v[2] < floor_;
        const uint32_t theta = static_cast<uint32_t>(p / 3) * kLockPixel + phase;  // mod 2^32
        for (int c = 0; c < 3; ++c) {
            const float base = fast_floor(v[c]);
            out[p + c] = static_cast<uint8_t>(rounded ? fast_floor(v[c] + 0.5f)
                                                      : base + (lock_frac(v[c], base) > theta ? 1.0f : 0.0f));
        }
    }
    phase += kLockStep;
}

void Dither::lowered(const uint8_t* mark, const float* v, int n) {
    if (lock || channels != n) return;  // locked: relock carried it
    for (int k = 0; k < n; ++k) {
        if (!(mark[k] & 1u)) continue;
        const float lim =
            v[k] < wled_output::DITHER_LOW ? wled_output::DITHER_LOW_RESIDUAL : wled_output::DITHER_RESIDUAL;
        residual[k] = clampf(residual[k] + 1.0f, -lim, lim);
    }
}

void Dither::relock(uint8_t* out, uint8_t* mark, const float* v, int n) const {
    if (!lock || channels != n) return;
    constexpr float floor_ = wled_output::DITHER_LOCK_FLOOR;
    const uint32_t made = phase - kLockStep;  // the frame apply() just made
    for (int p = 0; p + 2 < n; p += 3) {
        float vc[3], base[3];
        uint32_t frac[3];
        bool hit = false;
        uint32_t raised = 0;  // the largest fraction lowered
        for (int c = 0; c < 3; ++c) {
            vc[c] = clampf(v[p + c], 0.0f, 255.0f);
            base[c] = fast_floor(vc[c]);
            frac[c] = lock_frac(vc[c], base[c]);
            if (mark[p + c] & 1u) {
                if (!hit || frac[c] > raised) raised = frac[c];
                hit = true;
            }
        }
        if (!hit) continue;
        const bool rounded = vc[0] < floor_ && vc[1] < floor_ && vc[2] < floor_;
        uint32_t theta = raised;
        if (!rounded) {
            const uint32_t was = static_cast<uint32_t>(p / 3) * kLockPixel + made;
            if (was > theta) theta = was;
        }
        for (int c = 0; c < 3; ++c) {
            if (frac[c] <= theta && static_cast<float>(out[p + c]) > base[c]) {  // the cap: base + (frac > theta)
                out[p + c] = static_cast<uint8_t>(base[c]);
                mark[p + c] |= 1u;
            }
        }
    }
}

// -- _within_budget ------------------------------------------------------------------------------------------------

void within_budget(uint8_t* out, const float* v, int n, float max_ma, float ma_per_led, float idle_ma_per_led,
                   Dither* dither, uint8_t* mark) {
    if (n <= 0) return;
    const double per_level = static_cast<double>(ma_per_led) / 3.0 / 255.0;
    const double allowed_d = std::floor(
        (static_cast<double>(max_ma) - static_cast<double>(n / 3) * static_cast<double>(idle_ma_per_led)) / per_level +
        1e-9);
    long sum = 0;
    for (int k = 0; k < n; ++k) sum += out[k];
    if (allowed_d > 1e9) return;
    long excess = sum - (allowed_d < -1e9 ? -1000000000L : static_cast<long>(allowed_d));
    if (excess <= 0) return;

    std::memset(mark, 0, static_cast<size_t>(n));  // bit 0: lowered at least once; bit 1: taken in this round
    while (excess > 0) {
        // Python takes, each round, the `excess` largest roundings (up = out - v > 0), ties by index, in one batch. A
        // 64-bucket histogram finds the bucket the cut falls in; only that bucket is ordered exactly.
        int hist[kBuckets] = {};
        long cand = 0;
        for (int k = 0; k < n; ++k) {
            const float up = static_cast<float>(out[k]) - v[k];
            if (up > 0.0f) {
                ++hist[bucket_of(up)];
                ++cand;
            }
        }
        if (cand == 0) break;
        const long take = excess < cand ? excess : cand;
        long above = 0;
        int cut = 0;
        for (int b = kBuckets - 1; b >= 0; --b) {
            if (above + hist[b] >= take) {
                cut = b;
                break;
            }
            above += hist[b];
        }
        long need = take - above;  // from the cut bucket
        for (int k = 0; k < n; ++k) {
            const float up = static_cast<float>(out[k]) - v[k];
            if (up > 0.0f && bucket_of(up) > cut) mark[k] |= 2u;
        }
        for (; need > 0; --need) {
            int best = -1;
            float best_up = 0.0f;
            for (int k = 0; k < n; ++k) {
                if (mark[k] & 2u) continue;
                const float up = static_cast<float>(out[k]) - v[k];
                if (up > 0.0f && bucket_of(up) == cut && (best < 0 || up > best_up)) {
                    best = k;
                    best_up = up;
                }
            }
            if (best < 0) break;
            mark[best] |= 2u;
        }
        for (int k = 0; k < n; ++k) {
            if (mark[k] & 2u) {
                --out[k];
                mark[k] = static_cast<uint8_t>((mark[k] & ~2u) | 1u);
            }
        }
        excess -= take;
    }
    if (dither != nullptr) {
        dither->relock(out, mark, v, n);  // locked: a pixel's channels go down together, and it owes the level
        dither->lowered(mark, v, n);      // unlocked: the residual carries it
    }
}

// -- finish --------------------------------------------------------------------------------------------------------

void finish(const float* rgb, int n_virtual, int n_leds, const float* gamma_table, float brightness, Dither* dither,
            Limiter& limiter, float dt, Work& work, uint8_t* grb) {
    if (n_virtual <= 0 || n_leds <= 0 || n_leds > kMaxLeds) return;
    const int n = 3 * n_leds;
    const bool bytes_path = dither == nullptr && brightness >= 1.0f;  // wled_output.finish's fast path
    const float bright = brightness > 0.0f ? brightness : 0.0f;

    float total = 0.0f;
    float c[3];
    for (int i = 0; i < n_leds; ++i) {
        copy_or_resample(rgb, n_virtual, n_leds, i, c);
        for (int ch = 0; ch < 3; ++ch) {
            const float g = gamma_float(gamma_table, c[ch]);
            float s;
            if (bytes_path) {
                s = fast_floor(g + 0.5f);  // to_bytes: (v ** gamma * 255 + 0.5) truncated
            } else {
                s = brightness < 1.0f ? g * bright : g;
            }
            work.v[3 * i + ch] = s;
            total += s;
        }
    }
    const float applied = limiter_step(limiter, total, n_leds, dt);

    if (bytes_path) {
        // limit(): floor(byte * scale) when the scale bites
        for (int k = 0; k < n; ++k) {
            work.out[k] = applied < 1.0f ? static_cast<uint8_t>(fast_floor(work.v[k] * applied))
                                         : static_cast<uint8_t>(work.v[k]);
        }
    } else {
        // limit_float(): the same scale, without the floor; then quantise and hold the budget
        if (applied < 1.0f)
            for (int k = 0; k < n; ++k) work.v[k] *= applied;
        for (int k = 0; k < n; ++k) work.v[k] = clampf(work.v[k], 0.0f, 255.0f);
        if (dither != nullptr) {
            dither->apply(work.v, n, work.out);
        } else {
            for (int k = 0; k < n; ++k) work.out[k] = static_cast<uint8_t>(fast_floor(work.v[k] + 0.5f));
        }
        within_budget(work.out, work.v, n, limiter.max_ma, limiter.ma_per_led, limiter.idle_ma_per_led, dither,
                      work.mark);
    }
    for (int i = 0; i < n_leds; ++i) {  // R, G, B -> G, R, B on the wire
        grb[3 * i] = work.out[3 * i + 1];
        grb[3 * i + 1] = work.out[3 * i];
        grb[3 * i + 2] = work.out[3 * i + 2];
    }
}

// -- the first port (uint8 LUT) ------------------------------------------------------------------------------------

void finish(const float* rgb, int n_virtual, int n_leds, const uint8_t* gamma_lut, Limiter& limiter, float dt,
            uint8_t* grb) {
    if (n_virtual <= 0 || n_leds <= 0) return;
    // Linear resample of the virtual strip onto the physical one (np.linspace(0, 1, n) on both ends), then gamma.
    long sum = 0;  // channel bytes over every LED: wled_output.limit's current model
    for (int i = 0; i < n_leds; ++i) {
        float c[3];
        copy_or_resample(rgb, n_virtual, n_leds, i, c);
        const uint8_t r = gamma_byte(gamma_lut, c[0]);
        const uint8_t g = gamma_byte(gamma_lut, c[1]);
        const uint8_t b = gamma_byte(gamma_lut, c[2]);
        grb[3 * i] = g;
        grb[3 * i + 1] = r;
        grb[3 * i + 2] = b;
        sum += static_cast<long>(r) + g + b;
    }

    const float applied = limiter_step(limiter, static_cast<float>(sum), n_leds, dt);
    if (applied < 1.0f) {
        const int n = 3 * n_leds;
        for (int i = 0; i < n; ++i) grb[i] = static_cast<uint8_t>(fast_floor(static_cast<float>(grb[i]) * applied));
    }
}

}  // namespace prph::output
