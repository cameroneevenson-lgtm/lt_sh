#include "fft_check.h"

#include "sdkconfig.h"

#if CONFIG_PRPH_FFT_ESPDSP

#include <cmath>
#include <cstdint>
#include <cstring>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "fft_backend.h"
#include "jsonw.h"
#include "prph/fft.h"

namespace lt::fft_check {

namespace {
const char* TAG = "fft_check";
constexpr float kTolerance = 1e-5f;  // of the largest |bin|
constexpr int kReps = 20;            // transforms per timing (the mean is reported)

struct Result {
    int n = 0;
    uint32_t us_backend = 0, us_reference = 0;  // per transform
    float max_diff = 0.0f, max_bin = 0.0f;
    bool ok = false;
};
Result g_r[3];
bool g_ran = false, g_all_ok = false;

// A fixed signal: two tones off the bin grid, an impulse, and a small LCG noise floor.
void signal(float* x, int n) {
    uint32_t seed = 0x2545F491u ^ static_cast<uint32_t>(n);
    for (int i = 0; i < n; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(n);
        seed = seed * 1664525u + 1013904223u;
        const float noise = (static_cast<float>(seed >> 8) / 16777216.0f - 0.5f) * 0.2f;
        x[i] = std::sin(6.2831853f * 37.3f * t) + 0.5f * std::sin(6.2831853f * 201.7f * t + 1.0f) + noise;
    }
    x[5] += 1.0f;
}

template <int N>
Result check(float* in, float* work, float* out_a, float* out_b) {
    const prph::RealFft<N> fft;
    Result r;
    r.n = N;
    signal(in, N);
    // The backend, timed over kReps (the first run warms the cache), then the reference the same way.
    fft.forward(in, work, out_a);
    int64_t t0 = esp_timer_get_time();
    for (int k = 0; k < kReps; ++k) fft.forward(in, work, out_a);
    r.us_backend = static_cast<uint32_t>((esp_timer_get_time() - t0) / kReps);
    fft.forward_reference(in, work, out_b);
    t0 = esp_timer_get_time();
    for (int k = 0; k < kReps; ++k) fft.forward_reference(in, work, out_b);
    r.us_reference = static_cast<uint32_t>((esp_timer_get_time() - t0) / kReps);
    for (int k = 0; k < prph::RealFft<N>::kBins; ++k) {
        const float dr = out_a[2 * k] - out_b[2 * k], di = out_a[2 * k + 1] - out_b[2 * k + 1];
        const float d = std::sqrt(dr * dr + di * di);
        const float m = std::sqrt(out_b[2 * k] * out_b[2 * k] + out_b[2 * k + 1] * out_b[2 * k + 1]);
        if (d > r.max_diff) r.max_diff = d;
        if (m > r.max_bin) r.max_bin = m;
    }
    r.ok = std::isfinite(r.max_diff) && r.max_bin > 0.0f && r.max_diff <= kTolerance * r.max_bin;
    return r;
}
}  // namespace

bool run() {
    if (!fft_backend::init()) {
        ESP_LOGE(TAG, "the esp-dsp twiddle table could not be built");
        return false;
    }
    constexpr int kMaxN = 2048;
    constexpr size_t kFloats = 4u * (kMaxN + 2);  // in, work, out a, out b (the outputs are N + 2 floats)
    float* mem = static_cast<float*>(heap_caps_malloc(kFloats * sizeof(float), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (mem == nullptr) {
        ESP_LOGE(TAG, "no %u B of scratch for the check", static_cast<unsigned>(kFloats * sizeof(float)));
        return false;
    }
    float* in = mem;
    float* work = in + kMaxN + 2;
    float* out_a = work + kMaxN + 2;
    float* out_b = out_a + kMaxN + 2;
    g_r[0] = check<512>(in, work, out_a, out_b);
    g_r[1] = check<1024>(in, work, out_a, out_b);
    g_r[2] = check<2048>(in, work, out_a, out_b);
    heap_caps_free(mem);
    g_ran = true;
    g_all_ok = g_r[0].ok && g_r[1].ok && g_r[2].ok;
    for (const Result& r : g_r) {
        ESP_LOG_LEVEL(r.ok ? ESP_LOG_INFO : ESP_LOG_ERROR, TAG,
                      "N=%d: esp-dsp %lu us, butterfly %lu us; max |diff| %.3g of max |bin| %.3g (%.2e; tolerance %.0e) %s",
                      r.n, static_cast<unsigned long>(r.us_backend), static_cast<unsigned long>(r.us_reference),
                      static_cast<double>(r.max_diff), static_cast<double>(r.max_bin),
                      static_cast<double>(r.max_bin > 0.0f ? r.max_diff / r.max_bin : 0.0f), static_cast<double>(kTolerance),
                      r.ok ? "ok" : "FAILED");
    }
    return g_all_ok;
}

void status_json(JsonW& j) {
    j.obj("fft_check");
    j.kv("backend", "esp-dsp 1.8.2 dsps_fft2r_fc32_ae32");
    j.kv("ran", g_ran);
    j.kv("ok", g_all_ok);
    j.kvf("tolerance", kTolerance, 7);
    j.arr("sizes");
    for (const Result& r : g_r) {
        j.obj();
        j.kv("n", r.n);
        j.kv("us_backend", static_cast<unsigned long>(r.us_backend));
        j.kv("us_reference", static_cast<unsigned long>(r.us_reference));
        j.kvf("max_diff", r.max_diff, 7);
        j.kvf("max_bin", r.max_bin, 3);
        j.kvf("rel", r.max_bin > 0.0f ? r.max_diff / r.max_bin : 0.0f, 9);
        j.kv("ok", r.ok);
        j.end_obj();
    }
    j.end_arr();
    j.end_obj();
}

}  // namespace lt::fft_check

#else

#include "jsonw.h"

namespace lt::fft_check {
bool run() { return true; }
void status_json(JsonW&) {}
}  // namespace lt::fft_check

#endif  // CONFIG_PRPH_FFT_ESPDSP
