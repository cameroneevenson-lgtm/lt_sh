#include "bench.h"

#include "jsonw.h"

#if PRPH_SPIKE

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <new>

#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "prph/fft.h"
#include "sdkconfig.h"

namespace lt::bench {

namespace {
const char* TAG = "bench";
constexpr int kReps = 30;
constexpr uint32_t kCpuMhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
constexpr uint32_t kInternal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

struct Result {
    const char* name;
    const char* work;
    float min_us, mean_us, max_us;
};
struct AllocResult {
    unsigned kb;
    bool ok;
    size_t free_before, largest_before, free_after, largest_after;
};

constexpr int kMaxResults = 12;
Result g_res[kMaxResults];
int g_n = 0;
AllocResult g_alloc[2];
bool g_ran = false;
int g_core = -1;
volatile float g_sink = 0.0f;  // keeps the measured work alive

uint32_t g_lcg = 12345u;
float rnd() {  // deterministic noise in [0, 1)
    g_lcg = g_lcg * 1664525u + 1013904223u;
    return static_cast<float>(g_lcg >> 8) * (1.0f / 16777216.0f);
}

template <class F>
void measure(const char* name, const char* work, F&& body) {
    uint32_t mn = UINT32_MAX, mx = 0;
    uint64_t sum = 0;
    for (int r = 0; r < kReps; ++r) {
        const uint32_t c0 = esp_cpu_get_cycle_count();
        body();
        const uint32_t c = esp_cpu_get_cycle_count() - c0;
        mn = std::min(mn, c);
        mx = std::max(mx, c);
        sum += c;
    }
    if (g_n < kMaxResults) {
        g_res[g_n++] = {name, work, static_cast<float>(mn) / kCpuMhz,
                        static_cast<float>(sum) / kReps / kCpuMhz, static_cast<float>(mx) / kCpuMhz};
    }
    ESP_LOGI(TAG, "%-22s %8.1f us min %8.1f mean %8.1f max  (%s)", name, static_cast<double>(mn) / kCpuMhz,
             static_cast<double>(sum) / kReps / kCpuMhz, static_cast<double>(mx) / kCpuMhz, work);
    vTaskDelay(1);  // let the idle task (and its watchdog) run between items
}

template <class T>
T* make_internal() {
    void* p = heap_caps_malloc(sizeof(T), kInternal);
    return p ? new (p) T() : nullptr;
}

float* floats(size_t n) { return static_cast<float*>(heap_caps_malloc(n * sizeof(float), kInternal)); }

template <int N>
void fft_bench(const char* name, const char* work) {
    using Fft = prph::RealFft<N>;
    Fft* fft = make_internal<Fft>();
    float* in = floats(N);
    float* scratch = floats(Fft::kScratchFloats);
    float* out = floats(2 * Fft::kBins);
    float* mag = floats(Fft::kBins);
    if (fft && in && scratch && out && mag) {
        for (int i = 0; i < N; ++i) in[i] = rnd() * 2.0f - 1.0f;
        measure(name, work, [&] {
            fft->forward(in, scratch, out);
            for (int k = 0; k < Fft::kBins; ++k) mag[k] = std::sqrt(out[2 * k] * out[2 * k] + out[2 * k + 1] * out[2 * k + 1]);
            g_sink = mag[N / 8];
        });
    } else {
        ESP_LOGE(TAG, "%s: no memory", name);
    }
    if (fft) fft->~Fft();
    heap_caps_free(fft);
    heap_caps_free(in);
    heap_caps_free(scratch);
    heap_caps_free(out);
    heap_caps_free(mag);
}

// Per-column median over a history of `depth` frames x `width` columns (the timbre's harmonic reference).
void median_history(const char* name, const char* work, const float* hist, int depth, int width, float* out) {
    measure(name, work, [&] {
        float col[17];
        for (int c = 0; c < width; ++c) {
            for (int d = 0; d < depth; ++d) col[d] = hist[d * width + c];
            std::nth_element(col, col + depth / 2, col + depth);
            out[c] = col[depth / 2];
        }
        g_sink = out[width / 2];
    });
}

// Sliding median, `wide` taps across `width` columns, the window clipped at the edges (the percussive reference).
void median_sliding(const char* name, const char* work, const float* row, int width, int wide, float* out) {
    measure(name, work, [&] {
        float win[17];
        const int half = wide / 2;
        for (int c = 0; c < width; ++c) {
            const int lo = std::max(0, c - half), hi = std::min(width - 1, c + half);
            int n = 0;
            for (int k = lo; k <= hi; ++k) win[n++] = row[k];
            std::nth_element(win, win + n / 2, win + n);
            out[c] = win[n / 2];
        }
        g_sink = out[width / 2];
    });
}

void alloc_probe(int slot, unsigned kb) {
    AllocResult& a = g_alloc[slot];
    a.kb = kb;
    a.free_before = heap_caps_get_free_size(kInternal);
    a.largest_before = heap_caps_get_largest_free_block(kInternal);
    void* p = heap_caps_malloc(kb * 1024u, kInternal);
    a.ok = p != nullptr;
    a.free_after = heap_caps_get_free_size(kInternal);
    a.largest_after = heap_caps_get_largest_free_block(kInternal);
    heap_caps_free(p);
    ESP_LOGI(TAG, "malloc %u KB internal: %s; free %u -> %u, largest %u -> %u", kb, a.ok ? "ok" : "FAILED",
             static_cast<unsigned>(a.free_before), static_cast<unsigned>(a.free_after),
             static_cast<unsigned>(a.largest_before), static_cast<unsigned>(a.largest_after));
}
}  // namespace

void run() {
    g_core = xPortGetCoreID();
    ESP_LOGI(TAG, "G1b benchmarks on core %d, %d reps each, %lu MHz", g_core, kReps, static_cast<unsigned long>(kCpuMhz));

    fft_bench<1024>("fft1024_mag", "RealFft<1024> + 513 sqrtf magnitudes");
    fft_bench<2048>("fft2048_mag", "RealFft<2048> + 1025 sqrtf magnitudes");

    float* a = floats(1025);
    float* b = floats(1025);
    float* hist = floats(17 * 513);
    float* pos = floats(2632);
    if (!a || !b || !hist || !pos) {
        ESP_LOGE(TAG, "no memory for the scratch arrays");
    } else {
        for (int i = 0; i < 1025; ++i) a[i] = 1e-4f + rnd();
        for (int i = 0; i < 17 * 513; ++i) hist[i] = rnd();

        measure("logf_513", "513 logf", [&] {
            for (int i = 0; i < 513; ++i) b[i] = std::log(a[i]);
            g_sink = b[100];
        });
        measure("expf_900", "900 expf", [&] {
            for (int i = 0; i < 900; ++i) b[i] = std::exp(-4.0f * a[i]);
            g_sink = b[100];
        });
        median_history("median17_hist_513", "per-bin median of a 17-frame history, 513 bins", hist, 17, 513, b);
        median_history("median17_hist_96", "per-band median of a 17-frame history, 96 bands", hist, 17, 96, b);
        median_sliding("median17_slide_513", "17-wide sliding median across 513 bins", hist, 513, 17, b);
        median_sliding("median17_slide_96", "17-wide sliding median across 96 bands", hist, 96, 17, b);

        // TempoTracker._recompute's core: every onset pair (64 onsets -> 2016) into 152 bins of 10 ms, then a
        // 6-multiple comb over the lags.
        float times[64];
        float t = 0.0f;
        for (float& v : times) {
            t += 0.08f + 0.17f * rnd();
            v = t;
        }
        measure("tempo_pairs64_comb6", "2016 onset pairs -> 152 bins + 6-multiple comb", [&] {
            float h[152] = {};
            for (int i = 0; i < 64; ++i) {
                for (int j = i + 1; j < 64; ++j) {
                    const int bin = static_cast<int>((times[j] - times[i]) * 100.0f);
                    if (bin < 152) h[bin] += 1.0f;
                }
            }
            float best = 0.0f;
            for (int lag = 1; lag < 152; ++lag) {
                float s = 0.0f;
                for (int k = 1; k <= 6 && k * lag < 152; ++k) s += h[k * lag];
                best = std::max(best, s);
            }
            g_sink = best;
        });

        // Melody's partial lookups: 329 candidates x 8 partials at fixed fractional bin positions.
        for (int i = 0; i < 2632; ++i) pos[i] = 1.0f + rnd() * 1022.0f;
        measure("interp_2632", "2632 linear interpolations at fixed positions", [&] {
            float s = 0.0f;
            for (int i = 0; i < 2632; ++i) {
                const float p = pos[i];
                const float f = std::floor(p);
                const int k = static_cast<int>(f);
                s += a[k] + (a[k + 1] - a[k]) * (p - f);
            }
            g_sink = s;
        });
    }
    heap_caps_free(a);
    heap_caps_free(b);
    heap_caps_free(hist);
    heap_caps_free(pos);

    alloc_probe(0, 75);
    alloc_probe(1, 100);
    g_ran = true;
}

void status_json(JsonW& j) {
    j.obj("bench");
    j.kv("compiled", true);
    j.kv("ran", g_ran);
    if (g_ran) {
        j.kv("core", g_core);
        j.kv("reps", kReps);
        j.obj("us");
        for (int i = 0; i < g_n; ++i) {
            j.obj(g_res[i].name);
            j.kvf("min", g_res[i].min_us, 1);
            j.kvf("mean", g_res[i].mean_us, 1);
            j.kvf("max", g_res[i].max_us, 1);
            j.end_obj();
        }
        j.end_obj();
        j.arr("alloc");
        for (const AllocResult& a : g_alloc) {
            j.obj();
            j.kv("kb", a.kb);
            j.kv("ok", a.ok);
            j.kv("free_before", static_cast<unsigned long>(a.free_before));
            j.kv("largest_before", static_cast<unsigned long>(a.largest_before));
            j.kv("free_after", static_cast<unsigned long>(a.free_after));
            j.kv("largest_after", static_cast<unsigned long>(a.largest_after));
            j.end_obj();
        }
        j.end_arr();
    }
    j.end_obj();
}

}  // namespace lt::bench

#else  // !PRPH_SPIKE

namespace lt::bench {
void run() {}
void status_json(JsonW& j) {
    j.obj("bench");
    j.kv("compiled", false);
    j.end_obj();
}
}  // namespace lt::bench

#endif
