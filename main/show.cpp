#include "show.h"

#include "sdkconfig.h"

// The standalone show (the spike/nospike builds). The ddp and hybrid builds never call it: compiled out there, so
// its Core and Buffers take no RAM.
#if !CONFIG_PRPH_DDP

#include <atomic>
#include <cmath>
#include <cstring>
#include <new>

#include "bench.h"
#include "capture.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "heapmark.h"
#include "jsonw.h"
#include "leds.h"
#include "mic.h"
#include "ota.h"
#include "prph/buffers.h"
#include "prph/core.h"
#include "settings.h"

namespace lt::show {

namespace {
const char* TAG = "show";

constexpr int kAnalyseCore = 0;
constexpr int kDrawCore = 1;
constexpr uint32_t kAnalyseStack = 12288;  // Core::init runs here (TimbreMeter::init alone has a ~5.4 KB frame)
constexpr uint32_t kDrawStack = 6144;
constexpr UBaseType_t kPriority = 5;
constexpr float kSweepS = 2.0f;
constexpr int kMaxHop = 882;  // 441 samples at 50 Hz, 882 at 25

// Core in .bss as raw storage, constructed in start(); Buffers one heap allocation (Core::init builds it in place):
// the static DRAM segment cannot hold both (as hybrid_show.cpp).
alignas(prph::Core) uint8_t g_core_mem[sizeof(prph::Core)];
prph::Core* g_core = nullptr;
prph::Buffers* g_buf = nullptr;
SemaphoreHandle_t g_lock = nullptr;  // push and render
prph::Features g_last;               // the latest analysis, for /status (the HTTP task reads it unlocked: display only)
std::atomic<bool> g_drawing{false};
std::atomic<bool> g_sweep_done{false};
int64_t g_t0_us = 0;  // the show's clock origin

// Per-task timing: last, max since boot, mean over the last ~1 s.
struct Timing {
    std::atomic<uint32_t> last{0}, max{0}, mean{0};
    std::atomic<uint32_t> count{0};
    uint64_t acc = 0;
    uint32_t n = 0;
    void add(uint32_t us, uint32_t per_window) {
        last.store(us, std::memory_order_relaxed);
        if (us > max.load(std::memory_order_relaxed)) max.store(us, std::memory_order_relaxed);
        acc += us;
        if (++n >= per_window) {
            mean.store(static_cast<uint32_t>(acc / n), std::memory_order_relaxed);
            acc = 0;
            n = 0;
        }
        count.fetch_add(1, std::memory_order_relaxed);
    }
    void json(JsonW& j, const char* key) const {
        j.obj(key);
        j.kv("last", static_cast<unsigned long>(last.load()));
        j.kv("mean", static_cast<unsigned long>(mean.load()));
        j.kv("max", static_cast<unsigned long>(max.load()));
        j.kv("frames", static_cast<unsigned long>(count.load()));
        j.end_obj();
    }
};
Timing g_t_analyse, g_t_draw;
std::atomic<uint32_t> g_draw_late{0};

// ---- analysis task (core 0) ------------------------------------------------------------------------------
int16_t g_raw[kMaxHop];
float g_samples[kMaxHop];
prph::Features g_out;

void draw_task(void*);

void analyse_task(void*) {
    // Core::init on this task, not the 4 KB main task; then the draw task.
    if (!g_core->init(core_config(), *g_buf)) {
        ESP_LOGE(TAG, "Core::init refused the config: no show");
        vTaskDelete(nullptr);
        return;
    }
    g_t0_us = esp_timer_get_time();  // Core::init ran restart(): show time 0
    xTaskCreatePinnedToCore(draw_task, "prph_draw", kDrawStack, nullptr, kPriority, nullptr, kDrawCore);
#if PRPH_SPIKE
    bench::run();
    heap_mark("after bench");
#endif
    const bool mic_ok = mic::start();
    heap_mark("mic");
    const int hz = g_core->config().analysis_hz;
    const size_t hop = static_cast<size_t>(g_core->hop());
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    ESP_LOGI(TAG, "analysis: %d Hz, hop %u samples, core %d%s", hz, static_cast<unsigned>(hop), xPortGetCoreID(),
             mic_ok ? "" : " (mic error: silence)");
    TickType_t wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000 / hz);
    for (;;) {
        size_t got = 0;
        if (mic_ok) {
            got = mic::read(g_raw, hop, 200);  // the I2S read is the pacing
            if (got < hop) mic::note_short_read();
        } else {
            vTaskDelayUntil(&wake, period);  // no mic: keep the analysis clock running on silence
        }
        for (size_t i = got; i < hop; ++i) g_raw[i] = 0;
        capture::feed(g_raw, mic_ok ? got : 0);

        const int64_t t0 = esp_timer_get_time();
        for (size_t i = 0; i < hop; ++i) g_samples[i] = static_cast<float>(g_raw[i]) * (1.0f / 32768.0f);
        g_core->feed(g_samples, hop);
        g_core->analyse(g_out);
        xSemaphoreTake(g_lock, portMAX_DELAY);
        g_core->push(g_out);
        xSemaphoreGive(g_lock);
        g_last = g_out;
        g_t_analyse.add(static_cast<uint32_t>(esp_timer_get_time() - t0), static_cast<uint32_t>(hz));
        esp_task_wdt_reset();
    }
}

// ---- draw task (core 1) ----------------------------------------------------------------------------------
// A dot with a short tail runs once along the whole strip (both outputs): proves the wiring and the order.
void startup_sweep(int n_leds) {
    uint8_t* grb = g_buf->grb;
    const int64_t t0 = esp_timer_get_time();
    for (;;) {
        const float f = static_cast<float>(esp_timer_get_time() - t0) * 1e-6f / kSweepS;
        if (f >= 1.0f) break;
        const int head = static_cast<int>(f * static_cast<float>(n_leds));
        std::memset(grb, 0, static_cast<size_t>(3 * n_leds));
        for (int k = 0; k < 6; ++k) {
            const int i = head - k;
            if (i < 0 || i >= n_leds) continue;
            const uint8_t v = static_cast<uint8_t>(96 >> k);
            const bool first = i < settings().n_leds[0];  // output 1 warm white, output 2 cool white
            grb[3 * i] = v;                                // G
            grb[3 * i + 1] = first ? v : v / 3;            // R
            grb[3 * i + 2] = first ? v / 3 : v;            // B
        }
        leds::show(grb);
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    std::memset(grb, 0, static_cast<size_t>(3 * n_leds));
    leds::show(grb);
}

#if PRPH_SPIKE
// G1b test pattern on the virtual strip: a slow rainbow at low level, and a white level bar from LED 0 that
// follows the mic (-70 dBFS = empty, -10 dBFS = a quarter of the strip).
void hsv(float h, float s, float v, float* rgb) {
    h -= std::floor(h);
    const float x = h * 6.0f;
    const int i = static_cast<int>(x);
    const float f = x - static_cast<float>(i);
    const float p = v * (1.0f - s), q = v * (1.0f - s * f), t = v * (1.0f - s * (1.0f - f));
    const float c[6][3] = {{v, t, p}, {q, v, p}, {p, v, t}, {p, q, v}, {t, p, v}, {v, p, q}};
    rgb[0] = c[i % 6][0];
    rgb[1] = c[i % 6][1];
    rgb[2] = c[i % 6][2];
}

// Written over the show's bytes (wire order G R B), at a low level.
void test_pattern(float t, int n_leds, uint8_t* grb) {
    float rgb[3];
    for (int i = 0; i < n_leds; ++i) {
        hsv(static_cast<float>(i) / static_cast<float>(n_leds) + 0.05f * t, 1.0f, 0.35f, rgb);
        grb[3 * i] = static_cast<uint8_t>(rgb[1] * 32.0f);
        grb[3 * i + 1] = static_cast<uint8_t>(rgb[0] * 32.0f);
        grb[3 * i + 2] = static_cast<uint8_t>(rgb[2] * 32.0f);
    }
    float level = (mic::block_dbfs() + 70.0f) / 60.0f;
    level = level < 0.0f ? 0.0f : (level > 1.0f ? 1.0f : level);
    const int bar = static_cast<int>(level * static_cast<float>(n_leds) * 0.25f);
    for (int i = 0; i < bar; ++i) grb[3 * i] = grb[3 * i + 1] = grb[3 * i + 2] = 48;
}
#endif

void draw_task(void*) {
    const int n_leds = n_leds_total();
    leds::init();  // here, so the RMT interrupts are on this core
    heap_mark("leds");
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    startup_sweep(n_leds);
    g_sweep_done = true;

    const int fps = g_core->config().draw_fps;
    const TickType_t period = pdMS_TO_TICKS(1000) / static_cast<TickType_t>(fps);
    int64_t k = 0;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        if (xTaskDelayUntil(&wake, period) == pdFALSE) ++g_draw_late;
        const int64_t t0 = esp_timer_get_time();
        // Draw slot k at show time k / fps, kept on the wall clock (a late slot is skipped, not drawn late).
        const int64_t due = (t0 - g_t0_us) * fps / 1000000;
        k = due > k ? due : k + 1;
        xSemaphoreTake(g_lock, portMAX_DELAY);
        g_core->render(g_core->draw_time(k), g_buf->grb);
        xSemaphoreGive(g_lock);
#if PRPH_SPIKE
        test_pattern(static_cast<float>(g_core->draw_time(k)), n_leds, g_buf->grb);
#endif
        g_t_draw.add(static_cast<uint32_t>(esp_timer_get_time() - t0), static_cast<uint32_t>(fps));
        leds::show(g_buf->grb);
        if (!g_drawing.exchange(true)) {
            ESP_LOGI(TAG, "drawing: %d virtual px -> %d LEDs at %d fps, core %d", g_core->config().n_virtual, n_leds, fps,
                     xPortGetCoreID());
        }
        ota::mark_valid_once();  // the first drawn frame (the HTTP server is already up: app_main order)
        esp_task_wdt_reset();
    }
}
}  // namespace

bool start() {
    g_core = ::new (static_cast<void*>(g_core_mem)) prph::Core();
    g_buf = static_cast<prph::Buffers*>(heap_caps_malloc(sizeof(prph::Buffers), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (g_buf == nullptr) {
        ESP_LOGE(TAG, "Buffers (%u B) could not be allocated: no show", static_cast<unsigned>(sizeof(prph::Buffers)));
        return false;
    }
    g_lock = xSemaphoreCreateMutex();
    heap_mark("buffers");
    ESP_LOGI(TAG, "Core %u B in .bss, Buffers %u B on the heap", static_cast<unsigned>(sizeof(prph::Core)),
             static_cast<unsigned>(sizeof(prph::Buffers)));
    xTaskCreatePinnedToCore(analyse_task, "prph_analyse", kAnalyseStack, nullptr, kPriority, nullptr, kAnalyseCore);
    return true;
}

bool drawing() { return g_drawing; }

void status_json(JsonW& j) {
    const prph::Features& f = g_last;
    j.obj("show");
    j.kv("drawing", g_drawing.load());
    j.kv("sweep_done", g_sweep_done.load());
    j.kvf("bpm", f.bpm, 2);
    j.kvf("mood", f.mood, 3);
    j.kvf("t", f.t, 2);
    j.kv("buffers_bytes", static_cast<unsigned long>(sizeof(prph::Buffers)));
    g_t_analyse.json(j, "us_analyse");
    g_t_draw.json(j, "us_draw");
    j.kv("draw_late", static_cast<unsigned long>(g_draw_late.load()));
    j.end_obj();
}

}  // namespace lt::show

#endif  // !CONFIG_PRPH_DDP
