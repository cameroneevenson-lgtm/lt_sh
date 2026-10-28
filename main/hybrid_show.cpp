#include "hybrid_show.h"

#include <atomic>
#include <cstring>

#include "arbiter.h"
#include "capture.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "heapmark.h"
#include "jsonw.h"
#include "leds.h"
#include "mic.h"
#include "prph/buffers.h"
#include "prph/core.h"
#include "prph/interpolator.h"
#include "prph/output.h"
#include "seqlock.h"
#include "settings.h"

namespace lt::hybrid_show {

namespace {
const char* TAG = "hy_show";

constexpr int kAnalyseCore = 0;
constexpr int kDrawCore = 1;
constexpr uint32_t kAnalyseStack = 8192;
constexpr uint32_t kDrawStack = 6144;
constexpr UBaseType_t kPriority = 5;
constexpr int kMaxHop = 1024;       // 882 samples at 25 Hz, 441 at 50
constexpr uint32_t kWaitMs = 2000;  // every park wait times out well under the 5 s task watchdog

// PLACEHOLDER picture: white bar from LED 0, up to 1/8 of the strip, at this level (0..1, before the 2.2 gamma:
// 0.10 is 2/255 on the wire, barely visible). -70 dBFS = empty, -10 dBFS = full.
constexpr float kPlaceholderLevel = 0.10f;

prph::Buffers* g_buf = nullptr;
uint8_t* g_grb[2] = {nullptr, nullptr};  // [0] = g_buf->grb
prph::Core g_core;
SeqLock<prph::Features> g_features;

std::atomic<int64_t> g_t0_us{0};  // the show's clock origin: rebased each time IDLE_SHOW starts
std::atomic<uint32_t> g_runs{0};  // IDLE_SHOW starts
std::atomic<bool> g_analysing{false}, g_drawing{false};

// Per-task timing: last, mean over the last window, max since this IDLE_SHOW started.
struct Timing {
    std::atomic<uint32_t> last{0}, max{0}, mean{0}, frames{0};
    uint64_t acc = 0;
    uint32_t n = 0;
    void reset() {
        max = 0;
        acc = 0;
        n = 0;
    }
    void add(uint32_t us, uint32_t per_window) {
        last.store(us, std::memory_order_relaxed);
        if (us > max.load(std::memory_order_relaxed)) max.store(us, std::memory_order_relaxed);
        acc += us;
        if (++n >= per_window) {
            mean.store(static_cast<uint32_t>(acc / n), std::memory_order_relaxed);
            acc = 0;
            n = 0;
        }
        frames.fetch_add(1, std::memory_order_relaxed);
    }
    void json(JsonW& j, const char* key) const {
        j.obj(key);
        j.kv("last", static_cast<unsigned long>(last.load()));
        j.kv("avg", static_cast<unsigned long>(mean.load()));
        j.kv("max", static_cast<unsigned long>(max.load()));
        j.kv("frames", static_cast<unsigned long>(frames.load()));
        j.end_obj();
    }
};
Timing g_t_analyse, g_t_draw;
std::atomic<uint32_t> g_draw_late{0};
std::atomic<uint32_t> g_fps{0};  // frames put on the wire in the last full second

float now_s() { return static_cast<float>(esp_timer_get_time() - g_t0_us.load(std::memory_order_relaxed)) * 1e-6f; }

// ---- analysis task (core 0) ------------------------------------------------------------------------------
int16_t g_raw[kMaxHop];
float g_samples[kMaxHop];
prph::Features g_out;

void analyse_task(void*) {
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    const int hz = settings().analysis_hz;
    const size_t hop = mic::kSampleRate / static_cast<uint32_t>(hz);
    const float dt = static_cast<float>(hop) / static_cast<float>(mic::kSampleRate);
    const TickType_t period = pdMS_TO_TICKS(1000 / hz);
    ESP_LOGI(TAG, "analysis: %d Hz, hop %u samples, core %d (parked until IDLE_SHOW)", hz, static_cast<unsigned>(hop),
             xPortGetCoreID());
    for (;;) {
        // Parked: no mic, no CPU. The wait times out so the watchdog is fed.
        while (!arbiter::wait_show(kWaitMs)) esp_task_wdt_reset();
        const bool mic_ok = mic::start();  // this core: the I2S interrupt lands here
        g_analysing = true;
        ESP_LOGI(TAG, "IDLE_SHOW: analysis running%s", mic_ok ? "" : " (mic error: silence)");
        g_t_analyse.reset();
        TickType_t wake = xTaskGetTickCount();
        while (arbiter::mode() == arbiter::Mode::IdleShow) {
            size_t got = 0;
            if (mic_ok) {
                got = mic::read(g_raw, hop, 200);  // the I2S read is the pacing
                if (got < hop) mic::note_short_read();
            } else {
                vTaskDelayUntil(&wake, period);
            }
            for (size_t i = got; i < hop; ++i) g_raw[i] = 0;
            capture::feed(g_raw, mic_ok ? got : 0);

            const int64_t t0 = esp_timer_get_time();
            for (size_t i = 0; i < hop; ++i) g_samples[i] = static_cast<float>(g_raw[i]) * (1.0f / 32768.0f);
            g_core.feed(g_samples, hop);
            g_core.analyse(dt, g_out);
            g_features.publish(g_out);
            g_t_analyse.add(static_cast<uint32_t>(esp_timer_get_time() - t0), static_cast<uint32_t>(hz));
            esp_task_wdt_reset();
        }
        mic::stop();
        g_analysing = false;
        ESP_LOGI(TAG, "left IDLE_SHOW: analysis parked, mic stopped");
    }
}

// ---- draw task (core 1) ----------------------------------------------------------------------------------
prph::Features g_latest, g_draw;
prph::Interpolator g_interp;
prph::output::Limiter g_lim;
uint32_t g_seen = 0;
float g_t_prev = 0.0f;

// PLACEHOLDER: stands in for the real show's picture until prph_core's render is ported. A white bar from LED 0
// that follows the mic block level, at the minimum visible level; everything else black.
void placeholder_overlay(int n_virtual, float* rgb) {
    float level = (mic::block_dbfs() + 70.0f) / 60.0f;
    level = level < 0.0f ? 0.0f : (level > 1.0f ? 1.0f : level);
    const int bar = static_cast<int>(level * static_cast<float>(n_virtual) * 0.125f);
    std::memset(rgb, 0, sizeof(float) * 3 * static_cast<size_t>(n_virtual));
    for (int i = 0; i < bar; ++i) rgb[3 * i] = rgb[3 * i + 1] = rgb[3 * i + 2] = kPlaceholderLevel;
}

// Renders the frame for show time t into grb.
void render_frame(float t, int n_virtual, int n_leds, uint8_t* grb) {
    const Settings& s = settings();
    const uint32_t seq = g_features.read(g_latest);
    if (seq != g_seen) {
        g_seen = seq;
        g_interp.push(t, g_latest);
    }
    g_interp.at(t, g_draw);
    g_core.render(g_draw, n_virtual, s.mirror, g_buf->rgb);
    placeholder_overlay(n_virtual, g_buf->rgb);
    prph::output::finish(g_buf->rgb, n_virtual, n_leds, g_buf->gamma_lut, g_lim, t - g_t_prev, grb);
    g_t_prev = t;
}

void draw_task(void*) {
    const Settings& s = settings();
    const int n_leds = n_leds_total();
    const int n_virtual = s.n_virtual < n_leds ? s.n_virtual : n_leds;
    const uint32_t fps = static_cast<uint32_t>(s.draw_fps);
    TickType_t period = pdMS_TO_TICKS(1000) / fps;
    if (period < 1) period = 1;
    const float period_s = static_cast<float>(period) * 1e-3f;
    g_lim.max_ma = s.max_ma;
    g_lim.ma_per_led = s.ma_per_led;
    g_lim.idle_ma_per_led = s.idle_ma_per_led;
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    ESP_LOGI(TAG, "draw: %u fps (period %u ms), %d virtual px -> %d LEDs, core %d (parked until IDLE_SHOW)",
             static_cast<unsigned>(fps), static_cast<unsigned>(period), n_virtual, n_leds, xPortGetCoreID());
    for (;;) {
        // Parked until the mode is IDLE_SHOW and the strip is initialised (ddp_led does leds::init).
        while (!arbiter::wait_show(kWaitMs)) esp_task_wdt_reset();
        while (!leds::ready()) {
            esp_task_wdt_reset();
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        // Rebase the show clock on every start, against float32 drift over days.
        g_t0_us.store(esp_timer_get_time(), std::memory_order_relaxed);
        g_runs.fetch_add(1, std::memory_order_relaxed);
        g_t_draw.reset();
        g_t_prev = 0.0f;
        g_seen = 0;
        g_interp = prph::Interpolator();
        g_drawing = true;
        ESP_LOGI(TAG, "IDLE_SHOW: drawing");

        int cur = 0;
        int64_t t0 = esp_timer_get_time();
        render_frame(now_s(), n_virtual, n_leds, g_grb[cur]);  // the first frame, before anything is on the wire
        g_t_draw.add(static_cast<uint32_t>(esp_timer_get_time() - t0), fps);
        TickType_t wake = xTaskGetTickCount();
        int64_t sec_start = esp_timer_get_time();
        uint32_t sec_frames = 0;
        while (arbiter::mode() == arbiter::Mode::IdleShow) {
            const bool sent = leds::begin_as(arbiter::Source::Show, g_grb[cur]);  // strip mutex held if true
            // Render the next frame while this one is on the wire.
            t0 = esp_timer_get_time();
            render_frame(now_s() + period_s, n_virtual, n_leds, g_grb[cur ^ 1]);
            g_t_draw.add(static_cast<uint32_t>(esp_timer_get_time() - t0), fps);
            if (sent) {
                leds::end_tx();
                ++sec_frames;
            }
            cur ^= 1;
            const int64_t now = esp_timer_get_time();
            if (now - sec_start >= 1000000) {
                g_fps.store(sec_frames, std::memory_order_relaxed);
                sec_frames = 0;
                sec_start = now;
            }
            if (xTaskDelayUntil(&wake, period) == pdFALSE) g_draw_late.fetch_add(1, std::memory_order_relaxed);
            esp_task_wdt_reset();
        }
        g_drawing = false;
        g_fps.store(0, std::memory_order_relaxed);
        ESP_LOGI(TAG, "left IDLE_SHOW: draw parked");
    }
}
}  // namespace

bool start() {
    g_buf = static_cast<prph::Buffers*>(heap_caps_calloc(1, sizeof(prph::Buffers), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    uint8_t* second = static_cast<uint8_t*>(
        heap_caps_calloc(1, static_cast<size_t>(3 * prph::kMaxLeds), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (g_buf == nullptr || second == nullptr) {
        ESP_LOGE(TAG, "show buffers (%u B + grb) could not be allocated: no on-device show",
                 static_cast<unsigned>(sizeof(prph::Buffers)));
        heap_caps_free(g_buf);
        heap_caps_free(second);
        g_buf = nullptr;
        return false;
    }
    g_grb[0] = g_buf->grb;
    g_grb[1] = second;
    g_core.init(core_config(), *g_buf);
    capture::init();
    heap_mark("show");
    ESP_LOGI(TAG, "Buffers %u B in internal RAM (+ a second grb buffer)", static_cast<unsigned>(sizeof(prph::Buffers)));
    if (xTaskCreatePinnedToCore(analyse_task, "hy_analyse", kAnalyseStack, nullptr, kPriority, nullptr, kAnalyseCore) !=
            pdPASS ||
        xTaskCreatePinnedToCore(draw_task, "hy_draw", kDrawStack, nullptr, kPriority, nullptr, kDrawCore) != pdPASS) {
        ESP_LOGE(TAG, "the show tasks could not be created");
        return false;
    }
    return true;
}

void status_json(JsonW& j) {
    j.obj("show");
    j.kv("placeholder", true);  // the picture is a mic bar, not the real show: prph_core's render is a stub
    j.kv("stub_core", true);
    j.kv("started", g_buf != nullptr);
    j.kv("runs", static_cast<unsigned long>(g_runs.load()));
    j.kv("analysing", g_analysing.load());
    j.kv("drawing", g_drawing.load());
    j.kv("draw_fps_set", settings().draw_fps);
    j.kv("fps", static_cast<unsigned long>(g_fps.load()));
    g_t_analyse.json(j, "us_analysis");
    g_t_draw.json(j, "us_draw");
    j.kv("draw_late", static_cast<unsigned long>(g_draw_late.load()));
    j.kv("seqlock_retries", static_cast<unsigned long>(g_features.retries()));
    j.end_obj();
}

}  // namespace lt::hybrid_show
