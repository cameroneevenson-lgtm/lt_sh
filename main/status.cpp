#include "status.h"

#include <cstdio>
#include <cstring>

#include "arbiter.h"
#include "bench.h"
#include "button.h"
#include "capture.h"
#include "ddp.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "heapmark.h"
#include "hybrid_show.h"
#include "jsonw.h"
#include "leds.h"
#include "mic.h"
#include "net.h"
#include "ota.h"
#include "prph_mic_curve.h"
#include "prph_vendor.h"
#include "render_check.h"
#include "sdkconfig.h"
#include "settings.h"
#include "show.h"
#include "wdt_note.h"

namespace lt::status {

namespace {
const char* reset_reason() {
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON: return "poweron";
        case ESP_RST_EXT: return "external";
        case ESP_RST_SW: return "software";
        case ESP_RST_PANIC: return "panic";
        case ESP_RST_INT_WDT: return "int_wdt";
        case ESP_RST_TASK_WDT: return "task_wdt";
        case ESP_RST_WDT: return "wdt";
        case ESP_RST_DEEPSLEEP: return "deepsleep";
        case ESP_RST_BROWNOUT: return "brownout";
        case ESP_RST_SDIO: return "sdio";
        default: return "unknown";
    }
}

// CRC-32 over the curve, the floor and the gain exactly as compiled in: what /status reports as the curve hash.
uint32_t curve_crc() {
    uint32_t c = esp_rom_crc32_le(0, reinterpret_cast<const uint8_t*>(prph::MIC_CURVE_BANDS), sizeof prph::MIC_CURVE_BANDS);
    c = esp_rom_crc32_le(c, reinterpret_cast<const uint8_t*>(prph::MIC_FLOOR_DB), sizeof prph::MIC_FLOOR_DB);
    const float g = prph::MIC_GAIN;
    return esp_rom_crc32_le(c, reinterpret_cast<const uint8_t*>(&g), sizeof g);
}

constexpr uint32_t kInternal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
}  // namespace

namespace {
// The document is streamed through this one staging buffer (JsonW's sink), so /status and the console line need no heap.
// Both callers share it under a mutex; httpd is one task, the console line comes from app_main.
constexpr size_t kStageBytes = 1024;
char g_stage[kStageBytes];
StaticSemaphore_t g_stage_mutex_buf;
SemaphoreHandle_t g_stage_mutex = xSemaphoreCreateMutexStatic(&g_stage_mutex_buf);  // static init: before any task runs

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
// Every task's run time since boot (esp_timer microseconds, 64-bit) with its core and priority, and the counter itself
// (`now_us`): a core's idle share over an interval is the IDLEn delta over the now_us delta. Read under the stage mutex.
constexpr UBaseType_t kMaxTasks = 24;
TaskStatus_t g_tasks[kMaxTasks];

void tasks_json(JsonW& j) {
    configRUN_TIME_COUNTER_TYPE total = 0;
    const UBaseType_t n = uxTaskGetSystemState(g_tasks, kMaxTasks, &total);
    j.obj("tasks");
    j.kv("now_us", static_cast<unsigned long long>(total));
    j.kv("count", static_cast<unsigned>(uxTaskGetNumberOfTasks()));
    j.arr("list");
    for (UBaseType_t i = 0; i < n; ++i) {
        j.obj();
        j.kv("name", g_tasks[i].pcTaskName);
        const BaseType_t core = xTaskGetCoreID(g_tasks[i].xHandle);
        j.kv("core", static_cast<int>(core == tskNO_AFFINITY ? -1 : core));
        j.kv("prio", static_cast<unsigned>(g_tasks[i].uxCurrentPriority));
        j.kv("run_us", static_cast<unsigned long long>(g_tasks[i].ulRunTimeCounter));
        j.kv("stack_free", static_cast<unsigned long>(g_tasks[i].usStackHighWaterMark));  // bytes never used since boot
        j.end_obj();
    }
    j.end_arr();
    j.end_obj();
}
#endif

void build(JsonW& j) {
    const esp_app_desc_t* d = esp_app_get_description();
    j.obj();
    j.obj("fw");
    j.kv("name", d->project_name);
    j.kv("version", d->version);
    j.kv("idf", d->idf_ver);
    j.kv("built", d->date);
    j.kv("time", d->time);
    j.kv("prph_core", PRPH_CORE_COMMIT);
#if PRPH_SPIKE
    j.kv("spike", true);
#else
    j.kv("spike", false);
#endif
#if CONFIG_PRPH_DDP
    j.kv("ddp", true);
#else
    j.kv("ddp", false);
#endif
#if CONFIG_PRPH_HYBRID
    j.kv("hybrid", true);
#else
    j.kv("hybrid", false);
#endif
#if CONFIG_PRPH_HOME
    j.kv("home", true);
#else
    j.kv("home", false);
#endif
    j.kv("reset_reason", reset_reason());
    wdt_note::status_json(j);  // last_wdt: what the task watchdog reported, if it caused this boot
    j.end_obj();
    j.kv("uptime_s", static_cast<unsigned long>(esp_timer_get_time() / 1000000));

    j.obj("heap");
    j.kv("free", static_cast<unsigned long>(heap_caps_get_free_size(kInternal)));
    j.kv("min_free", static_cast<unsigned long>(heap_caps_get_minimum_free_size(kInternal)));
    j.kv("largest", static_cast<unsigned long>(heap_caps_get_largest_free_block(kInternal)));
    const HeapMark* marks = nullptr;
    const int nm = heap_marks(&marks);
    j.arr("stages");
    for (int i = 0; i < nm; ++i) {
        j.obj();
        j.kv("stage", marks[i].stage);
        j.kv("free", static_cast<unsigned long>(marks[i].free));
        j.kv("largest", static_cast<unsigned long>(marks[i].largest));
        j.end_obj();
    }
    j.end_arr();
    j.end_obj();

    net::status_json(j);
#if CONFIG_PRPH_DDP
    ddp::status_json(j);
#if CONFIG_PRPH_HYBRID
    j.obj("hybrid");
    arbiter::status_json(j);  // mode, idle_show, last_nonblack_ms_ago, transitions
    j.kv("presses", button::presses());
    button::status_json(j);
    hybrid_show::status_json(j);  // show: fps, us_analysis, us_draw, the silence gate, stack marks
    j.end_obj();
#endif
#else
    show::status_json(j);
#endif
    mic::status_json(j);

    char crc[12];
    snprintf(crc, sizeof crc, "0x%08lx", static_cast<unsigned long>(curve_crc()));
    j.obj("curve");
    j.kv("version", prph::MIC_CURVE_VERSION);
    j.kv("bands", prph::MIC_BANDS);
    j.kv("measured", prph::MIC_MEASURED);
    j.kv("capture_sha256", prph::MIC_CAPTURE_SHA256);
    j.kv("crc32", crc);
    j.kvf("gain", prph::MIC_GAIN, 6);
    j.end_obj();

    leds::status_json(j);
    capture::status_json(j);
    ota::status_json(j);
    settings_json(j);
    bench::status_json(j);
    render_check::status_json(j);
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    tasks_json(j);
#endif
    j.end_obj();

}
}  // namespace

bool stream(bool (*sink)(void* ctx, const char* data, size_t n), void* ctx) {
    xSemaphoreTake(g_stage_mutex, portMAX_DELAY);
    JsonW j(g_stage, kStageBytes, sink, ctx);
    build(j);
    const bool ok = j.flush();
    xSemaphoreGive(g_stage_mutex);
    return ok;
}

void visit_tasks(void (*visit)(void* ctx, void* handle, const char* name, int core), void* ctx) {
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    xSemaphoreTake(g_stage_mutex, portMAX_DELAY);
    const UBaseType_t n = uxTaskGetSystemState(g_tasks, kMaxTasks, nullptr);
    for (UBaseType_t i = 0; i < n; ++i) {
        const BaseType_t core = xTaskGetCoreID(g_tasks[i].xHandle);
        visit(ctx, g_tasks[i].xHandle, g_tasks[i].pcTaskName, core == tskNO_AFFINITY ? -1 : static_cast<int>(core));
    }
    xSemaphoreGive(g_stage_mutex);
#else
    (void)visit;
    (void)ctx;
#endif
}

void log_line() {
    // The same document /status serves, one line, so a console log alone carries the numbers.
    fputs("status ", stdout);
    stream([](void*, const char* data, size_t n) { return fwrite(data, 1, n, stdout) == n; }, nullptr);
    putchar(0x0a);
}

}  // namespace lt::status
