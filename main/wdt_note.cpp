#include "wdt_note.h"

#include <cstdint>
#include <cstring>

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "jsonw.h"
#include "ota.h"

namespace lt::wdt_note {

namespace {
const char* TAG = "wdt_note";
constexpr uint32_t kMagic = 0x57445431;  // "WDT1"

struct Note {
    uint32_t magic;
    uint32_t uptime_ms;
    uint32_t ota_received;
    uint8_t ota_busy;
    char cpu[2][16];   // the task running on each core when the watchdog fired
    char text[160];    // "IDLE0 (CPU 0), hy_analyse (CPU 0)": the watched tasks that missed their reset
    uint16_t len;
};

RTC_NOINIT_ATTR Note g_rtc;  // survives the panic reset (not a power cut)
Note g_seen{};               // this boot's copy
bool g_have = false;

void copy_name(char* dst, size_t cap, const char* src) {
    size_t i = 0;
    for (; src != nullptr && src[i] != '\0' && i + 1 < cap; ++i) dst[i] = src[i];
    dst[i] = '\0';
}

// The IDF's report, one piece at a time: the caption, then "\n - ", name, " (CPU n)" per task. Keep the names and CPUs.
void collect(void*, const char* msg) {
    if (std::strncmp(msg, "Task watchdog", 13) == 0) return;  // the caption
    if (std::strcmp(msg, "\n - ") == 0) msg = g_rtc.len ? ", " : "";
    for (size_t i = 0; msg[i] != '\0' && g_rtc.len + 1u < sizeof g_rtc.text; ++i) g_rtc.text[g_rtc.len++] = msg[i];
    g_rtc.text[g_rtc.len] = '\0';
}
}  // namespace

void take_at_boot() {
    const bool after_wdt = esp_reset_reason() == ESP_RST_TASK_WDT;
    if (after_wdt && g_rtc.magic == kMagic && g_rtc.len < sizeof g_rtc.text) {
        g_seen = g_rtc;
        g_seen.text[sizeof g_seen.text - 1] = '\0';
        g_seen.cpu[0][sizeof g_seen.cpu[0] - 1] = '\0';
        g_seen.cpu[1][sizeof g_seen.cpu[1] - 1] = '\0';
        g_have = true;
        ESP_LOGW(TAG, "the last reset was the task watchdog at %lu ms: missed: %s; running: CPU0 %s, CPU1 %s; ota busy %d, %lu B",
                 static_cast<unsigned long>(g_seen.uptime_ms), g_seen.text, g_seen.cpu[0], g_seen.cpu[1], g_seen.ota_busy,
                 static_cast<unsigned long>(g_seen.ota_received));
    } else if (after_wdt) {
        ESP_LOGW(TAG, "the last reset was the task watchdog, with no record");
    }
    g_rtc.magic = 0;
}

void status_json(JsonW& j) {
    if (!g_have) {
        j.null("last_wdt");
        return;
    }
    j.obj("last_wdt");
    j.kv("uptime_ms", static_cast<unsigned long>(g_seen.uptime_ms));
    j.kv("missed", g_seen.text);
    j.kv("cpu0", g_seen.cpu[0]);
    j.kv("cpu1", g_seen.cpu[1]);
    j.kv("ota_busy", g_seen.ota_busy != 0);
    j.kv("ota_received", static_cast<unsigned long>(g_seen.ota_received));
    j.end_obj();
}

}  // namespace lt::wdt_note

// Called by the IDF from the task watchdog's ISR, after its own report and before the panic.
extern "C" void esp_task_wdt_isr_user_handler(void) {
    using namespace lt::wdt_note;
    g_rtc.magic = 0;
    g_rtc.len = 0;
    g_rtc.text[0] = '\0';
    esp_task_wdt_print_triggered_tasks(collect, nullptr, nullptr);
    for (int c = 0; c < 2; ++c) copy_name(g_rtc.cpu[c], sizeof g_rtc.cpu[c], pcTaskGetName(xTaskGetCurrentTaskHandleForCore(c)));
    g_rtc.uptime_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
    g_rtc.ota_busy = lt::ota::busy() ? 1 : 0;
    g_rtc.ota_received = lt::ota::received();
    g_rtc.magic = kMagic;
}
