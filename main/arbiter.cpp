#include "arbiter.h"

#include <atomic>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "jsonw.h"

namespace lt::arbiter {

namespace {
const char* TAG = "arbiter";

std::atomic<uint8_t> g_mode{static_cast<uint8_t>(Mode::IdleDark)};
std::atomic<bool> g_idle_show{false};
std::atomic<int64_t> g_last_nonblack_us{0};
std::atomic<uint32_t> g_to_pc{0}, g_to_idle{0}, g_to_show{0}, g_to_dark{0};
SemaphoreHandle_t g_lock = nullptr;
EventGroupHandle_t g_events = nullptr;
void (*g_dark_hook)() = nullptr;

// Callers hold g_lock.
void set_mode(Mode m) {
    const Mode old = static_cast<Mode>(g_mode.exchange(static_cast<uint8_t>(m)));
    if (old == m) return;
    if (m == Mode::IdleShow) {
        xEventGroupSetBits(g_events, kShowBit);
        g_to_show.fetch_add(1, std::memory_order_relaxed);
    } else {
        xEventGroupClearBits(g_events, kShowBit);
    }
    if (m == Mode::Pc) g_to_pc.fetch_add(1, std::memory_order_relaxed);
    if (m == Mode::IdleDark) g_to_dark.fetch_add(1, std::memory_order_relaxed);
    ESP_LOGI(TAG, "mode %s -> %s", mode_name(old), mode_name(m));
}

Mode idle_target() { return g_idle_show.load() ? Mode::IdleShow : Mode::IdleDark; }

// Callers hold g_lock; the hook runs after it is released.
bool enter_idle() {
    const Mode t = idle_target();
    set_mode(t);
    return t == Mode::IdleDark;
}

void call_dark_hook() {
    if (g_dark_hook != nullptr) g_dark_hook();
}
}  // namespace

void init(bool idle_show) {
    g_lock = xSemaphoreCreateMutex();
    g_events = xEventGroupCreate();
    g_idle_show = idle_show;
    xSemaphoreTake(g_lock, portMAX_DELAY);
    set_mode(idle_target());  // a power cut keeps the choice: the show starts as soon as its tasks run
    xSemaphoreGive(g_lock);
    ESP_LOGI(TAG, "idle_show=%d, mode %s", idle_show ? 1 : 0, mode_name(mode()));
}

Mode mode() { return static_cast<Mode>(g_mode.load(std::memory_order_acquire)); }

const char* mode_name(Mode m) {
    switch (m) {
        case Mode::Pc: return "PC";
        case Mode::IdleDark: return "IDLE_DARK";
        case Mode::IdleShow: return "IDLE_SHOW";
    }
    return "?";
}

bool allows(Source s) {
    const Mode m = mode();
    return s == Source::Show ? m == Mode::IdleShow : m != Mode::IdleShow;
}

bool idle_show() { return g_idle_show.load(); }

void note_frame(bool nonblack, int64_t now_us) {
    if (!nonblack) return;
    g_last_nonblack_us.store(now_us, std::memory_order_relaxed);
    if (mode() == Mode::Pc) return;  // the common path at 200 fps: no lock
    xSemaphoreTake(g_lock, portMAX_DELAY);
    set_mode(Mode::Pc);  // before this frame is published, so ddp_led shows it in the same step
    xSemaphoreGive(g_lock);
}

void tick(int64_t now_us) {
    if (mode() != Mode::Pc) return;
    if (now_us - g_last_nonblack_us.load(std::memory_order_relaxed) <= kPcHoldUs) return;
    bool dark = false;
    xSemaphoreTake(g_lock, portMAX_DELAY);
    // Re-check under the lock: a frame may have landed.
    if (mode() == Mode::Pc && now_us - g_last_nonblack_us.load(std::memory_order_relaxed) > kPcHoldUs) {
        g_to_idle.fetch_add(1, std::memory_order_relaxed);
        dark = enter_idle();
    }
    xSemaphoreGive(g_lock);
    if (dark) call_dark_hook();
}

void set_idle_show(bool on) {
    bool dark = false;
    xSemaphoreTake(g_lock, portMAX_DELAY);
    g_idle_show = on;
    if (mode() != Mode::Pc) dark = enter_idle();
    xSemaphoreGive(g_lock);
    if (dark) call_dark_hook();
}

void set_dark_hook(void (*fn)()) { g_dark_hook = fn; }

bool wait_show(uint32_t timeout_ms) {
    return (xEventGroupWaitBits(g_events, kShowBit, pdFALSE, pdFALSE, pdMS_TO_TICKS(timeout_ms)) & kShowBit) != 0;
}

int64_t last_nonblack_us() { return g_last_nonblack_us.load(std::memory_order_relaxed); }

void status_json(JsonW& j) {
    j.kv("mode", mode_name(mode()));
    j.kv("idle_show", g_idle_show.load());
    const int64_t nb = g_last_nonblack_us.load(std::memory_order_relaxed);
    if (nb == 0) {
        j.kv("last_nonblack_ms_ago", -1);
    } else {
        j.kv("last_nonblack_ms_ago", static_cast<long long>((esp_timer_get_time() - nb) / 1000));
    }
    j.obj("transitions");
    j.kv("to_pc", static_cast<unsigned long>(g_to_pc.load()));
    j.kv("pc_expired", static_cast<unsigned long>(g_to_idle.load()));
    j.kv("to_show", static_cast<unsigned long>(g_to_show.load()));
    j.kv("to_dark", static_cast<unsigned long>(g_to_dark.load()));
    j.end_obj();
}

}  // namespace lt::arbiter
