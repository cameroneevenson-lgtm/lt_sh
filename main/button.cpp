#include "button.h"

#include <atomic>

#include "arbiter.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "jsonw.h"
#include "sdkconfig.h"
#include "settings.h"

namespace lt::button {

namespace {
const char* TAG = "button";

constexpr UBaseType_t kPriority = tskIDLE_PRIORITY + 1;
constexpr uint32_t kStack = 3072;
constexpr int kPollMs = 10;
constexpr int kDebounceMs = 50;
constexpr int64_t kLongUs = 600'000;

TaskHandle_t g_task = nullptr;
std::atomic<uint32_t> g_presses{0}, g_long_presses{0}, g_injected{0}, g_nvs_errors{0};
std::atomic<bool> g_down{false};

void apply(bool on) {
    arbiter::set_idle_show(on);
    if (!settings_save_idle_show(on)) g_nvs_errors.fetch_add(1, std::memory_order_relaxed);
    ESP_LOGI(TAG, "idle_show -> %d", on ? 1 : 0);
}

void press() { apply(!arbiter::idle_show()); }

void task(void*) {
    const int pin = pins().button;
    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << pin;
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&io);
    bool stable = gpio_get_level(static_cast<gpio_num_t>(pin)) == 0;  // true = pressed
    int agree = 0;                                                    // polls the raw level has differed from `stable`
    int64_t t_down = 0;
    ESP_LOGI(TAG, "button on GPIO %d (active low, pull-up), poll %d ms, debounce %d ms", pin, kPollMs, kDebounceMs);
    for (;;) {
        uint32_t cmd = 0;
        if (xTaskNotifyWait(0, 0xFFFFFFFFu, &cmd, pdMS_TO_TICKS(kPollMs)) == pdTRUE) {
            const Cmd c = static_cast<Cmd>(cmd - 1);
            g_injected.fetch_add(1, std::memory_order_relaxed);
            apply(c == Cmd::Flip ? !arbiter::idle_show() : c == Cmd::On);
        }
        const bool raw = gpio_get_level(static_cast<gpio_num_t>(pin)) == 0;
        if (raw == stable) {
            agree = 0;
            continue;
        }
        if (++agree < kDebounceMs / kPollMs) continue;
        stable = raw;
        agree = 0;
        g_down = stable;
        const int64_t now = esp_timer_get_time();
        if (stable) {
            t_down = now;
        } else if (now - t_down < kLongUs) {
            g_presses.fetch_add(1, std::memory_order_relaxed);
            press();
        } else {
            g_long_presses.fetch_add(1, std::memory_order_relaxed);
            ESP_LOGI(TAG, "long press (%lld ms): reserved, nothing done", static_cast<long long>((now - t_down) / 1000));
        }
    }
}
}  // namespace

bool start() {
    return xTaskCreatePinnedToCore(task, "button", kStack, nullptr, kPriority, &g_task, 0) == pdPASS;
}

void inject(Cmd c) {
    if (g_task != nullptr) xTaskNotify(g_task, static_cast<uint32_t>(c) + 1, eSetValueWithOverwrite);
}

unsigned long presses() { return g_presses.load(); }

void status_json(JsonW& j) {
    j.obj("button");
    j.kv("gpio", pins().button);
    j.kv("down", g_down.load());
    j.kv("presses", static_cast<unsigned long>(g_presses.load()));
    j.kv("long_presses", static_cast<unsigned long>(g_long_presses.load()));
    j.kv("injected", static_cast<unsigned long>(g_injected.load()));
    j.kv("nvs_errors", static_cast<unsigned long>(g_nvs_errors.load()));
    j.end_obj();
}

}  // namespace lt::button
