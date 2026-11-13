#include "button.h"

#include <atomic>
#include <cmath>

#include "arbiter.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hybrid_show.h"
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

#if CONFIG_PRPH_HOME
// The home unit's cycle (Cameron 2026-11-13): off -> five mic gains, each press more sensitive, -> off. Level 0 is off;
// levels 1..5 are the calibrated gain (settings gain) times these dB. Dark at power-up (level 0); not saved.
constexpr float kLevelDb[5] = {-12.0f, -6.0f, 0.0f, 6.0f, 12.0f};
std::atomic<int> g_level{0};

void set_level(int level) {
    g_level = level;
    if (level > 0) {
        const float gain = settings().gain * std::pow(10.0f, kLevelDb[level - 1] / 20.0f);
        hybrid_show::request_gain(gain);  // before the show starts, so its first hop has it
        ESP_LOGI(TAG, "level %d: gain %.2f (%+.0f dB)", level, static_cast<double>(gain),
                 static_cast<double>(kLevelDb[level - 1]));
    } else {
        ESP_LOGI(TAG, "level 0: off");
    }
    if ((level > 0) != arbiter::idle_show()) apply(level > 0);
}

void press() { set_level((g_level.load() + 1) % 6); }
#else
void press() { apply(!arbiter::idle_show()); }
#endif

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
#if CONFIG_PRPH_HOME
            if (c == Cmd::Flip) {
                press();
            } else {
                set_level(c == Cmd::On ? 3 : 0);  // on = the calibrated gain
            }
#else
            apply(c == Cmd::Flip ? !arbiter::idle_show() : c == Cmd::On);
#endif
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
#if CONFIG_PRPH_HOME
    const int level = g_level.load();
    j.kv("level", level);
    if (level > 0) j.kvf("level_db", kLevelDb[level - 1], 0);
#endif
    j.end_obj();
}

}  // namespace lt::button
