#include "leds.h"

#include <atomic>

#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "jsonw.h"
#include "sdkconfig.h"
#include "settings.h"

namespace lt::leds {

namespace {
const char* TAG = "leds";

constexpr uint32_t kResolutionHz = 10'000'000;  // 0.1 us ticks
// WS2812x timing (NeoPixelBus, what WLED drives these outputs with: 0 = 0.40 us high + 0.85 low, 1 = 0.80 + 0.45),
// on the 0.1 us tick: 0 = 0.4 + 0.8, 1 = 0.8 + 0.4, all inside the WS2812B's +-0.15 us; 1.2 us a bit, 28.8 us an
// LED, 4.15 ms for 144. The >= 280 us reset of newer WS2812B parts is the line idling low between frames
// (>= 5 ms apart), so the encoder sends no reset symbol.
constexpr uint16_t kT0H = 4, kT0L = 8, kT1H = 8, kT1L = 4;
// 128 symbols (two of the ESP32's 64-symbol RMT blocks) per channel: half as many refill interrupts as 64,
// more margin against the Ethernet and I2S interrupts.
constexpr size_t kMemSymbols = 128;

rmt_channel_handle_t g_chan[2] = {nullptr, nullptr};
rmt_encoder_handle_t g_enc[2] = {nullptr, nullptr};
int g_n[2] = {0, 0};     // the logical strip: LEDs 0..n0-1, then n1
int g_tx_n[2] = {0, 0};  // LEDs each output sends (home: output 2 repeats output 1)
bool g_ok = false;
std::atomic<bool> g_ready{false};
SemaphoreHandle_t g_tx_lock = nullptr;  // the strip: held across a transmit and its wait
std::atomic<uint32_t> g_suppressed{0};  // frames from a source that was not the current owner
std::atomic<uint32_t> g_frames{0};
std::atomic<uint32_t> g_errors{0};
std::atomic<uint32_t> g_last_us{0};  // wall time of the last show(), both outputs
std::atomic<uint32_t> g_max_us{0};

bool make_channel(int i, int gpio) {
    rmt_tx_channel_config_t cfg = {};
    cfg.gpio_num = static_cast<gpio_num_t>(gpio);
    cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    cfg.resolution_hz = kResolutionHz;
    cfg.mem_block_symbols = kMemSymbols;
    cfg.trans_queue_depth = 1;
    esp_err_t err = rmt_new_tx_channel(&cfg, &g_chan[i]);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "output %d (GPIO %d): rmt_new_tx_channel: %s", i + 1, gpio, esp_err_to_name(err));
        return false;
    }
    rmt_bytes_encoder_config_t enc = {};
    enc.bit0.level0 = 1;
    enc.bit0.duration0 = kT0H;
    enc.bit0.level1 = 0;
    enc.bit0.duration1 = kT0L;
    enc.bit1.level0 = 1;
    enc.bit1.duration0 = kT1H;
    enc.bit1.level1 = 0;
    enc.bit1.duration1 = kT1L;
    enc.flags.msb_first = 1;  // G7..G0 R7..R0 B7..B0
    err = rmt_new_bytes_encoder(&enc, &g_enc[i]);
    if (err == ESP_OK) err = rmt_enable(g_chan[i]);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "output %d: encoder/enable: %s", i + 1, esp_err_to_name(err));
        return false;
    }
    return true;
}
}  // namespace

bool init() {
    if (g_tx_lock == nullptr) g_tx_lock = xSemaphoreCreateMutex();
    const Pins& p = pins();
    const Settings& s = settings();
    g_ok = true;
    for (int i = 0; i < 2; ++i) {
        g_n[i] = s.n_leds[i];
        g_tx_n[i] = g_n[i];
    }
#if CONFIG_PRPH_HOME
    g_tx_n[1] = g_n[0];  // the home unit's one strip: output 2 carries the same LEDs as output 1 (settings n_leds 180 + 0)
#endif
    for (int i = 0; i < 2; ++i)
        if (g_tx_n[i] > 0 && !make_channel(i, p.led[i])) g_ok = false;
    if (p.relay >= 0) {  // the board switches the strip's power through this pin, as WLED's relay does: on for good
        gpio_config_t io = {};
        io.pin_bit_mask = 1ULL << p.relay;
        io.mode = GPIO_MODE_OUTPUT;
        if (gpio_config(&io) != ESP_OK || gpio_set_level(static_cast<gpio_num_t>(p.relay), 1) != ESP_OK) g_ok = false;
        ESP_LOGI(TAG, "LED power relay on GPIO %d: on", p.relay);
    }
    g_ready = true;
    ESP_LOGI(TAG, "outputs: GPIO %d x %d LEDs, GPIO %d x %d LEDs (one strip of %d)%s", p.led[0], g_tx_n[0], p.led[1],
             g_tx_n[1], g_n[0] + g_n[1], g_ok ? "" : " -- INIT FAILED");
    return g_ok;
}

namespace {
int64_t g_tx_t0 = 0;

bool transmit(const uint8_t* grb) {
    g_tx_t0 = esp_timer_get_time();
    rmt_transmit_config_t tx = {};
    tx.loop_count = 0;
    tx.flags.eot_level = 0;
    bool ok = true;
    const uint8_t* part[2] = {grb, g_n[1] > 0 ? grb + 3 * g_n[0] : grb};  // no second strip: output 2 repeats output 1
    for (int i = 0; i < 2; ++i) {
        if (g_chan[i] == nullptr || g_tx_n[i] == 0) continue;
        if (rmt_transmit(g_chan[i], g_enc[i], part[i], static_cast<size_t>(3 * g_tx_n[i]), &tx) != ESP_OK) ok = false;
    }
    return ok;
}

bool wait_done(bool ok) {
    for (int i = 0; i < 2; ++i) {
        if (g_chan[i] == nullptr || g_tx_n[i] == 0) continue;
        if (rmt_tx_wait_all_done(g_chan[i], 50) != ESP_OK) ok = false;
    }
    const uint32_t us = static_cast<uint32_t>(esp_timer_get_time() - g_tx_t0);
    g_last_us = us;
    if (us > g_max_us) g_max_us = us;
    ++g_frames;
    if (!ok) ++g_errors;
    return ok;
}

bool g_tx_ok = true;  // begin_as's transmit result, read by end_tx (the mutex holder)
}  // namespace

bool show(const uint8_t* grb) { return wait_done(transmit(grb)); }

bool ready() { return g_ready.load(); }

bool show_as(arbiter::Source source, const uint8_t* grb) {
    xSemaphoreTake(g_tx_lock, portMAX_DELAY);
    bool ok = false;
    if (arbiter::allows(source)) {
        ok = show(grb);
    } else {
        g_suppressed.fetch_add(1, std::memory_order_relaxed);
    }
    xSemaphoreGive(g_tx_lock);
    return ok;
}

bool begin_as(arbiter::Source source, const uint8_t* grb) {
    xSemaphoreTake(g_tx_lock, portMAX_DELAY);
    if (!arbiter::allows(source)) {
        g_suppressed.fetch_add(1, std::memory_order_relaxed);
        xSemaphoreGive(g_tx_lock);
        return false;
    }
    g_tx_ok = transmit(grb);
    return true;
}

bool end_tx() {
    const bool ok = wait_done(g_tx_ok);
    xSemaphoreGive(g_tx_lock);
    return ok;
}

void status_json(JsonW& j) {
    const Pins& p = pins();
    j.obj("leds");
    j.kv("ok", g_ok);
    j.arr("outputs");
    for (int i = 0; i < 2; ++i) {
        j.obj();
        j.kv("gpio", p.led[i]);
        j.kv("n", g_tx_n[i]);
        j.end_obj();
    }
    j.end_arr();
    j.kv("frames", static_cast<unsigned long>(g_frames.load()));
    j.kv("errors", static_cast<unsigned long>(g_errors.load()));
    j.kv("refresh_us_last", static_cast<unsigned long>(g_last_us.load()));
    j.kv("refresh_us_max", static_cast<unsigned long>(g_max_us.load()));
    j.kv("suppressed", static_cast<unsigned long>(g_suppressed.load()));
    j.end_obj();
}

}  // namespace lt::leds
