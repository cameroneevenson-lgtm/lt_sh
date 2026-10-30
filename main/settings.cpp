#include "settings.h"

#include <cstdint>
#include <cstring>

#include "esp_log.h"
#include "jsonw.h"
#include "nvs.h"
#include "prph/buffers.h"
#include "prph_constants.h"
#include "prph_mic_curve.h"

namespace lt {

namespace {
const char* TAG = "settings";

// The reference unit's wiring (prph_strk/docs/ESP32_PORT_PLAN.md, "Target hardware", G0 2026-10-26).
constexpr Pins kPins = {
    .led = {16, 12},
    .button = 17,      // WLED cfg hw.btn: GPIO 17, type 2 (push, active low)
    .relay = 18,       // WLED cfg hw.relay {pin 18, rev false}: without it the strip has no power (2026-10-28)
    .mic_clk = 15,
    .mic_data = 32,
    .eth_mdc = 23,
    .eth_mdio = 33,
    .eth_power = 5,
    .eth_phy_addr = 1,
    .eth_clk_in = 0,
};

Settings make_defaults() {
    Settings s{};
    s.n_leds[0] = 144;  // one logical strip of 288 across the two outputs
    s.n_leds[1] = 144;
    s.mirror = false;   // bass at LED 0, treble at the last LED (the PC's [wled] mirror = false)
    s.n_virtual = 288;  // the PC renders every pixel (esp_profile's PC_PROFILE virtual=0): one picture LED 0..287
    s.max_ma = prph::wled_output::MAX_MA_DEFAULT;
    s.ma_per_led = prph::wled_output::MA_PER_LED_DEFAULT;
    s.idle_ma_per_led = prph::wled_output::IDLE_MA_PER_LED_DEFAULT;
    s.gain = prph::MIC_GAIN;
    s.melody_glow = false;
    s.colour_clock = false;
    s.analysis_hz = 50;  // the PC's rate; the thresholds are tuned at 50 (hop 441)
    s.mic_right_slot = false;
    s.idle_show = false;  // never on without a press
    s.draw_fps = 100;
    s.brightness = 0.35f;  // the PC's live look ([wled] brightness = 0.35)
    s.silence_gate = true;
    s.dither = true;  // the PC's live look
    s.dither_lock = true;  // channel-locked dither ([wled] dither_lock)
    s.beat_blend = false;
    s.sway_clock = false;
    s.spark_width = 1.0f;
    s.colour_hits = true;  // the PC's live look
    s.clear_hits = true;
    return s;
}

Settings g_settings = make_defaults();
int g_from_nvs = 0;

bool get_i32(nvs_handle_t h, const char* key, int lo, int hi, int& out) {
    int32_t v = 0;
    if (nvs_get_i32(h, key, &v) != ESP_OK) return false;
    if (v < lo || v > hi) {
        ESP_LOGW(TAG, "%s=%ld out of range [%d, %d]: default kept", key, static_cast<long>(v), lo, hi);
        return false;
    }
    out = static_cast<int>(v);
    ++g_from_nvs;
    return true;
}

bool get_bool(nvs_handle_t h, const char* key, bool& out) {
    uint8_t v = 0;
    if (nvs_get_u8(h, key, &v) != ESP_OK) return false;
    out = v != 0;
    ++g_from_nvs;
    return true;
}

// Floats are stored as their IEEE-754 bit pattern in a u32 (NVS has no float type).
bool get_float(nvs_handle_t h, const char* key, float lo, float hi, float& out) {
    uint32_t bits = 0;
    if (nvs_get_u32(h, key, &bits) != ESP_OK) return false;
    float v;
    std::memcpy(&v, &bits, sizeof v);
    if (!(v >= lo && v <= hi)) {
        ESP_LOGW(TAG, "%s out of range: default kept", key);
        return false;
    }
    out = v;
    ++g_from_nvs;
    return true;
}
}  // namespace

const Pins& pins() { return kPins; }
const Settings& settings() { return g_settings; }
int settings_from_nvs() { return g_from_nvs; }

void settings_load() {
    Settings s = make_defaults();
    g_from_nvs = 0;
    nvs_handle_t h;
    if (nvs_open("lt_sh", NVS_READONLY, &h) == ESP_OK) {
        get_i32(h, "n_leds0", 0, prph::kMaxLeds, s.n_leds[0]);
        get_i32(h, "n_leds1", 0, prph::kMaxLeds, s.n_leds[1]);
        get_bool(h, "mirror", s.mirror);
        get_i32(h, "n_virtual", 1, prph::kMaxVirtual, s.n_virtual);
        get_float(h, "max_ma", 0.0f, 100000.0f, s.max_ma);
        get_float(h, "ma_led", 0.0f, 1000.0f, s.ma_per_led);
        get_float(h, "idle_ma", 0.0f, 100.0f, s.idle_ma_per_led);
        get_float(h, "gain", 0.0f, 1000.0f, s.gain);
        get_bool(h, "mel_glow", s.melody_glow);
        get_bool(h, "col_clock", s.colour_clock);
        get_i32(h, "an_hz", 25, 50, s.analysis_hz);
        get_bool(h, "mic_right", s.mic_right_slot);
        get_bool(h, "idle_show", s.idle_show);
        get_i32(h, "draw_fps", 10, 200, s.draw_fps);
        get_float(h, "bright", 0.0f, 1.0f, s.brightness);
        get_bool(h, "gate", s.silence_gate);
        get_bool(h, "dither", s.dither);
        get_bool(h, "dlock", s.dither_lock);
        get_bool(h, "blend", s.beat_blend);
        get_bool(h, "sway", s.sway_clock);
        get_float(h, "swidth", 0.2f, 2.0f, s.spark_width);
        get_bool(h, "chits", s.colour_hits);
        get_bool(h, "clhits", s.clear_hits);
        nvs_close(h);
    }  // no namespace yet = all defaults
    if (s.analysis_hz != 25 && s.analysis_hz != 50) s.analysis_hz = 50;
    if (s.draw_fps % s.analysis_hz != 0) {  // prph::Core draws a whole number of frames per analysis
        ESP_LOGW(TAG, "draw_fps %d is not a multiple of %d Hz: 100 kept", s.draw_fps, s.analysis_hz);
        s.draw_fps = 100;
    }
    if (s.n_leds[0] + s.n_leds[1] > prph::kMaxLeds) {
        ESP_LOGW(TAG, "n_leds %d + %d > %d: defaults kept", s.n_leds[0], s.n_leds[1], prph::kMaxLeds);
        s.n_leds[0] = 144;
        s.n_leds[1] = 144;
    }
    g_settings = s;
    ESP_LOGI(TAG, "%d setting(s) from NVS; LEDs %d + %d, virtual %d, %d Hz analysis, max %.0f mA", g_from_nvs,
             s.n_leds[0], s.n_leds[1], s.n_virtual, s.analysis_hz, static_cast<double>(s.max_ma));
}

bool settings_save_idle_show(bool on) {
    g_settings.idle_show = on;
    nvs_handle_t h;
    esp_err_t err = nvs_open("lt_sh", NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_u8(h, "idle_show", on ? 1 : 0);
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    if (err != ESP_OK) ESP_LOGE(TAG, "idle_show=%d not saved to NVS: %s", on ? 1 : 0, esp_err_to_name(err));
    return err == ESP_OK;
}

bool settings_valid_draw_fps(int fps) { return fps >= 10 && fps <= 200 && fps % g_settings.analysis_hz == 0; }

bool settings_valid_brightness(float b) { return b >= 0.0f && b <= 1.0f; }

bool settings_valid_spark_width(float w) { return w >= 0.2f && w <= 2.0f; }

bool settings_save_show(int draw_fps, float brightness, int silence_gate, int dither, int dither_lock, int beat_blend,
                        int sway_clock, float spark_width, int colour_hits, int clear_hits) {
    nvs_handle_t h;
    esp_err_t err = nvs_open("lt_sh", NVS_READWRITE, &h);
    const bool opened = err == ESP_OK;
    if (err == ESP_OK && draw_fps >= 0) err = nvs_set_i32(h, "draw_fps", draw_fps);
    if (err == ESP_OK && brightness >= 0.0f) {
        uint32_t bits;
        std::memcpy(&bits, &brightness, sizeof bits);
        err = nvs_set_u32(h, "bright", bits);
    }
    if (err == ESP_OK && silence_gate >= 0) err = nvs_set_u8(h, "gate", silence_gate ? 1 : 0);
    if (err == ESP_OK && dither >= 0) err = nvs_set_u8(h, "dither", dither ? 1 : 0);
    if (err == ESP_OK && dither_lock >= 0) err = nvs_set_u8(h, "dlock", dither_lock ? 1 : 0);
    if (err == ESP_OK && beat_blend >= 0) err = nvs_set_u8(h, "blend", beat_blend ? 1 : 0);
    if (err == ESP_OK && sway_clock >= 0) err = nvs_set_u8(h, "sway", sway_clock ? 1 : 0);
    if (err == ESP_OK && spark_width >= 0.0f) {
        uint32_t bits;
        std::memcpy(&bits, &spark_width, sizeof bits);
        err = nvs_set_u32(h, "swidth", bits);
    }
    if (err == ESP_OK && colour_hits >= 0) err = nvs_set_u8(h, "chits", colour_hits ? 1 : 0);
    if (err == ESP_OK && clear_hits >= 0) err = nvs_set_u8(h, "clhits", clear_hits ? 1 : 0);
    if (err == ESP_OK) err = nvs_commit(h);
    if (opened) nvs_close(h);
    if (err != ESP_OK) ESP_LOGE(TAG, "show settings not saved to NVS: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

int n_leds_total() { return g_settings.n_leds[0] + g_settings.n_leds[1]; }

prph::Config core_config() {
    const Settings& s = g_settings;
    prph::Config c;
    c.sample_rate = 22050.0f;
    c.analysis_hz = s.analysis_hz;
    c.n_leds[0] = s.n_leds[0];
    c.n_leds[1] = s.n_leds[1];
    c.mirror = s.mirror;
    c.n_virtual = s.n_virtual;
    c.max_ma = s.max_ma;
    c.ma_per_led = s.ma_per_led;
    c.idle_ma_per_led = s.idle_ma_per_led;
    c.gain = s.gain;
    c.melody_glow = s.melody_glow;
    c.colour_clock = s.colour_clock;
    c.mic_curve = true;  // the device always applies prph_mic_curve.h (unity until measured)
    // The look: Cameron's live PC config ([wled] in prph_strk's config.toml, the "live" parity variant).
    c.draw_fps = s.draw_fps;
    c.inertia = true;  // springs, and with them the interlaced wide hit
    c.swarm = false;   // the PC default
    c.dither = s.dither;  // NVS dither, default on
    c.dither_lock = s.dither_lock;  // NVS dlock, default on: R, G, B step together
    c.white_soft = true;  // soft clip on white flashes ([wled] white_soft), fixed on
    c.beat_blend = s.beat_blend;  // NVS blend, default off
    c.sway_clock = s.sway_clock;  // NVS sway, default off
    c.spark_width = s.spark_width;  // NVS swidth, default 1.0
    c.colour_hits = s.colour_hits;  // NVS chits, default on
    c.clear_hits = s.clear_hits;  // NVS clhits, default on
    c.brightness = s.brightness;
    c.wide_hits = true;
    c.wide_window = 512;
    c.silence_gate = s.silence_gate;  // device only: the room's noise floor is silence
    return c;
}

void settings_json(JsonW& j) {
    const Settings& s = g_settings;
    j.obj("settings");
    j.kv("from_nvs", g_from_nvs);
    j.arr("n_leds");
    j.kv(nullptr, s.n_leds[0]);
    j.kv(nullptr, s.n_leds[1]);
    j.end_arr();
    j.kv("mirror", s.mirror);
    j.kv("n_virtual", s.n_virtual);
    j.kvf("max_ma", s.max_ma, 1);
    j.kvf("ma_per_led", s.ma_per_led, 2);
    j.kvf("idle_ma_per_led", s.idle_ma_per_led, 2);
    j.kvf("gain", s.gain, 4);
    j.kv("melody_glow", s.melody_glow);
    j.kv("colour_clock", s.colour_clock);
    j.kv("analysis_hz", s.analysis_hz);
    j.kv("mic_right_slot", s.mic_right_slot);
    j.kv("idle_show", s.idle_show);
    j.kv("draw_fps", s.draw_fps);
    j.kvf("brightness", s.brightness, 3);
    j.kv("silence_gate", s.silence_gate);
    j.kv("dither", s.dither);
    j.kv("dither_lock", s.dither_lock);
    j.kv("white_soft", true);
    j.kv("beat_blend", s.beat_blend);
    j.kv("sway_clock", s.sway_clock);
    j.kvf("spark_width", s.spark_width, 3);
    j.kv("colour_hits", s.colour_hits);
    j.kv("clear_hits", s.clear_hits);
    j.obj("pins");
    j.arr("led");
    j.kv(nullptr, kPins.led[0]);
    j.kv(nullptr, kPins.led[1]);
    j.end_arr();
    j.kv("button", kPins.button);
    j.kv("mic_clk", kPins.mic_clk);
    j.kv("mic_data", kPins.mic_data);
    j.kv("eth_mdc", kPins.eth_mdc);
    j.kv("eth_mdio", kPins.eth_mdio);
    j.kv("eth_power", kPins.eth_power);
    j.kv("eth_phy_addr", kPins.eth_phy_addr);
    j.kv("eth_clk_in", kPins.eth_clk_in);
    j.end_obj();
    j.end_obj();
}

}  // namespace lt
