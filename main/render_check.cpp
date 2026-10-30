#include "render_check.h"

#include <cmath>
#include <cstdint>
#include <new>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "jsonw.h"
#include "prph/effects.h"
#include "render_check_features.h"
#include "render_check_ref.h"

namespace lt::render_check {

namespace {
const char* TAG = "render_check";
constexpr float kTolerance = 5e-4f;

struct Scratch {
    prph::effects::EffectState state;
    float rgb[kPixels * 3];
};

bool g_ran = false, g_ok = false;
float g_max_diff = 0.0f;
int g_max_at = -1;
uint32_t g_us_loud = 0, g_us_mean = 0;
float g_mean_rgb = 0.0f;
}  // namespace

bool run() {
    void* mem = heap_caps_malloc(sizeof(Scratch), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (mem == nullptr) {
        ESP_LOGE(TAG, "no %u B of scratch for the check", static_cast<unsigned>(sizeof(Scratch)));
        return false;
    }
    Scratch& s = *::new (mem) Scratch();
    s.state.draw_fps = kDrawFps;  // as Core::restart configures it for the device's show (inertia on)
    s.state.inertia = true;
    s.state.interlace = true;
    s.state.white_soft = true;  // as core_config() sets it for the device
    s.state.colour_hits = true;  // the device's default look (NVS chits / clhits default on); spark_width stays 1.0
    s.state.clear_hits = true;
    prph::effects::init_tables();  // Core::init builds it too; the same values
    prph::Features f;
    int64_t sum = 0;
    for (int k = 0; k < kFrames; ++k) {
        loud_features(k, f);
        const int64_t t0 = esp_timer_get_time();
        prph::effects::render(f, kPixels, false, s.state, s.rgb);
        const int64_t dt = esp_timer_get_time() - t0;
        sum += dt;
        if (k == kFrames - 1) g_us_loud = static_cast<uint32_t>(dt);
    }
    g_us_mean = static_cast<uint32_t>(sum / kFrames);
    float worst = 0.0f, total = 0.0f;
    int at = -1;
    bool finite = true;
    for (int i = 0; i < kPixels * 3; ++i) {
        if (!std::isfinite(s.rgb[i])) finite = false;
        const float d = std::fabs(s.rgb[i] - kRef[i]);
        if (d > worst) {
            worst = d;
            at = i;
        }
        total += s.rgb[i];
    }
    s.~Scratch();
    heap_caps_free(mem);
    g_max_diff = worst;
    g_max_at = at;
    g_mean_rgb = total / static_cast<float>(kPixels * 3);
    g_ok = finite && worst <= kTolerance;
    g_ran = true;
    ESP_LOG_LEVEL(g_ok ? ESP_LOG_INFO : ESP_LOG_ERROR, TAG,
                  "%d draws, %d px, %d ticks: max |diff| %.3g at float %d against the exact host frame (tolerance %.0e), "
                  "last draw %lu us, mean %lu us %s",
                  kFrames, kPixels, kTicks, static_cast<double>(worst), at, static_cast<double>(kTolerance),
                  static_cast<unsigned long>(g_us_loud), static_cast<unsigned long>(g_us_mean), g_ok ? "ok" : "FAILED");
    return g_ok;
}

void status_json(JsonW& j) {
    j.obj("render_check");
    j.kv("ran", g_ran);
    j.kv("ok", g_ok);
    j.kv("ref_core", kRefCore);
    j.kv("draws", kFrames);
    j.kv("ticks", kTicks);
    j.kvf("tolerance", kTolerance, 6);
    j.kvf("max_diff", g_max_diff, 8);
    j.kv("max_at", g_max_at);
    j.kvf("mean_rgb", g_mean_rgb, 4);
    j.kv("us_loud", static_cast<unsigned long>(g_us_loud));
    j.kv("us_mean", static_cast<unsigned long>(g_us_mean));
    j.end_obj();
}

}  // namespace lt::render_check
