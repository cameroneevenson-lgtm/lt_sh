// lt_sh app_main: NVS + settings, Ethernet, HTTP, the capture tap, then the show's two tasks (or, in the ddp
// build, the DDP receiver's). Every step that can fail is logged and skipped; the show runs without a network and
// on silence without a mic.
#include "arbiter.h"
#include "button.h"
#include "capture.h"
#include "ddp.h"
#include "esp_log.h"
#include "fft_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "heapmark.h"
#include "hybrid_show.h"
#include "http.h"
#include "net.h"
#include "nvs_flash.h"
#include "ota.h"
#include "prph_vendor.h"
#include "render_check.h"
#include "sdkconfig.h"
#include "settings.h"
#include "show.h"
#include "status.h"

namespace {
const char* TAG = "lt_sh";

void init_nvs() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition unreadable (%s): erasing it", esp_err_to_name(err));
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}
}  // namespace

extern "C" void app_main(void) {
    lt::heap_mark("boot");
    ESP_LOGI(TAG, "lt_sh, prph_core %.10s", PRPH_CORE_COMMIT);
    lt::ota::log_boot_state();
    init_nvs();
    lt::settings_load();

    if (!lt::net::start()) ESP_LOGE(TAG, "no Ethernet: the show runs; USB-C is the update path");
    lt::heap_mark("net");
    if (!lt::http::start()) ESP_LOGE(TAG, "no HTTP server");
    lt::heap_mark("http");
    // Before any show: esp-dsp's twiddle table (prph's FFT needs it) and both backends on fixed signals (/status
    // fft_check); then a loud passage through the render's Gaussian table against the host's exact frame (render_check).
    if (!lt::fft_check::run()) ESP_LOGE(TAG, "the FFT backend check failed: see fft_check");
    if (!lt::render_check::run()) ESP_LOGE(TAG, "the render check failed: see render_check");
#if CONFIG_PRPH_DDP
    // The DDP receiver in place of the show: the mic, /capture and the benchmarks stay idle.
#if CONFIG_PRPH_HYBRID
    // Hybrid: the arbiter owns the LEDs; the on-device show's tasks (parked unless IDLE_SHOW) and the button join.
    lt::arbiter::init(lt::settings().idle_show);
#endif
    if (!lt::ddp::start()) ESP_LOGE(TAG, "the DDP receiver could not start");
#if CONFIG_PRPH_HYBRID
    if (!lt::hybrid_show::start()) ESP_LOGE(TAG, "the on-device show could not start (PC mode is unaffected)");
    if (!lt::button::start()) ESP_LOGE(TAG, "the button task could not start");
#endif
#else
    lt::capture::init();
    if (!lt::show::start()) ESP_LOGE(TAG, "the show could not start");
#endif

    for (;;) {  // the once-a-minute console status
        vTaskDelay(pdMS_TO_TICKS(60000));
        lt::status::log_line();
    }
}
