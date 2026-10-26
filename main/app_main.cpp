// lt_sh app_main: NVS + settings, Ethernet, HTTP, the capture tap, then the show's two tasks. Every step that
// can fail is logged and skipped; the show runs without a network and on silence without a mic.
#include "capture.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "heapmark.h"
#include "http.h"
#include "net.h"
#include "nvs_flash.h"
#include "ota.h"
#include "prph_vendor.h"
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
    lt::capture::init();
    if (!lt::show::start()) ESP_LOGE(TAG, "the show could not start");

    for (;;) {  // the once-a-minute console status
        vTaskDelay(pdMS_TO_TICKS(60000));
        lt::status::log_line();
    }
}
