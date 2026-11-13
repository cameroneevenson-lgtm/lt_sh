#include "ota.h"

#include <atomic>
#include <cstdlib>
#include <cstring>

#include "esp_app_desc.h"
#include "esp_app_format.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "jsonw.h"
#include "sdkconfig.h"

namespace lt::ota {

namespace {
const char* TAG = "ota";
constexpr size_t kChunk = 4096;
#if CONFIG_PRPH_NEVER_VALID
constexpr bool kNeverValid = true;
#else
constexpr bool kNeverValid = false;
#endif

std::atomic<bool> g_busy{false};
std::atomic<bool> g_marked{false};
std::atomic<uint32_t> g_received{0};
const char* g_last_result = "none";

const char* state_name(esp_ota_img_states_t s) {
    switch (s) {
        case ESP_OTA_IMG_NEW: return "new";
        case ESP_OTA_IMG_PENDING_VERIFY: return "pending_verify";
        case ESP_OTA_IMG_VALID: return "valid";
        case ESP_OTA_IMG_INVALID: return "invalid";
        case ESP_OTA_IMG_ABORTED: return "aborted";
        case ESP_OTA_IMG_UNDEFINED: return "undefined";
        default: return "?";
    }
}

const char* running_state() {
    esp_ota_img_states_t s;
    if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &s) != ESP_OK) return "no otadata";
    return state_name(s);
}

void restart_cb(void*) { esp_restart(); }

void restart_soon(uint32_t ms) {
    esp_timer_create_args_t a = {};
    a.callback = restart_cb;
    a.name = "ota_restart";
    esp_timer_handle_t t;
    if (esp_timer_create(&a, &t) == ESP_OK) esp_timer_start_once(t, static_cast<uint64_t>(ms) * 1000);
}

esp_err_t fail(httpd_req_t* req, const char* status, const char* msg, esp_ota_handle_t h = 0) {
    if (h) esp_ota_abort(h);
    g_last_result = msg;
    g_busy = false;
    ESP_LOGE(TAG, "%s", msg);
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, msg);
    return ESP_OK;
}
}  // namespace

void log_boot_state() {
    const esp_partition_t* run = esp_ota_get_running_partition();
    const esp_app_desc_t* d = esp_app_get_description();
    ESP_LOGI(TAG, "running %s at 0x%lx (%s), %s %s, IDF %s", run->label, static_cast<unsigned long>(run->address),
             running_state(), d->project_name, d->version, d->idf_ver);
    const esp_partition_t* last_invalid = esp_ota_get_last_invalid_partition();
    if (last_invalid) ESP_LOGW(TAG, "slot %s holds a rolled-back image", last_invalid->label);
}

void mark_valid_once() {
#if CONFIG_PRPH_NEVER_VALID
    static bool scheduled = false;
    if (!scheduled) {
        scheduled = true;
        esp_ota_img_states_t s;
        const bool pending = esp_ota_get_state_partition(esp_ota_get_running_partition(), &s) == ESP_OK &&
                             s == ESP_OTA_IMG_PENDING_VERIFY;
        if (pending) {
            ESP_LOGW(TAG, "NEVER-VALID TEST BUILD: not marking valid; restarting in 20 s -> the bootloader rolls back");
            restart_soon(20000);
        } else {
            // Not booted from an OTA (e.g. flashed over USB-C): there is nothing to roll back to, so do not loop.
            ESP_LOGW(TAG, "NEVER-VALID TEST BUILD running without a pending OTA: no restart (send it over /ota)");
        }
    }
#else
    if (g_marked.exchange(true)) return;
    esp_ota_img_states_t s;
    if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &s) == ESP_OK && s == ESP_OTA_IMG_PENDING_VERIFY) {
        if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
            ESP_LOGI(TAG, "this image is now marked valid (rollback cancelled)");
        } else {
            ESP_LOGE(TAG, "esp_ota_mark_app_valid_cancel_rollback failed");
        }
    }
#endif
}

esp_err_t handle_post(httpd_req_t* req) {
    bool expected = false;
    if (!g_busy.compare_exchange_strong(expected, true)) return fail(req, "409 Conflict", "an update is already running");
    const esp_partition_t* target = esp_ota_get_next_update_partition(nullptr);
    if (target == nullptr) return fail(req, "500 Internal Server Error", "no OTA slot to write");
    const size_t total = req->content_len;
    if (total < sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t) + sizeof(esp_app_desc_t)) {
        return fail(req, "400 Bad Request", "body too short for an app image (send the app .bin, not the merged one)");
    }
    if (total > target->size) return fail(req, "413 Content Too Large", "image larger than the OTA slot");

    char query[32] = {};
    char force[4] = {};
    bool forced = httpd_req_get_url_query_str(req, query, sizeof query) == ESP_OK &&
                  httpd_query_key_value(query, "force", force, sizeof force) == ESP_OK && force[0] == '1';

    char* buf = static_cast<char*>(malloc(kChunk));
    if (buf == nullptr) return fail(req, "500 Internal Server Error", "no memory");
    esp_ota_handle_t h = 0;
    size_t got = 0;
    bool begun = false;
    int timeouts = 0;
    g_received = 0;
    ESP_LOGI(TAG, "receiving %u bytes into %s", static_cast<unsigned>(total), target->label);
    while (got < total) {
        const int n = httpd_req_recv(req, buf, (total - got) < kChunk ? (total - got) : kChunk);
        if (n == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 5) continue;
        if (n <= 0) {
            free(buf);
            return fail(req, "400 Bad Request", "connection lost during upload", h);
        }
        if (!begun) {
            // The first bytes carry the image header and the app description: refuse anything not built as lt_sh
            // (e.g. a WLED binary, or the merged image) unless ?force=1.
            const size_t off = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t);
            if (static_cast<size_t>(n) < off + sizeof(esp_app_desc_t)) {
                free(buf);
                return fail(req, "400 Bad Request", "first chunk too short to read the app description");
            }
            const auto* hdr = reinterpret_cast<const esp_image_header_t*>(buf);
            esp_app_desc_t desc;
            std::memcpy(&desc, buf + off, sizeof desc);
            if (hdr->magic != ESP_IMAGE_HEADER_MAGIC || desc.magic_word != ESP_APP_DESC_MAGIC_WORD) {
                free(buf);
                return fail(req, "400 Bad Request", "not an ESP app image (send dist/lt_sh_<ver>.bin)");
            }
            if (!forced && std::strncmp(desc.project_name, esp_app_get_description()->project_name,
                                        sizeof desc.project_name) != 0) {
                free(buf);
                return fail(req, "400 Bad Request", "image is not an lt_sh build (add ?force=1 to override)");
            }
            ESP_LOGI(TAG, "image: %s %s (IDF %s)", desc.project_name, desc.version, desc.idf_ver);
            if (esp_ota_begin(target, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK) {
                free(buf);
                return fail(req, "500 Internal Server Error", "esp_ota_begin failed");
            }
            begun = true;
        }
        if (esp_ota_write(h, buf, static_cast<size_t>(n)) != ESP_OK) {
            free(buf);
            return fail(req, "500 Internal Server Error", "esp_ota_write failed", h);
        }
        got += static_cast<size_t>(n);
        g_received = got;
        // One tick per chunk (about 0.15 s over a whole image): over 100 Mbit the next chunk is always waiting, so
        // without it this loop (httpd, priority 5) and the show's analysis (6) can hold core 0 for the whole upload
        // and IDLE0 never feeds the task watchdog. A precaution: the one OTA reset seen (2026-11-13) was not reproduced.
        vTaskDelay(1);
    }
    free(buf);
    esp_err_t err = esp_ota_end(h);  // verifies the image (segments, SHA-256, chip)
    if (err != ESP_OK) {  // esp_ota_end has released the handle either way
        return fail(req, "400 Bad Request", err == ESP_ERR_OTA_VALIDATE_FAILED ? "image failed verification"
                                                                              : "esp_ota_end failed");
    }
    if (esp_ota_set_boot_partition(target) != ESP_OK) {
        return fail(req, "500 Internal Server Error", "esp_ota_set_boot_partition failed");
    }
    g_last_result = "ok, restarting";
    ESP_LOGI(TAG, "%u bytes written to %s; restarting into it", static_cast<unsigned>(got), target->label);
    httpd_resp_set_type(req, "application/json");
    char msg[128];
    snprintf(msg, sizeof msg, "{\"ok\":true,\"partition\":\"%s\",\"bytes\":%u,\"restarting\":true}\n", target->label,
             static_cast<unsigned>(got));
    httpd_resp_sendstr(req, msg);
    restart_soon(500);
    return ESP_OK;
}

bool busy() { return g_busy.load(); }
unsigned long received() { return g_received.load(); }

void status_json(JsonW& j) {
    const esp_partition_t* run = esp_ota_get_running_partition();
    const esp_partition_t* next = esp_ota_get_next_update_partition(nullptr);
    const esp_partition_t* bad = esp_ota_get_last_invalid_partition();
    j.obj("ota");
    j.kv("running", run ? run->label : "?");
    j.kv("state", running_state());
    j.kv("next", next ? next->label : "none");
    j.kv("slot_bytes", static_cast<unsigned long>(next ? next->size : 0));
    j.kv("last_invalid", bad ? bad->label : "none");
    j.kv("marked_valid_this_boot", g_marked.load());
    j.kv("never_valid_test_build", kNeverValid);
    j.kv("busy", g_busy.load());
    j.kv("received", static_cast<unsigned long>(g_received.load()));
    j.kv("last_result", g_last_result);
    j.end_obj();
}

}  // namespace lt::ota
