#include "http.h"

#include <atomic>
#include <cstdlib>
#include <cstring>

#include "capture.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "mic.h"
#include "ota.h"
#include "sdkconfig.h"
#include "status.h"

namespace lt::http {

namespace {
const char* TAG = "http";
httpd_handle_t g_server = nullptr;
std::atomic<bool> g_running{false};
constexpr size_t kStatusBytes = 6144;

esp_err_t get_root(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req,
                              "lt_sh\n"
                              "GET  /status        JSON status\n"
                              "GET  /capture?s=N   N s of raw mic samples (int16 LE, 22050 Hz, mono)\n"
                              "POST /ota           raw app image (dist/lt_sh_<ver>.bin), then restart\n"
#if CONFIG_PRPH_DDP
                              "UDP  4048           DDP receiver: RGB frames, shown on PUSH (/status \"ddp\")\n"
#endif
    );
}

esp_err_t get_status(httpd_req_t* req) {
    char* buf = static_cast<char*>(malloc(kStatusBytes));
    if (buf == nullptr) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no memory");
    const size_t n = status::render(buf, kStatusBytes);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    const esp_err_t err = httpd_resp_send(req, buf, static_cast<ssize_t>(n));
    free(buf);
    return err;
}

esp_err_t get_capture(httpd_req_t* req) {
    char query[32] = {};
    char val[8] = {};
    int seconds = 0;
    if (httpd_req_get_url_query_str(req, query, sizeof query) == ESP_OK &&
        httpd_query_key_value(query, "s", val, sizeof val) == ESP_OK) {
        seconds = atoi(val);
    }
    if (seconds < 1 || seconds > capture::kMaxSeconds) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "use /capture?s=N with N = 1..300");
    }
    if (!mic::ok()) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "microphone not running");
    }
    const uint32_t samples = static_cast<uint32_t>(seconds) * mic::kSampleRate;
    if (!capture::begin(samples)) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "a capture is already running");
    }
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "X-Sample-Rate", "22050");
    httpd_resp_set_hdr(req, "X-Sample-Format", "s16le mono, raw mic (before gain and curve)");
    ESP_LOGI(TAG, "capture: %d s (%lu samples)", seconds, static_cast<unsigned long>(samples));

    constexpr size_t kChunk = 4096;
    uint8_t* buf = static_cast<uint8_t*>(malloc(kChunk));
    size_t left = static_cast<size_t>(samples) * 2;
    int idle_ms = 0;
    esp_err_t err = buf ? ESP_OK : ESP_ERR_NO_MEM;
    while (err == ESP_OK && left > 0) {
        size_t n = capture::receive(buf, left < kChunk ? left : kChunk, 100);
        if (n == 0) {
            if (capture::writer_done()) {
                // Every sample was handed over and some were dropped: pad so the length is exact.
                n = left < kChunk ? left : kChunk;
                std::memset(buf, 0, n);
            } else if ((idle_ms += 100) >= 2000) {
                ESP_LOGE(TAG, "capture: no samples for 2 s, giving up");
                err = ESP_FAIL;
                break;
            } else {
                continue;
            }
        }
        idle_ms = 0;
        err = httpd_resp_send_chunk(req, reinterpret_cast<const char*>(buf), static_cast<ssize_t>(n));
        left -= n;
    }
    capture::end();
    free(buf);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "capture ended early (%s), %u bytes not sent", esp_err_to_name(err), static_cast<unsigned>(left));
        return ESP_FAIL;  // closes the socket: the client sees a short body
    }
    return httpd_resp_send_chunk(req, nullptr, 0);
}
}  // namespace

bool start() {
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.core_id = 0;
    cfg.stack_size = 6144;
    cfg.max_uri_handlers = 8;
    cfg.lru_purge_enable = true;
    cfg.recv_wait_timeout = 10;  // s; an OTA upload over a slow link
    cfg.send_wait_timeout = 10;
    if (httpd_start(&g_server, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed");
        return false;
    }
    const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = get_root, .user_ctx = nullptr},
        {.uri = "/status", .method = HTTP_GET, .handler = get_status, .user_ctx = nullptr},
        {.uri = "/capture", .method = HTTP_GET, .handler = get_capture, .user_ctx = nullptr},
        {.uri = "/ota", .method = HTTP_POST, .handler = ota::handle_post, .user_ctx = nullptr},
    };
    for (const httpd_uri_t& u : uris) httpd_register_uri_handler(g_server, &u);
    g_running = true;
    ESP_LOGI(TAG, "HTTP server on port %d: /status /capture /ota", cfg.server_port);
    return true;
}

bool running() { return g_running; }

}  // namespace lt::http
