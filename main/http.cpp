#include "http.h"

#include <atomic>
#include <cstdlib>
#include <cstring>

#include "button.h"
#include "capture.h"
#include "hybrid_show.h"
#include "net.h"
#include "lwip/sockets.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "mic.h"
#include "ota.h"
#include "sdkconfig.h"
#include "settings.h"
#include "status.h"

namespace lt::http {

namespace {
const char* TAG = "http";
httpd_handle_t g_server = nullptr;
std::atomic<bool> g_running{false};

esp_err_t get_root(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req,
                              "lt_sh\n"
                              "GET  /status        JSON status\n"
                              "GET  /capture?s=N   N s of raw mic samples (int16 LE, 22050 Hz, mono)\n"
                              "POST /ota           raw app image (dist/lt_sh_<ver>.bin), then restart\n"
#if CONFIG_PRPH_HYBRID
                              "POST /button[?set=0|1]  TEST: the same flip as a button press (idle_show), local subnet only\n"
                              "POST /profile/reset  zero the per-stage max/means in /status show.stages_us, local subnet only\n"
                              "POST /wdt_test      TEST: hold core 0 for 7 s so the task watchdog resets the unit, local subnet only\n"
#endif
#if CONFIG_PRPH_DDP
                              "UDP  4048           DDP receiver: RGB frames, shown on PUSH (/status \"ddp\")\n"
#endif
    );
}

esp_err_t get_status(httpd_req_t* req) {
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    const bool ok = status::stream(
        [](void* ctx, const char* data, size_t n) {
            return httpd_resp_send_chunk(static_cast<httpd_req_t*>(ctx), data, static_cast<ssize_t>(n)) == ESP_OK;
        },
        req);
    if (!ok) return ESP_FAIL;  // the client went away mid-document: httpd closes the socket
    return httpd_resp_send_chunk(req, nullptr, 0);
}

#if CONFIG_PRPH_HYBRID
// The request's peer is on the unit's own subnet (the HTTP socket is dual-stack: an IPv4 peer arrives v4-mapped).
bool peer_is_local(httpd_req_t* req) {
    sockaddr_storage peer = {};
    socklen_t pl = sizeof peer;
    if (getpeername(httpd_req_to_sockfd(req), reinterpret_cast<sockaddr*>(&peer), &pl) != 0) return false;
    if (peer.ss_family == AF_INET) return net::on_local_subnet(reinterpret_cast<sockaddr_in*>(&peer)->sin_addr.s_addr);
    if (peer.ss_family == AF_INET6) {
        const in6_addr& a6 = reinterpret_cast<sockaddr_in6*>(&peer)->sin6_addr;
        const uint32_t* w = reinterpret_cast<const uint32_t*>(&a6);
        if (w[0] == 0 && w[1] == 0 && w[2] == htonl(0xFFFF)) return net::on_local_subnet(w[3]);
    }
    return false;
}

void restart_cb(void*) { esp_restart(); }

// POST /settings?draw_fps=50|100|150|200&brightness=0..1&silence_gate=0|1 (any subset): the on-device show's
// settings into NVS, then a restart (the core is configured once, at boot). Local subnet only; every value is checked
// first and nothing is written unless all of them pass.
esp_err_t post_settings(httpd_req_t* req) {
    if (!peer_is_local(req)) {
        httpd_resp_set_status(req, "403 Forbidden");
        return httpd_resp_sendstr(req, "local subnet only");
    }
    char query[256] = {};
    char val[16] = {};
    int fps = -1, gate = -1;
    float bright = -1.0f;
    if (httpd_req_get_url_query_str(req, query, sizeof query) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "use /settings?draw_fps=N&brightness=F&silence_gate=0|1");
    }
    if (httpd_query_key_value(query, "draw_fps", val, sizeof val) == ESP_OK) {
        char* end = nullptr;
        const long v = strtol(val, &end, 10);
        if (end == val || *end != '\0' || !settings_valid_draw_fps(static_cast<int>(v))) {
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "draw_fps: 10..200, a multiple of the analysis rate");
        }
        fps = static_cast<int>(v);
    }
    if (httpd_query_key_value(query, "brightness", val, sizeof val) == ESP_OK) {
        char* end = nullptr;
        const float v = strtof(val, &end);
        if (end == val || *end != '\0' || !settings_valid_brightness(v)) {
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "brightness: 0..1");
        }
        bright = v;
    }
    if (httpd_query_key_value(query, "silence_gate", val, sizeof val) == ESP_OK) {
        if ((val[0] != '0' && val[0] != '1') || val[1] != '\0') {
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "silence_gate: 0 or 1");
        }
        gate = val[0] - '0';
    }
    if (fps < 0 && bright < 0.0f && gate < 0) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "nothing to set: draw_fps, brightness, silence_gate");
    }
    if (!settings_save_show(fps, bright, gate)) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "NVS write failed");
    }
    ESP_LOGI(TAG, "settings: draw_fps %d, brightness %.3f, silence_gate %d (-1 = unchanged); restarting",
             fps, static_cast<double>(bright), gate);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "saved; restarting\n");
    esp_timer_create_args_t a = {};
    a.callback = restart_cb;
    a.name = "settings_restart";
    esp_timer_handle_t t;
    if (esp_timer_create(&a, &t) == ESP_OK) esp_timer_start_once(t, 500 * 1000);
    return ESP_OK;
}

// Test hook for the physical button, which cannot be pressed remotely: POST /button flips idle_show exactly as a
// short press does (through the button task: arbiter + NVS); ?set=0|1 sets it. Local subnet only.
esp_err_t post_button(httpd_req_t* req) {
    const bool local = peer_is_local(req);
    if (!local) {
        httpd_resp_set_status(req, "403 Forbidden");
        return httpd_resp_sendstr(req, "local subnet only");
    }
    char query[16] = {};
    char val[4] = {};
    button::Cmd c = button::Cmd::Flip;
    if (httpd_req_get_url_query_str(req, query, sizeof query) == ESP_OK &&
        httpd_query_key_value(query, "set", val, sizeof val) == ESP_OK) {
        if (val[0] == '1' && val[1] == '\0') {
            c = button::Cmd::On;
        } else if (val[0] == '0' && val[1] == '\0') {
            c = button::Cmd::Off;
        } else {
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "use /button or /button?set=0|1");
        }
    }
    button::inject(c);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, "queued; read /status hybrid\n");
}

// POST /profile/reset: zero the max and means of /status show.stages_us (the analysis task does it after its next
// analysis). Local subnet only.
esp_err_t post_profile_reset(httpd_req_t* req) {
    if (!peer_is_local(req)) {
        httpd_resp_set_status(req, "403 Forbidden");
        return httpd_resp_sendstr(req, "local subnet only");
    }
    hybrid_show::profile_reset();
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, "queued; read /status show.stages_us\n");
}

// POST /wdt_test: the test for wdt_note. httpd (priority 5, core 0) spins for 7 s without blocking, so IDLE0 never
// runs, the task watchdog (5 s) fires and the unit resets; /status fw.last_wdt then names IDLE0. Local subnet only.
esp_err_t post_wdt_test(httpd_req_t* req) {
    if (!peer_is_local(req)) {
        httpd_resp_set_status(req, "403 Forbidden");
        return httpd_resp_sendstr(req, "local subnet only");
    }
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "holding core 0 for 7 s: the task watchdog resets the unit; then read /status fw.last_wdt\n");
    ESP_LOGW(TAG, "wdt_test: holding core 0 for 7 s");
    const int64_t end = esp_timer_get_time() + 7'000'000;
    while (esp_timer_get_time() < end) esp_rom_delay_us(100);
    return ESP_OK;  // not reached: the watchdog resets first
}
#endif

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
    // Measured 2026-10-29: 2,436 B used (/status, /settings, /button); an OTA ran through this size on the unit.
    cfg.stack_size = 5120;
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
#if CONFIG_PRPH_HYBRID
        {.uri = "/button", .method = HTTP_POST, .handler = post_button, .user_ctx = nullptr},
        {.uri = "/profile/reset", .method = HTTP_POST, .handler = post_profile_reset, .user_ctx = nullptr},
        {.uri = "/settings", .method = HTTP_POST, .handler = post_settings, .user_ctx = nullptr},
        {.uri = "/wdt_test", .method = HTTP_POST, .handler = post_wdt_test, .user_ctx = nullptr},
#endif
    };
    for (const httpd_uri_t& u : uris) httpd_register_uri_handler(g_server, &u);
    g_running = true;
    ESP_LOGI(TAG, "HTTP server on port %d: /status /capture /ota", cfg.server_port);
    return true;
}

bool running() { return g_running; }

}  // namespace lt::http
