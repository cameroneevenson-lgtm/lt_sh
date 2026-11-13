#include "ddp.h"

#include "sdkconfig.h"

#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <unistd.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "arbiter.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "heapmark.h"
#include "jsonw.h"
#include "leds.h"
#include "lwip/sockets.h"
#include "net.h"
#include "ota.h"
#include "settings.h"

namespace lt::ddp {

namespace {
const char* TAG = "ddp";

constexpr uint16_t kPort = 4048;
constexpr int kCore = 1;  // core 0 keeps Ethernet, lwIP (CONFIG_LWIP_TCPIP_TASK_AFFINITY_CPU0) and HTTP
// Measured 2026-10-29 in PC mode (the tray's show at 200 fps, the guard clamping) and through lit show runs (/status
// tasks stack_free): ddp_rx 1,940-2,036 B used, ddp_led 1,932 B. Sized to leave about 1 KB.
constexpr uint32_t kRxStack = 3072;
constexpr uint32_t kLedStack = 3072;
constexpr UBaseType_t kRxPriority = 6;
constexpr UBaseType_t kLedPriority = 7;  // above ddp_rx: a frame that becomes ready starts transmitting at once
constexpr int kRecvTimeoutMs = 250;
constexpr int kMaxDrain = 64;             // datagrams per wake before the watchdog and timeout checks
constexpr int64_t kTimeoutUs = 2'500'000;  // WLED's realtime timeout; we go black instead of to an effect
constexpr uint32_t kGuardMa = CONFIG_PRPH_GUARD_MA;  // per output: 4200 on the desk's 5 V 10 A supply (Cameron 2026-11-09; the GL-C-618WL is rated 10 A an output, 15 A total), 2400 on the home unit
constexpr uint32_t kGuardMaPerLed = 55;    // WLED's estimate: sum(r+g+b) * 55 / 765 + 1 mA per LED

// DDP (http://www.3waylabs.com/ddp/), filtered as WLED filters it.
constexpr uint8_t kVerMask = 0xC0, kVer1 = 0x40;
constexpr uint8_t kTime = 0x10, kStorage = 0x08, kReply = 0x04, kQuery = 0x02, kPush = 0x01;
constexpr uint8_t kDestStatus = 246, kDestConfig = 250, kDestControl = 251;
constexpr size_t kHeader = 10, kHeaderTime = 14;
constexpr size_t kMaxDatagram = 1500;
constexpr uint8_t kSeqMax = 15;  // 4 bits, 1..15; 0 = no sequence number

// Events over the last full second: 11 buckets of 100 ms, the 10 before the current one summed. One writer;
// a reader racing it can be off by the bucket being rolled over, which is fine for a status figure.
class Rate {
public:
    void add(int64_t now_us) {
        const uint32_t slot = static_cast<uint32_t>(now_us / 100000);
        Bucket& b = b_[slot % kN];
        if (b.slot.load(std::memory_order_relaxed) != slot) {
            b.count.store(0, std::memory_order_relaxed);
            b.slot.store(slot, std::memory_order_relaxed);
        }
        b.count.store(b.count.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
    }
    uint32_t per_s(int64_t now_us) const {
        const uint32_t cur = static_cast<uint32_t>(now_us / 100000);
        uint32_t sum = 0;
        for (const Bucket& b : b_) {
            const uint32_t age = cur - b.slot.load(std::memory_order_relaxed);
            if (age >= 1 && age < kN) sum += b.count.load(std::memory_order_relaxed);
        }
        return sum;
    }

private:
    static constexpr uint32_t kN = 11;
    struct Bucket {
        std::atomic<uint32_t> slot{0xFFFFFFFFu};
        std::atomic<uint32_t> count{0};
    };
    Bucket b_[kN];
};

// ---- the three buffers -------------------------------------------------------------------------------------
// g_mid holds the ready slot's index, plus kFresh while it has not been taken. ddp_rx owns g_back (filling),
// ddp_led owns g_front (transmitting: the RMT ISR reads it for ~4.2 ms). Each side only swaps its own slot
// with g_mid, so neither ever writes a buffer the other is using.
constexpr uint8_t kFresh = 0x04;
uint8_t* g_buf[3] = {nullptr, nullptr, nullptr};
size_t g_bytes = 0;  // 3 x LED count, wire order (GRB)
int g_n[2] = {0, 0};
std::atomic<uint8_t> g_mid{1};
int g_back = 2;   // ddp_rx only
int g_front = 0;  // ddp_led only
TaskHandle_t g_led_task = nullptr;
uint8_t* g_black = nullptr;  // an all-zero frame owned by ddp_led (hybrid: put on the strip when IDLE_DARK starts)
std::atomic<bool> g_black_req{false};

// ---- counters (written by one task each, read by /status) -------------------------------------------------
std::atomic<bool> g_running{false};     // socket bound
std::atomic<bool> g_led_ready{false};   // LEDs initialised, first black frame out
std::atomic<bool> g_active{false};      // a packet within the timeout
std::atomic<uint32_t> g_packets{0}, g_frames{0}, g_displayed{0}, g_dropped{0};
std::atomic<uint32_t> g_short{0}, g_bad{0}, g_foreign{0}, g_incomplete{0}, g_clipped{0};
std::atomic<uint32_t> g_seq_gaps{0}, g_last_seq_gap{0}, g_rx_errors{0}, g_timeouts{0};
std::atomic<uint32_t> g_source{0}, g_source_changes{0}, g_foreign_source{0};
std::atomic<uint32_t> g_last_rx_ms{0};
std::atomic<uint32_t> g_suppressed{0};  // frames ddp_led took while the PC was not the strip's owner (hybrid)
std::atomic<uint32_t> g_refresh_last{0}, g_refresh_max{0}, g_led_errors{0};
std::atomic<uint32_t> g_guard_hits[2] = {}, g_guard_ma[2] = {}, g_guard_ma_max[2] = {};
Rate g_rate_packets, g_rate_frames, g_rate_displayed;

// ddp_rx's own state
uint8_t g_pkt[kMaxDatagram];
int64_t g_last_rx_us = 0;
uint8_t g_last_seq = 0;
bool g_frame_ok = false;        // the frame being filled started at offset 0 and is contiguous so far
uint64_t g_frame_next = 0;      // the offset its next packet must have
bool g_notify = false;

uint32_t be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | p[3];
}
uint32_t be16(const uint8_t* p) { return (static_cast<uint32_t>(p[0]) << 8) | p[1]; }

void ip_str(uint32_t addr, char* out, size_t n) {  // addr in network byte order
    snprintf(out, n, "%u.%u.%u.%u", static_cast<unsigned>(addr & 0xFF), static_cast<unsigned>((addr >> 8) & 0xFF),
             static_cast<unsigned>((addr >> 16) & 0xFF), static_cast<unsigned>(addr >> 24));
}

void bump_max(std::atomic<uint32_t>& m, uint32_t v) {
    if (v > m.load(std::memory_order_relaxed)) m.store(v, std::memory_order_relaxed);
}

// The new frame goes to g_mid; ddp_rx gets the old ready slot (or the one ddp_led finished with) back, and
// starts it as a copy of what it just published, so a packet that covers part of the strip changes only that part.
void publish(bool count_drop) {
    const int published = g_back;
    const uint8_t old = g_mid.exchange(static_cast<uint8_t>(published | kFresh), std::memory_order_acq_rel);
    if ((old & kFresh) != 0 && count_drop) g_dropped.fetch_add(1, std::memory_order_relaxed);
    g_back = old & 0x03;
    std::memcpy(g_buf[g_back], g_buf[published], g_bytes);  // both are read-only for ddp_led
    g_notify = true;
}

// ddp_led: true and g_front = the newest ready frame, if there is one it has not shown.
bool take() {
    if ((g_mid.load(std::memory_order_acquire) & kFresh) == 0) return false;
    const uint8_t old = g_mid.exchange(static_cast<uint8_t>(g_front), std::memory_order_acq_rel);
    g_front = old & 0x03;
    return true;
}

// Copies a packet's RGB bytes to their wire positions (GRB) in the filling buffer. The offset is in bytes and
// need not be a whole LED. Bytes past 3 x LED count are ignored (counted per packet).
void copy_rgb(const uint8_t* src, uint32_t off, uint32_t len) {
    static constexpr uint8_t kWire[3] = {1, 0, 2};  // R -> byte 1, G -> byte 0, B -> byte 2
    if (len == 0) return;
    if (off >= g_bytes) {
        g_clipped.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    size_t n = len;
    if (off + n > g_bytes) {
        n = g_bytes - off;
        g_clipped.fetch_add(1, std::memory_order_relaxed);
    }
    uint8_t* dst = g_buf[g_back];
    size_t led = off / 3;
    size_t ch = off % 3;
    size_t i = 0;
    for (; i < n && ch != 0; ++i) {  // a partial first LED
        dst[3 * led + kWire[ch]] = src[i];
        if (++ch == 3) {
            ch = 0;
            ++led;
        }
    }
    for (; i + 3 <= n; i += 3, ++led) {  // whole LEDs
        dst[3 * led] = src[i + 1];
        dst[3 * led + 1] = src[i];
        dst[3 * led + 2] = src[i + 2];
    }
    for (ch = 0; i < n; ++i, ++ch) dst[3 * led + kWire[ch]] = src[i];  // a partial last LED
}

}  // namespace

// Per output: WLED's estimate, and an immediate clamp to kGuardMa when over (no recovery filter).
uint32_t current_guard(uint8_t* grb) {
    uint8_t* part = grb;
    uint32_t total = 0;
    for (int o = 0; o < 2; ++o) {
        const size_t bytes = static_cast<size_t>(3 * g_n[o]);
        if (bytes == 0) continue;
        uint32_t sum = 0;
        for (size_t i = 0; i < bytes; ++i) sum += part[i];
        total += sum;  // before the clamp: black = 0
        const uint32_t ma = sum * kGuardMaPerLed / 765 + static_cast<uint32_t>(g_n[o]);
        g_guard_ma[o].store(ma, std::memory_order_relaxed);
        bump_max(g_guard_ma_max[o], ma);
        if (ma > kGuardMa) {
            const uint32_t scale = kGuardMa * 255 / ma + 1;  // 1..256, /256
            for (size_t i = 0; i < bytes; ++i) part[i] = static_cast<uint8_t>((part[i] * scale) >> 8);
            g_guard_hits[o].fetch_add(1, std::memory_order_relaxed);
        }
        part += bytes;
    }
    return total;
}

namespace {

void reset_stream() {
    g_last_seq = 0;
    g_frame_ok = false;
    g_frame_next = 0;
}

void handle(const uint8_t* p, size_t n, uint32_t from, int64_t now) {
    g_packets.fetch_add(1, std::memory_order_relaxed);
    g_rate_packets.add(now);
    if (!net::on_local_subnet(from)) {
        g_foreign.fetch_add(1, std::memory_order_relaxed);
        g_foreign_source.store(from, std::memory_order_relaxed);
        return;
    }
    if (n < kHeader) {
        g_short.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    const uint8_t flags = p[0];
    const size_t hdr = (flags & kTime) != 0 ? kHeaderTime : kHeader;
    if (n < hdr) {
        g_short.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    const uint8_t type = p[2];
    const uint8_t dest = p[3];
    const bool rgb_type = type == 0x00 || type == 0x01 || type == 0x0B;
    const bool rgbw = ((type & 0x38) >> 3) == 3;
    if ((flags & kVerMask) != kVer1 || (flags & (kQuery | kReply)) != 0 ||
        ((flags & kStorage) != 0 && (flags & kPush) == 0) || dest == kDestStatus || dest == kDestConfig ||
        dest == kDestControl || rgbw || !rgb_type) {
        g_bad.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    const uint32_t off = be32(p + 4);
    const uint32_t len = be16(p + 8);
    if (n < hdr + len) {  // a short packet is rejected whole
        g_short.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    if (from != g_source.load(std::memory_order_relaxed)) {
        if (g_source.load(std::memory_order_relaxed) != 0) g_source_changes.fetch_add(1, std::memory_order_relaxed);
        g_source.store(from, std::memory_order_relaxed);
        reset_stream();
    }
    const uint8_t seq = p[1] & 0x0F;
    if (seq != 0) {
        if (g_last_seq != 0) {
            const uint8_t expected = static_cast<uint8_t>(g_last_seq % kSeqMax + 1);
            if (seq != expected) {
                g_seq_gaps.fetch_add(1, std::memory_order_relaxed);
                g_last_seq_gap.store(static_cast<uint32_t>((seq + kSeqMax - expected) % kSeqMax),
                                     std::memory_order_relaxed);
            }
        }
        g_last_seq = seq;
    }

    if (off == 0) {
        g_frame_ok = true;
        g_frame_next = 0;
    }
    if (off != g_frame_next) g_frame_ok = false;
    g_frame_next = static_cast<uint64_t>(off) + len;
    copy_rgb(p + hdr, off, len);

    g_last_rx_us = now;
    g_last_rx_ms.store(static_cast<uint32_t>(now / 1000), std::memory_order_relaxed);
    if (!g_active.exchange(true)) {
        char ip[16];
        ip_str(from, ip, sizeof ip);
        ESP_LOGI(TAG, "receiving from %s", ip);
    }
    if ((flags & kPush) != 0) {
        if (g_frame_ok) {  // only a whole frame is shown, never a partial one
            const uint32_t sum = current_guard(g_buf[g_back]);
#if CONFIG_PRPH_HYBRID
            arbiter::note_frame(sum != 0, now);  // before publish: a non-black frame flips to PC and shows in this step
#else
            (void)sum;
#endif
            g_frames.fetch_add(1, std::memory_order_relaxed);
            g_rate_frames.add(now);
            publish(true);
        } else {
            g_incomplete.fetch_add(1, std::memory_order_relaxed);
        }
        g_frame_ok = false;
        g_frame_next = 0;
    }
}

void check_timeout(int64_t now) {
    if (!g_active.load(std::memory_order_relaxed) || now - g_last_rx_us <= kTimeoutUs) return;
    std::memset(g_buf[g_back], 0, g_bytes);
    publish(false);
    reset_stream();
    g_active = false;
    g_timeouts.fetch_add(1, std::memory_order_relaxed);
    ESP_LOGW(TAG, "no packet for %.1f s: black", static_cast<double>(kTimeoutUs) * 1e-6);
}

// The image is marked valid only when the LEDs are initialised AND the socket is bound AND one frame has been shown.
// Either task may be the last to get there.
void try_mark_valid() {
    if (g_running.load() && g_led_ready.load()) ota::mark_valid_once();
}

int open_socket() {
    const int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s < 0) return -1;
    sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_port = htons(kPort);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    timeval tv = {};
    tv.tv_sec = 0;
    tv.tv_usec = kRecvTimeoutMs * 1000;
    if (bind(s, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0 ||
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv) != 0) {
        close(s);
        return -1;
    }
    return s;
}

void rx_task(void*) {
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    int s = -1;
    for (bool logged = false; (s = open_socket()) < 0; logged = true) {
        if (!logged) {
            ESP_LOGE(TAG, "UDP %u: socket/bind failed (errno %d); retrying every second", static_cast<unsigned>(kPort),
                     errno);
        }
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    g_running = true;
    try_mark_valid();
    ESP_LOGI(TAG, "listening on UDP %u, core %d; %u bytes a frame", static_cast<unsigned>(kPort), xPortGetCoreID(),
             static_cast<unsigned>(g_bytes));
    for (;;) {
        sockaddr_in from = {};
        socklen_t fl = sizeof from;
        int n = recvfrom(s, g_pkt, sizeof g_pkt, 0, reinterpret_cast<sockaddr*>(&from), &fl);  // <= 250 ms
        for (int k = 0; n >= 0; ++k) {
            handle(g_pkt, static_cast<size_t>(n), from.sin_addr.s_addr, esp_timer_get_time());
            if (k + 1 >= kMaxDrain) break;
            fl = sizeof from;
            n = recvfrom(s, g_pkt, sizeof g_pkt, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), &fl);
        }
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            g_rx_errors.fetch_add(1, std::memory_order_relaxed);
            vTaskDelay(pdMS_TO_TICKS(10));  // never spin on a failing socket
        }
#if CONFIG_PRPH_HYBRID
        arbiter::tick(esp_timer_get_time());  // PC mode ends 2.5 s after the last non-black frame
#endif
        check_timeout(esp_timer_get_time());
        if (g_notify) {  // once per drain: the newest PUSH is what ddp_led takes
            g_notify = false;
            xTaskNotifyGive(g_led_task);
        }
        esp_task_wdt_reset();
    }
}

void led_task(void*) {
    leds::init();  // here, so the RMT interrupts are on this core
    heap_mark("leds");
    leds::show(g_buf[g_front]);  // black straight away: all three buffers start zeroed
    g_led_ready = true;
    try_mark_valid();            // once the socket is bound too (the HTTP server is already up: app_main order)
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    ESP_LOGI(TAG, "LEDs ready: %d + %d, core %d", g_n[0], g_n[1], xPortGetCoreID());
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
        if (g_black_req.exchange(false)) leds::show_as(arbiter::Source::Pc, g_black);  // dark: the show has just ended
        while (take()) {
            const int64_t t0 = esp_timer_get_time();
            if (!leds::show_as(arbiter::Source::Pc, g_buf[g_front])) {
                if (arbiter::allows(arbiter::Source::Pc)) {
                    g_led_errors.fetch_add(1, std::memory_order_relaxed);
                } else {
                    g_suppressed.fetch_add(1, std::memory_order_relaxed);  // IDLE_SHOW owns the strip
                    continue;
                }
            }
            const int64_t t1 = esp_timer_get_time();
            const uint32_t us = static_cast<uint32_t>(t1 - t0);
            g_refresh_last.store(us, std::memory_order_relaxed);
            bump_max(g_refresh_max, us);
            g_displayed.fetch_add(1, std::memory_order_relaxed);
            g_rate_displayed.add(t1);
            esp_task_wdt_reset();
        }
        esp_task_wdt_reset();
    }
}

#if CONFIG_PRPH_HYBRID
// IDLE_DARK has begun (from any task): ddp_led puts a black frame on the strip.
void request_black() {
    g_black_req = true;
    if (g_led_task != nullptr) xTaskNotifyGive(g_led_task);
}
#endif

unsigned long u(const std::atomic<uint32_t>& a) { return static_cast<unsigned long>(a.load(std::memory_order_relaxed)); }
}  // namespace

bool start() {
    const Settings& s = settings();
    g_n[0] = s.n_leds[0];
    g_n[1] = s.n_leds[1];
    g_bytes = static_cast<size_t>(3 * n_leds_total());
    for (uint8_t*& b : g_buf) {
        b = static_cast<uint8_t*>(heap_caps_calloc(1, g_bytes > 0 ? g_bytes : 3, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        if (b == nullptr) {
            ESP_LOGE(TAG, "3 x %u B frame buffers could not be allocated in internal RAM", static_cast<unsigned>(g_bytes));
            return false;
        }
    }
    g_black = static_cast<uint8_t*>(heap_caps_calloc(1, g_bytes > 0 ? g_bytes : 3, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (g_black == nullptr) {
        ESP_LOGE(TAG, "the black frame could not be allocated");
        return false;
    }
#if CONFIG_PRPH_HYBRID
    arbiter::set_dark_hook(request_black);
#endif
    heap_mark("ddp");
    // ddp_led first: ddp_rx notifies it by handle.
    if (xTaskCreatePinnedToCore(led_task, "ddp_led", kLedStack, nullptr, kLedPriority, &g_led_task, kCore) != pdPASS ||
        xTaskCreatePinnedToCore(rx_task, "ddp_rx", kRxStack, nullptr, kRxPriority, nullptr, kCore) != pdPASS) {
        ESP_LOGE(TAG, "the receiver tasks could not be created");
        return false;
    }
    return true;
}

void status_json(JsonW& j) {
    const int64_t now = esp_timer_get_time();
    char src[16];
    ip_str(g_source.load(std::memory_order_relaxed), src, sizeof src);
    char foreign[16];
    ip_str(g_foreign_source.load(std::memory_order_relaxed), foreign, sizeof foreign);
    j.obj("ddp");
    j.kv("port", static_cast<unsigned>(kPort));
    j.kv("running", g_running.load());
    j.kv("leds_ready", g_led_ready.load());
    j.kv("active", g_active.load());
    j.kv("source", src);
    j.kv("source_changes", u(g_source_changes));
    if (g_last_rx_ms.load() != 0) {
        j.kv("last_packet_ms_ago", static_cast<unsigned long>(static_cast<uint32_t>(now / 1000) - g_last_rx_ms.load()));
    } else {
        j.kv("last_packet_ms_ago", -1);
    }
    j.kv("packets_per_s", static_cast<unsigned long>(g_rate_packets.per_s(now)));
    j.kv("frames_per_s", static_cast<unsigned long>(g_rate_frames.per_s(now)));
    j.kv("displayed_fps", static_cast<unsigned long>(g_rate_displayed.per_s(now)));
    j.kv("packets", u(g_packets));
    j.kv("frames", u(g_frames));
    j.kv("displayed", u(g_displayed));
    j.kv("dropped", u(g_dropped));
    j.kv("incomplete", u(g_incomplete));
    j.kv("short", u(g_short));
    j.kv("bad", u(g_bad));
    j.kv("clipped", u(g_clipped));
    j.kv("foreign", u(g_foreign));
    j.kv("foreign_source", foreign);
    j.kv("seq_gaps", u(g_seq_gaps));
    j.kv("last_seq_gap", u(g_last_seq_gap));
    j.kv("rx_errors", u(g_rx_errors));
    j.kv("timeouts", u(g_timeouts));
    j.kv("refresh_us_last", u(g_refresh_last));
    j.kv("refresh_us_max", u(g_refresh_max));
    j.kv("led_errors", u(g_led_errors));
    j.kv("suppressed", u(g_suppressed));
    j.obj("guard");
    j.kv("limit_ma", static_cast<unsigned long>(kGuardMa));
    j.arr("hits");
    j.kv(nullptr, u(g_guard_hits[0]));
    j.kv(nullptr, u(g_guard_hits[1]));
    j.end_arr();
    j.arr("ma_last");
    j.kv(nullptr, u(g_guard_ma[0]));
    j.kv(nullptr, u(g_guard_ma[1]));
    j.end_arr();
    j.arr("ma_max");
    j.kv(nullptr, u(g_guard_ma_max[0]));
    j.kv(nullptr, u(g_guard_ma_max[1]));
    j.end_arr();
    j.end_obj();
    j.end_obj();
}

}  // namespace lt::ddp
