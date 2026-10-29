#include "capture.h"

#include <atomic>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "jsonw.h"

namespace lt::capture {

namespace {
const char* TAG = "capture";
// 16 KB = 370 ms of samples: slack for a slow HTTP send before samples are dropped (counted).
constexpr size_t kBufBytes = 16 * 1024;

// Created by begin() and deleted by end(): the 16 KB are heap only while a capture runs.
StreamBufferHandle_t g_sb = nullptr;
std::atomic<bool> g_open{false};
std::atomic<bool> g_in_feed{false};    // the writer is inside feed(): end() waits before deleting the buffer
std::atomic<uint32_t> g_remaining{0};  // samples still to copy into the buffer (analysis task decrements)
std::atomic<uint32_t> g_dropped{0};    // samples that did not fit (this capture)
std::atomic<uint32_t> g_count{0};      // captures started since boot
std::atomic<uint32_t> g_last_samples{0};
}  // namespace

bool init() { return true; }

bool begin(uint32_t n_samples) {
    bool expected = false;
    if (!g_open.compare_exchange_strong(expected, true)) return false;
    g_sb = xStreamBufferCreate(kBufBytes, 1);  // the writer only touches it once g_remaining > 0, set below
    if (g_sb == nullptr) {
        ESP_LOGE(TAG, "no memory for the %u-byte stream buffer", static_cast<unsigned>(kBufBytes));
        g_open = false;
        return false;
    }
    g_dropped = 0;
    g_last_samples = n_samples;
    ++g_count;
    g_remaining.store(n_samples, std::memory_order_release);
    return true;
}

void feed(const int16_t* s, size_t n) {
    g_in_feed.store(true, std::memory_order_seq_cst);
    uint32_t want = g_remaining.load(std::memory_order_seq_cst);
    if (want == 0) {
        g_in_feed.store(false, std::memory_order_release);
        return;
    }
    const size_t take = n < want ? n : want;
    const size_t sent = xStreamBufferSend(g_sb, s, take * sizeof(int16_t), 0) / sizeof(int16_t);
    if (sent < take) g_dropped.fetch_add(static_cast<uint32_t>(take - sent), std::memory_order_relaxed);
    // A drop still counts against the total, so the stream ends on time; the HTTP side pads with zeros.
    // CAS, so an end() from the HTTP side in between (client gone) is not overwritten.
    g_remaining.compare_exchange_strong(want, want - static_cast<uint32_t>(take), std::memory_order_acq_rel);
    g_in_feed.store(false, std::memory_order_release);
}

size_t receive(uint8_t* dst, size_t max_bytes, uint32_t timeout_ms) {
    return xStreamBufferReceive(g_sb, dst, max_bytes, pdMS_TO_TICKS(timeout_ms));
}

bool writer_done() { return g_remaining.load(std::memory_order_acquire) == 0; }

void end() {
    g_remaining.store(0, std::memory_order_seq_cst);
    while (g_in_feed.load(std::memory_order_seq_cst)) vTaskDelay(1);  // a feed() that saw the old count finishes first
    if (g_sb != nullptr) vStreamBufferDelete(g_sb);
    g_sb = nullptr;
    g_open = false;
}

void status_json(JsonW& j) {
    j.obj("capture");
    j.kv("open", g_open.load());
    j.kv("count", static_cast<unsigned long>(g_count.load()));
    j.kv("last_samples", static_cast<unsigned long>(g_last_samples.load()));
    j.kv("last_dropped", static_cast<unsigned long>(g_dropped.load()));
    j.end_obj();
}

}  // namespace lt::capture
