#include "mic.h"

#include <atomic>
#include <cmath>

#include "driver/i2s_pdm.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "jsonw.h"
#include "settings.h"

namespace lt::mic {

namespace {
const char* TAG = "mic";

i2s_chan_handle_t g_rx = nullptr;
std::atomic<bool> g_ok{false};
const char* g_state = "off";
std::atomic<uint32_t> g_overflows{0};
std::atomic<uint32_t> g_short_reads{0};
std::atomic<uint32_t> g_read_errors{0};
std::atomic<uint64_t> g_samples{0};

// Level over ~1 s windows (written by the reader, read by /status; a torn read of two floats is harmless).
struct Level {
    float rms_dbfs = -120.0f;
    float peak_dbfs = -120.0f;
    int max_abs = 0;   // since boot
    float dc = 0.0f;   // mean of the last window, in full-scale units
};
Level g_level;
int64_t g_acc_sq = 0;  // window accumulators (reader only; integer, so no soft-float per sample)
int64_t g_acc_sum = 0;
std::atomic<float> g_block_dbfs{-120.0f};  // RMS of the latest read, for the spike's level bar
int g_win_peak = 0;
uint32_t g_win_n = 0;

// Delivered rate over ~10 s windows against esp_timer.
std::atomic<float> g_rate_hz{0.0f};
int64_t g_rate_t0 = 0;
uint64_t g_rate_n0 = 0;
// The long-run rate since this start(): samples delivered over esp_timer (from the end of the first read), the number to
// read for the mic clock's ppm error against esp_timer (the 10 s window's float is too coarse for it).
std::atomic<int64_t> g_run_t0{0}, g_run_t1{0};
std::atomic<uint64_t> g_run_n{0};
uint64_t g_run_n0 = 0;

bool IRAM_ATTR on_overflow(i2s_chan_handle_t, i2s_event_data_t*, void*) {
    g_overflows.fetch_add(1, std::memory_order_relaxed);
    return false;
}

float to_dbfs(double x) { return x > 1e-12 ? static_cast<float>(20.0 * std::log10(x)) : -120.0f; }

void account(const int16_t* s, size_t n) {
    int64_t sq = 0;
    for (size_t i = 0; i < n; ++i) {
        const int32_t v = s[i];
        const int32_t a = v < 0 ? -v : v;
        if (a > g_win_peak) g_win_peak = a;
        sq += v * v;
        g_acc_sum += v;
    }
    g_acc_sq += sq;
    g_block_dbfs = to_dbfs(std::sqrt(static_cast<double>(sq) / static_cast<double>(n)) / 32768.0);
    g_win_n += static_cast<uint32_t>(n);
    const uint64_t total = g_samples.fetch_add(n, std::memory_order_relaxed) + n;
    if (g_win_n >= kSampleRate) {
        const double fs = 32768.0;
        g_level.rms_dbfs = to_dbfs(std::sqrt(static_cast<double>(g_acc_sq) / g_win_n) / fs);
        g_level.peak_dbfs = to_dbfs(g_win_peak / fs);
        g_level.dc = static_cast<float>(static_cast<double>(g_acc_sum) / g_win_n / fs);
        if (g_win_peak > g_level.max_abs) g_level.max_abs = g_win_peak;
        g_acc_sq = 0;
        g_acc_sum = 0;
        g_win_peak = 0;
        g_win_n = 0;
    }
    const int64_t now = esp_timer_get_time();
    if (g_run_t0.load(std::memory_order_relaxed) == 0) {
        g_run_n0 = total;
        g_run_t0.store(now, std::memory_order_relaxed);
    } else {
        g_run_n.store(total - g_run_n0, std::memory_order_relaxed);
        g_run_t1.store(now, std::memory_order_relaxed);
    }
    if (g_rate_t0 == 0) {
        g_rate_t0 = now;
        g_rate_n0 = total;
    } else if (now - g_rate_t0 >= 10000000) {
        g_rate_hz = static_cast<float>(static_cast<double>(total - g_rate_n0) * 1e6 / static_cast<double>(now - g_rate_t0));
        g_rate_t0 = now;
        g_rate_n0 = total;
    }
}
}  // namespace

bool start() {
    if (g_rx != nullptr) {  // the channel exists (created by an earlier start): re-enable it after stop()
        if (g_ok) return true;
        const esp_err_t e = i2s_channel_enable(g_rx);
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "i2s_channel_enable: %s", esp_err_to_name(e));
            g_state = "error";
            return false;
        }
        g_ok = true;
        g_state = "ok";
        ESP_LOGI(TAG, "PDM RX enabled");
        return true;
    }
    const Pins& p = pins();
    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    // WLED reads this mic with 8 x 128-frame DMA buffers. 8 x 256 here (2048 samples, 93 ms) gives the
    // analysis task more slack before an overflow; the latency is unchanged (a read returns as data lands).
    chan.dma_desc_num = 8;
    chan.dma_frame_num = 256;
    esp_err_t err = i2s_new_channel(&chan, nullptr, &g_rx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_new_channel: %s", esp_err_to_name(err));
        g_state = "error";
        return false;
    }
    i2s_pdm_rx_config_t cfg = {
        .clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG(kSampleRate),
        .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {},
    };
    cfg.slot_cfg.slot_mask = settings().mic_right_slot ? I2S_PDM_SLOT_RIGHT : I2S_PDM_SLOT_LEFT;
    cfg.gpio_cfg.clk = static_cast<gpio_num_t>(p.mic_clk);
    cfg.gpio_cfg.din = static_cast<gpio_num_t>(p.mic_data);
    cfg.gpio_cfg.invert_flags.clk_inv = false;
    err = i2s_channel_init_pdm_rx_mode(g_rx, &cfg);
    if (err == ESP_OK) {
        i2s_event_callbacks_t cbs = {};
        cbs.on_recv_q_ovf = on_overflow;
        i2s_channel_register_event_callback(g_rx, &cbs, nullptr);
        err = i2s_channel_enable(g_rx);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PDM RX init/enable: %s", esp_err_to_name(err));
        i2s_del_channel(g_rx);
        g_rx = nullptr;
        g_state = "error";
        return false;
    }
    g_ok = true;
    g_state = "ok";
    ESP_LOGI(TAG, "PDM RX on I2S0: clk GPIO %d, data GPIO %d, %lu Hz, 16-bit mono, %s slot", p.mic_clk, p.mic_data,
             static_cast<unsigned long>(kSampleRate), settings().mic_right_slot ? "right" : "left");
    return true;
}

void stop() {
    if (g_rx == nullptr || !g_ok) return;
    g_ok = false;
    i2s_channel_disable(g_rx);  // keeps the channel: start() only re-enables it
    g_state = "stopped";
    g_level = Level{.rms_dbfs = -120.0f, .peak_dbfs = -120.0f, .max_abs = g_level.max_abs, .dc = 0.0f};
    g_block_dbfs = -120.0f;
    g_acc_sq = 0;
    g_acc_sum = 0;
    g_win_peak = 0;
    g_win_n = 0;
    g_rate_hz = 0.0f;
    g_rate_t0 = 0;  // the rate window restarts with the next start
    g_run_t0 = 0;   // ... and so does the long-run one
    g_run_t1 = 0;
    g_run_n = 0;
    ESP_LOGI(TAG, "PDM RX disabled");
}

bool ok() { return g_ok; }

float block_dbfs() { return g_block_dbfs; }

size_t read(int16_t* dst, size_t n, uint32_t timeout_ms) {
    if (!g_ok) return 0;
    size_t got = 0;
    esp_err_t err = i2s_channel_read(g_rx, dst, n * sizeof(int16_t), &got, timeout_ms);
    if (err != ESP_OK && err != ESP_ERR_TIMEOUT) g_read_errors.fetch_add(1, std::memory_order_relaxed);
    got /= sizeof(int16_t);
    if (got) account(dst, got);
    return got;
}

void note_short_read() { g_short_reads.fetch_add(1, std::memory_order_relaxed); }

void status_json(JsonW& j) {
    j.obj("mic");
    j.kv("state", g_state);
    j.kv("sample_rate", static_cast<unsigned long>(kSampleRate));
    j.kvf("rate_hz", g_rate_hz.load(), 2);  // measured over 10 s; 0 until the first window closes
    j.kvf("rms_dbfs", g_level.rms_dbfs, 1);
    j.kvf("peak_dbfs", g_level.peak_dbfs, 1);
    j.kvf("dc", g_level.dc, 5);
    j.kv("max_abs", g_level.max_abs);
    j.kv("samples", static_cast<unsigned long long>(g_samples.load()));
    {
        const int64_t t0 = g_run_t0.load(), t1 = g_run_t1.load();
        const uint64_t n = g_run_n.load();
        const double secs = t1 > t0 && t0 != 0 ? static_cast<double>(t1 - t0) * 1e-6 : 0.0;
        const double hz = secs > 0.0 ? static_cast<double>(n) / secs : 0.0;
        j.obj("run");  // since the latest start(): samples / esp_timer seconds
        j.kvf("seconds", static_cast<float>(secs), 1);
        j.kv("samples", static_cast<unsigned long long>(n));
        j.kvf("rate_hz", static_cast<float>(hz), 3);
        j.kvf("ppm", secs > 0.0 ? static_cast<float>((hz / kSampleRate - 1.0) * 1e6) : 0.0f, 1);
        j.end_obj();
    }
    j.kv("overflows", static_cast<unsigned long>(g_overflows.load()));
    j.kv("short_reads", static_cast<unsigned long>(g_short_reads.load()));
    j.kv("read_errors", static_cast<unsigned long>(g_read_errors.load()));
    j.end_obj();
}

}  // namespace lt::mic
