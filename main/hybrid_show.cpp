#include "hybrid_show.h"

#include <atomic>
#include <cstring>
#include <new>

#include "arbiter.h"
#include "capture.h"
#include "ddp.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "heapmark.h"
#include "jsonw.h"
#include "leds.h"
#include "mic.h"
#include "prph/buffers.h"
#include "prph/core.h"
#include "sdkconfig.h"
#include "settings.h"
#include "status.h"

namespace lt::hybrid_show {

namespace {
const char* TAG = "hy_show";

constexpr int kAnalyseCore = 0;
constexpr int kDrawCore = 1;
// hy_analyse runs Core::init and Core::restart (TimbreMeter::init alone has a ~5.4 KB frame), then the analysis.
// Measured 2026-10-29 (prph_core 367daea, 150 fps, lit, gate open, after a restart; /status stack_free_min): hy_analyse
// 5,944 B used (the same after init alone: init is the peak), hy_draw 4,632 B. Sized to that + 1.7 / 1.5 KB.
constexpr uint32_t kAnalyseStack = 7680;
constexpr uint32_t kDrawStack = 6144;
// hy_analyse above httpd (5, core 0): a /status render at the same priority was time-sliced against the analysis and
// stretched it by its own length (the 25-30 ms stage maxes, W5 step C). hy_draw stays at 5: core 1's ddp tasks are 6 and 7.
constexpr UBaseType_t kAnalysePriority = 6;
constexpr UBaseType_t kDrawPriority = 5;
constexpr int kMaxHop = 882;        // 441 samples at 50 Hz, 882 at 25
constexpr uint32_t kWaitMs = 2000;  // every park wait times out well under the 5 s task watchdog

// One clock, the mic's: the draws follow the analysis clock (Core stamps analysis j at j / analysis_hz, a count of
// hops). Each analysis, when ready, gives an offset: its wall time minus its show time. The offsets' upper envelope
// (the latest an analysis has been ready lately; it sinks by kEnvelopeSinkUs per analysis, so it follows the mic's ppm
// drift and recovers from a slow patch) maps wall time to show time: draw slot k is due at envelope + kDrawMarginUs +
// k / fps, by when its analysis is ready. Finished analyses wait in a small queue and the draw task pushes each one
// itself, just before the first slot that follows it (Core::push and render on one task, in order), so no slot is
// lost to an analysis that came early, every frame waits the same, and the mic's clock and esp_timer never drift
// apart. An analysis ready more than kStallUs above the envelope is a stall: it does not raise the envelope, and the
// draws hold at the latest analysis meanwhile.
constexpr int64_t kEnvelopeSinkUs = 20;  // per analysis: 1 ms/s at 50 Hz, ~7x the drift of the unit's mic (-36..-140 ppm)
constexpr int64_t kStallUs = 40000;
constexpr int64_t kDrawMarginUs = 2000;  // the queue's lock and a tick of the draw grid
constexpr int kQueue = 3;                // analyses waiting for their slot (60 ms at 50 Hz); past it the oldest drops

// prph::Core in .bss as raw storage, constructed in start(): a static Core object would be constant-initialised into
// .data (its member initialisers), which costs the same RAM again in the image. Core is larger than any free heap block.
// Buffers is allocated once from the heap in start(): the static DRAM segment (dram0_0_seg, 180,736 B on the ESP32) cannot
// hold both, and the heap's largest block (the 0x3FFE0000 bank, ~110 KB, untouched by everything else) takes it whole.
alignas(prph::Core) uint8_t g_core_mem[sizeof(prph::Core)];
prph::Core* g_core = nullptr;
prph::Buffers* g_buf = nullptr;
uint8_t g_grb2[3 * prph::kMaxLeds];
uint8_t* g_grb[2] = {nullptr, g_grb2};  // [0] = g_buf->grb

SemaphoreHandle_t g_lock = nullptr;   // Core's one lock: push + render (draw task) and restart (analysis task)
SemaphoreHandle_t g_qlock = nullptr;  // the queue and the clock below (taken inside g_lock, never the other way)
SemaphoreHandle_t g_init_done = nullptr;
prph::Config g_cfg;                   // what start() hands the analysis task's Core::init
// Under g_qlock: the run (restart count), the analyses produced since restart, the offset envelope (wall us at show
// time 0), and the queue of finished analyses: g_q_n of them, the oldest analysis index g_q_first at g_q[g_q_head].
uint32_t g_gen = 0;
int64_t g_produced = 0;
int64_t g_offset_us = 0;
prph::Features g_q[kQueue];
int g_q_head = 0, g_q_n = 0;
int64_t g_q_first = 0;
std::atomic<uint32_t> g_q_dropped{0};
// The draw task's: analyses pushed into Core since restart (the index of the next one), and the copy it pushes from.
int64_t g_pushed = 0;
prph::Features g_pop;
std::atomic<int64_t> g_t0_us{0};      // wall time of the latest restart()
std::atomic<int32_t> g_lag_us{0};     // the envelope minus the restart time: how late a push lands after its show time
std::atomic<uint32_t> g_stalls{0};
std::atomic<uint32_t> g_runs{0};      // IDLE_SHOW starts
std::atomic<bool> g_analysing{false}, g_drawing{false};
std::atomic<bool> g_gate_open{false};
std::atomic<float> g_gate_db{0.0f};
std::atomic<uint32_t> g_gate_opens{0};
TaskHandle_t g_analyse_task = nullptr, g_draw_task = nullptr;
std::atomic<bool> g_init_ok{false};

// Per-task timing: last, mean over the last window, max since this IDLE_SHOW started.
struct Timing {
    std::atomic<uint32_t> last{0}, max{0}, mean{0}, frames{0};
    uint64_t acc = 0;
    uint32_t n = 0;
    void reset() {
        max = 0;
        acc = 0;
        n = 0;
    }
    void add(uint32_t us, uint32_t per_window) {
        last.store(us, std::memory_order_relaxed);
        if (us > max.load(std::memory_order_relaxed)) max.store(us, std::memory_order_relaxed);
        acc += us;
        if (++n >= per_window) {
            mean.store(static_cast<uint32_t>(acc / n), std::memory_order_relaxed);
            acc = 0;
            n = 0;
        }
        frames.fetch_add(1, std::memory_order_relaxed);
    }
    void json(JsonW& j, const char* key) const {
        j.obj(key);
        j.kv("last", static_cast<unsigned long>(last.load()));
        j.kv("avg", static_cast<unsigned long>(mean.load()));
        j.kv("max", static_cast<unsigned long>(max.load()));
        j.kv("frames", static_cast<unsigned long>(frames.load()));
        j.end_obj();
    }
};
Timing g_t_analyse, g_t_draw;
// Per-stage timing of prph::Core (Core::profile(), in esp_timer microseconds): the analysis task copies each stage's
// last into these after every analyse and keeps the 1 s mean and the max since IDLE_SHOW started (or POST /profile/reset);
// httpd reads them. Two extra rows hold the per-analysis sum of the feed stages and of the analyse stages.
constexpr int kProfFeedSum = prph::kStageCount;
constexpr int kProfAnalyseSum = prph::kStageCount + 1;
constexpr int kProfRows = prph::kStageCount + 2;
Timing g_t_stage[kProfRows];
// auto_gain (home build), published by the analysis task after each analysis for /status (httpd reads them cross-task)
std::atomic<float> g_gain_now{0.0f};    // the bank's gain now: the base x the learned offset
std::atomic<float> g_ag_offset{0.0f};   // the learned offset, dB
std::atomic<float> g_ag_median{0.0f};   // the music's tracked median as the base gain gives it, dB
std::atomic<float> g_ag_learned{0.0f};  // seconds of music heard since boot
std::atomic<bool> g_prof_reset{false};  // POST /profile/reset: honoured by the analysis task, which owns the Timings
std::atomic<uint32_t> g_draw_late{0};     // iterations that overran the period (the next wake was already due)
std::atomic<uint32_t> g_draw_skipped{0};  // show-time slots never drawn (the clock moved on by more than one)
std::atomic<uint32_t> g_draw_waited{0};   // wakes whose due slot was past the latest analysis's (clamped to it)
std::atomic<uint32_t> g_draw_held{0};     // wakes with no new slot (the analysis clock had not moved on): no frame sent
std::atomic<uint32_t> g_fps{0};           // frames put on the wire in the last full second

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
// Event recorder: an analysis over kAnalysisSpikeUs, or a draw iteration over g_draw_spike_us (the wake period: a late
// one), is logged with what else ran on its core meanwhile (the run-time counters of every task that can run there, read with vTaskGetInfo before
// and after: about 2 us a task), so interference (another task's delta) and the task's own work (its run time equals the
// wall time) tell apart. An analysis event names the three stages furthest over their running (last second's) average;
// a draw event carries the iteration's segments (lock, begin, render incl. push, end = the transmit wait) and the content
// it rendered (events, echoes, mood, hit). The last kEvents of each kind stay (/status hybrid.show.events) with
// counts by kind and cause, and per stage how often it ran over twice its average in any analysis. No heap: the task
// snapshot comes from status.cpp's static array.
constexpr uint32_t kAnalysisSpikeUs = 15000;
std::atomic<uint32_t> g_draw_spike_us{10000};  // set by draw_task: 10 ms at 100 fps, 6 ms at 150
constexpr int kEvTasks = 10;
constexpr int kEvents = 8;  // per kind (16 cost 3 KB of heap; the 10-minute run on 9f9a82c had min_free 11.2 KB)
constexpr int kEvTop = 4;
constexpr int kEvStages = 3;

struct EvTask {
    TaskHandle_t h;
    char name[configMAX_TASK_NAME_LEN];
    uint64_t before;
};
struct TaskSet {
    EvTask t[kEvTasks];
    int n = 0;
    int core = 0;
};
TaskSet g_ts0, g_ts1;  // the tasks that may run on core 0 (around an analysis) and on core 1 (around a draw iteration)

struct Event {
    uint32_t at_ms, wall_us, own_us, others_us;  // own = wall minus every other task's run time in the window
    int8_t stage[kEvStages];                     // analysis: stages by excess over their average (-1 = none)
    uint32_t stage_us[kEvStages], stage_avg[kEvStages];
    uint32_t seg[4];                                             // draw: lock, begin, render, end
    int16_t n_events, n_echoes, mood_c, hit_c;  // draw: the content, x100 for the floats
    int n;
    int idx[kEvTop];
    uint32_t us[kEvTop];
};
struct EventRing {  // the owning task writes, httpd reads (a torn read is tolerable here)
    Event ev[kEvents];
    std::atomic<uint32_t> count{0}, preempted{0};
};
EventRing g_ev_ana, g_ev_draw;
std::atomic<uint32_t> g_ev_stage_over[prph::kStageCount];  // analyses (all of them) with the stage over 2x its average

void ev_tasks_init(TaskSet& ts, int core) {  // the tasks that exist and may run on this core (pinned there or unpinned)
    ts.n = 0;
    ts.core = core;
    status::visit_tasks(
        [](void* ctx, void* handle, const char* name, int task_core) {
            TaskSet& t = *static_cast<TaskSet*>(ctx);
            if (t.n >= kEvTasks || (task_core != t.core && task_core != -1)) return;
            t.t[t.n].h = static_cast<TaskHandle_t>(handle);
            strncpy(t.t[t.n].name, name, sizeof(t.t[t.n].name) - 1);
            t.t[t.n].name[sizeof(t.t[t.n].name) - 1] = 0;
            ++t.n;
        },
        &ts);
}

uint64_t task_run_us(TaskHandle_t h) {
    TaskStatus_t ts;
    vTaskGetInfo(h, &ts, pdFALSE, eInvalid);
    return ts.ulRunTimeCounter;
}

void ev_before(TaskSet& ts) {
    for (int i = 0; i < ts.n; ++i) ts.t[i].before = task_run_us(ts.t[i].h);
}

// The other tasks' run time in the window into ev (the kEvTop largest, sorted), others_us for all of them but IDLE, and
// own_us = wall minus every other task's time (a task's own counter only advances at a context switch, so it reads 0 in a
// window it ran through alone). Returns whether the window counts as preempted: others at least 2 ms or a fifth of it.
bool ev_tasks(const TaskSet& ts, TaskHandle_t self, Event& ev) {
    ev.n = 0;
    ev.others_us = 0;
    uint32_t all = 0;
    for (int i = 0; i < ts.n; ++i) {
        if (ts.t[i].h == self) continue;
        const uint32_t d = static_cast<uint32_t>(task_run_us(ts.t[i].h) - ts.t[i].before);
        all += d;
        if (d < 50) continue;
        if (strncmp(ts.t[i].name, "IDLE", 4) != 0) ev.others_us += d;
        int k = ev.n < kEvTop ? ev.n++ : kEvTop - 1;
        if (k == kEvTop - 1 && ev.n == kEvTop && ev.us[k] >= d) continue;
        while (k > 0 && ev.us[k - 1] < d) {
            ev.us[k] = ev.us[k - 1];
            ev.idx[k] = ev.idx[k - 1];
            --k;
        }
        ev.us[k] = d;
        ev.idx[k] = i;
    }
    ev.own_us = all < ev.wall_us ? ev.wall_us - all : 0;
    return ev.others_us >= 2000 || ev.others_us * 5 >= ev.wall_us;
}

void ev_push(EventRing& r, const Event& ev, bool preempted) {
    const uint32_t c = r.count.load(std::memory_order_relaxed);
    r.ev[c % kEvents] = ev;
    if (preempted) r.preempted.fetch_add(1, std::memory_order_relaxed);
    r.count.store(c + 1, std::memory_order_release);
}

// After every analysis: the per-stage over-2x counts, and an event if the analysis took over kAnalysisSpikeUs.
void ev_analysis(uint32_t wall_us, const prph::Profile& pr) {
    Event ev = {};
    for (int st = 0; st < prph::kStageCount; ++st) {
        if (st == prph::kStFeedTotal || st == prph::kStAnalyseTotal) continue;
        const uint32_t v = static_cast<uint32_t>(pr.stage[st].last);
        const uint32_t avg = g_t_stage[st].mean.load(std::memory_order_relaxed);
        if (avg > 0 && v > 2 * avg && v >= 500) g_ev_stage_over[st].fetch_add(1, std::memory_order_relaxed);
    }
    if (wall_us < kAnalysisSpikeUs) return;
    ev.at_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
    ev.wall_us = wall_us;
    for (int k = 0; k < kEvStages; ++k) ev.stage[k] = -1;
    for (int st = 0; st < prph::kStageCount; ++st) {  // the kEvStages stages furthest over their average, sorted
        if (st == prph::kStFeedTotal || st == prph::kStAnalyseTotal) continue;
        const uint32_t v = static_cast<uint32_t>(pr.stage[st].last);
        const uint32_t avg = g_t_stage[st].mean.load(std::memory_order_relaxed);
        const int32_t excess = static_cast<int32_t>(v) - static_cast<int32_t>(avg);
        int k = kEvStages - 1;
        if (ev.stage[k] >= 0 && static_cast<int32_t>(ev.stage_us[k]) - static_cast<int32_t>(ev.stage_avg[k]) >= excess) continue;
        while (k > 0 && (ev.stage[k - 1] < 0 || static_cast<int32_t>(ev.stage_us[k - 1]) - static_cast<int32_t>(ev.stage_avg[k - 1]) < excess)) {
            ev.stage[k] = ev.stage[k - 1];
            ev.stage_us[k] = ev.stage_us[k - 1];
            ev.stage_avg[k] = ev.stage_avg[k - 1];
            --k;
        }
        ev.stage[k] = static_cast<int8_t>(st);
        ev.stage_us[k] = v;
        ev.stage_avg[k] = avg;
    }
    ev_push(g_ev_ana, ev, ev_tasks(g_ts0, g_analyse_task, ev));
}

// After a draw iteration over g_draw_spike_us: its segments, the content it rendered, and what else ran on core 1.
void ev_draw(uint32_t wall_us, const uint32_t seg[4], const prph::Features& f) {
    Event ev = {};
    ev.at_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
    ev.wall_us = wall_us;
    for (int k = 0; k < 4; ++k) ev.seg[k] = seg[k];
    ev.n_events = static_cast<int16_t>(f.n_events);
    ev.n_echoes = static_cast<int16_t>(f.n_echoes);
    ev.mood_c = static_cast<int16_t>(f.mood * 100.0f);
    ev.hit_c = static_cast<int16_t>(f.hit * 100.0f);
    ev_push(g_ev_draw, ev, ev_tasks(g_ts1, g_draw_task, ev));
}

void events_json(JsonW& j) {
    j.obj("events");
    j.kv("analysis_over_us", static_cast<unsigned long>(kAnalysisSpikeUs));
    j.kv("draw_over_us", static_cast<unsigned long>(g_draw_spike_us.load()));
    j.kv("analysis", static_cast<unsigned long>(g_ev_ana.count.load()));
    j.kv("analysis_preempted", static_cast<unsigned long>(g_ev_ana.preempted.load()));
    j.kv("draw", static_cast<unsigned long>(g_ev_draw.count.load()));
    j.kv("draw_preempted", static_cast<unsigned long>(g_ev_draw.preempted.load()));
    j.obj("stage_over_2x_avg");
    for (int st = 0; st < prph::kStageCount; ++st) {
        const unsigned long n = g_ev_stage_over[st].load();
        if (n) j.kv(prph::Core::stage_name(st), n);
    }
    j.end_obj();
    for (int kind = 0; kind < 2; ++kind) {
        const EventRing& r = kind == 0 ? g_ev_ana : g_ev_draw;
        const TaskSet& ts = kind == 0 ? g_ts0 : g_ts1;
        const uint32_t c = r.count.load(std::memory_order_acquire);
        j.arr(kind == 0 ? "last_analysis" : "last_draw");  // newest first
        for (uint32_t k = 0; k < kEvents && k < c; ++k) {
            const Event& ev = r.ev[(c - 1 - k) % kEvents];
            j.obj();
            j.kv("at_ms", static_cast<unsigned long>(ev.at_ms));
            j.kv("wall", static_cast<unsigned long>(ev.wall_us));
            j.kv("own", static_cast<unsigned long>(ev.own_us));
            j.kv("others", static_cast<unsigned long>(ev.others_us));
            if (kind == 0) {
                j.arr("st");  // [name, us, avg]
                for (int i = 0; i < kEvStages; ++i) {
                    if (ev.stage[i] < 0) continue;
                    j.arr();
                    j.kv(nullptr, prph::Core::stage_name(ev.stage[i]));
                    j.kv(nullptr, static_cast<unsigned long>(ev.stage_us[i]));
                    j.kv(nullptr, static_cast<unsigned long>(ev.stage_avg[i]));
                    j.end_arr();
                }
                j.end_arr();
            } else {
                j.arr("seg");
                for (int i = 0; i < 4; ++i) j.kv(nullptr, static_cast<unsigned long>(ev.seg[i]));
                j.end_arr();
                j.kv("events", static_cast<int>(ev.n_events));
                j.kv("echoes", static_cast<int>(ev.n_echoes));
                j.kvf("mood", ev.mood_c * 0.01f, 2);
                j.kvf("hit", ev.hit_c * 0.01f, 2);
            }
            j.obj("ran");
            for (int i = 0; i < ev.n; ++i) {
                if (ev.idx[i] >= 0 && ev.idx[i] < ts.n) j.kv(ts.t[ev.idx[i]].name, static_cast<unsigned long>(ev.us[i]));
            }
            j.end_obj();
            j.end_obj();
        }
        j.end_arr();
    }
    j.end_obj();
}
#endif

// ---- analysis task (core 0) ------------------------------------------------------------------------------
int16_t g_raw[kMaxHop];
float g_samples[kMaxHop];
prph::Features g_out;

void analyse_task(void*) {
    // Core::init here, not on the 4 KB main task: its restart() alone needs more stack than that.
    prph::Core& core = *g_core;
    g_init_ok = core.init(g_cfg, *g_buf);
    xSemaphoreGive(g_init_done);
    if (!g_init_ok) {
        vTaskDelete(nullptr);
        return;
    }
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    const size_t hop = static_cast<size_t>(core.hop());
    const int hz = core.config().analysis_hz;
    const int64_t analysis_us = 1000000 / hz;
    const TickType_t period = pdMS_TO_TICKS(1000 / hz);
    ESP_LOGI(TAG, "analysis: %d Hz, hop %u samples, core %d (parked until IDLE_SHOW)", hz, static_cast<unsigned>(hop),
             xPortGetCoreID());
    for (;;) {
        // Parked: no mic, no CPU. The wait times out so the watchdog is fed.
        while (!arbiter::wait_show(kWaitMs)) esp_task_wdt_reset();
        // A fresh show: under the lock, so the draw task is not inside push or render; it sees the new generation.
        xSemaphoreTake(g_lock, portMAX_DELAY);
        core.restart();
        g_pushed = 0;
        xSemaphoreTake(g_qlock, portMAX_DELAY);
        g_t0_us.store(esp_timer_get_time(), std::memory_order_relaxed);
        ++g_gen;
        g_produced = 0;
        g_q_head = g_q_n = 0;
        g_q_first = 0;
        xSemaphoreGive(g_qlock);
        xSemaphoreGive(g_lock);
        const bool mic_ok = mic::start();  // this core: the I2S interrupt lands here
        g_analysing = true;
        g_gate_open = false;
        ESP_LOGI(TAG, "IDLE_SHOW: core restarted, analysis running%s", mic_ok ? "" : " (mic error: silence)");
        g_t_analyse.reset();
        for (Timing& t : g_t_stage) t.reset();
        g_prof_reset = false;
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
        ev_tasks_init(g_ts0, kAnalyseCore);
#endif
        TickType_t wake = xTaskGetTickCount();
        while (arbiter::mode() == arbiter::Mode::IdleShow) {
            size_t got = 0;
            if (mic_ok) {
                got = mic::read(g_raw, hop, 200);  // the I2S read is the pacing
                if (got < hop) mic::note_short_read();
            } else {
                vTaskDelayUntil(&wake, period);
            }
            for (size_t i = got; i < hop; ++i) g_raw[i] = 0;
            capture::feed(g_raw, mic_ok ? got : 0);

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
            ev_before(g_ts0);
#endif
            const int64_t t0 = esp_timer_get_time();
            for (size_t i = 0; i < hop; ++i) g_samples[i] = static_cast<float>(g_raw[i]) * (1.0f / 32768.0f);
            core.feed(g_samples, hop);
            core.analyse(g_out);
            const int64_t ready = esp_timer_get_time();
            {
                const prph::AutoGain& ag = core.auto_gain();
                const float off = core.config().auto_gain ? ag.applied_db() : 0.0f;
                g_gain_now.store(core.config().gain * prph::db_to_gain(off), std::memory_order_relaxed);
                g_ag_offset.store(off, std::memory_order_relaxed);
                g_ag_median.store(ag.median_db(), std::memory_order_relaxed);
                g_ag_learned.store(ag.learned_s(), std::memory_order_relaxed);
            }
            g_t_analyse.add(static_cast<uint32_t>(ready - t0), static_cast<uint32_t>(hz));
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
            ev_analysis(static_cast<uint32_t>(ready - t0), core.profile());
#endif
            if (g_prof_reset.exchange(false)) {
                for (Timing& t : g_t_stage) t.reset();
            }
            {
                const prph::Profile& pr = core.profile();
                int64_t sum_feed = 0, sum_analyse = 0;
                for (int st = 0; st < prph::kStageCount; ++st) {
                    const int64_t v = pr.stage[st].last;
                    g_t_stage[st].add(static_cast<uint32_t>(v), static_cast<uint32_t>(hz));
                    if (st < prph::kStFeedTotal) {
                        sum_feed += v;
                    } else if (st > prph::kStFeedTotal && st < prph::kStAnalyseTotal) {
                        sum_analyse += v;
                    }
                }
                g_t_stage[kProfFeedSum].add(static_cast<uint32_t>(sum_feed), static_cast<uint32_t>(hz));
                g_t_stage[kProfAnalyseSum].add(static_cast<uint32_t>(sum_analyse), static_cast<uint32_t>(hz));
            }
            // This analysis's show time is g_produced / hz (Core counts hops): its offset against the wall clock.
            xSemaphoreTake(g_qlock, portMAX_DELAY);
            const int64_t offset = ready - g_produced * analysis_us;
            if (g_produced == 0) {
                g_offset_us = offset;
            } else if (offset > g_offset_us + kStallUs) {
                g_stalls.fetch_add(1, std::memory_order_relaxed);
                g_offset_us -= kEnvelopeSinkUs;
            } else {
                g_offset_us = offset > g_offset_us - kEnvelopeSinkUs ? offset : g_offset_us - kEnvelopeSinkUs;
            }
            if (g_q_n == kQueue) {  // the draw task has stopped taking them: the oldest drops
                g_q_head = (g_q_head + 1) % kQueue;
                --g_q_n;
                ++g_q_first;
                g_q_dropped.fetch_add(1, std::memory_order_relaxed);
            }
            g_q[(g_q_head + g_q_n) % kQueue] = g_out;
            ++g_q_n;
            ++g_produced;
            g_lag_us.store(static_cast<int32_t>(g_offset_us - g_t0_us.load(std::memory_order_relaxed)),
                           std::memory_order_relaxed);
            xSemaphoreGive(g_qlock);
            const bool open = core.gate_open();
            if (open && !g_gate_open.load(std::memory_order_relaxed)) g_gate_opens.fetch_add(1, std::memory_order_relaxed);
            g_gate_open.store(open, std::memory_order_relaxed);
            g_gate_db.store(core.gate_db(), std::memory_order_relaxed);
            esp_task_wdt_reset();
        }
        mic::stop();
        g_analysing = false;
        ESP_LOGI(TAG, "left IDLE_SHOW: analysis parked, mic stopped");
    }
}

// ---- draw task (core 1) ----------------------------------------------------------------------------------
// The slot due at wall time now_us, rendered into grb, or false (held: no slot newer than k_prev is due yet). Slots are
// k / draw_fps on the analysis clock: wall time maps to it through the envelope (the slot whose time has come: floor).
// First every queued analysis up to slot k's own (k / draws_per_analysis) is pushed, in order; then k is kept within
// the latest pushed analysis's draws [ (pushed - 1) x dpa, pushed x dpa ). now_us is the draw grid's own time (the
// wake, not the moment the code got there), so the slots step by one per wake. Every frame lights one period and a
// refresh after it is drawn: a constant latency, so each frame lights at its own slot's place on the show clock.
bool render_slot(int64_t now_us, uint32_t gen, int64_t& k_prev, uint8_t* grb) {
    prph::Core& core = *g_core;
    const int fps = core.config().draw_fps;
    const int64_t dpa = core.draws_per_analysis();
    bool drawn = false;
    xSemaphoreTake(g_lock, portMAX_DELAY);
    xSemaphoreTake(g_qlock, portMAX_DELAY);
    const bool same = gen == g_gen;
    const bool have_clock = g_produced > 0;
    const int64_t since = now_us - (g_offset_us + kDrawMarginUs);
    xSemaphoreGive(g_qlock);
    int64_t k = same && have_clock && since >= 0 ? since * fps / 1000000 : -1;  // the latest slot whose time has come
    if (k >= 0) {
        const int64_t need = k / dpa;  // the analysis slot k follows
        for (;;) {
            xSemaphoreTake(g_qlock, portMAX_DELAY);
            const bool take = g_q_n > 0 && g_q_first <= need;
            int64_t idx = 0;
            if (take) {
                g_pop = g_q[g_q_head];
                idx = g_q_first;
                g_q_head = (g_q_head + 1) % kQueue;
                --g_q_n;
                ++g_q_first;
            }
            xSemaphoreGive(g_qlock);
            if (!take) break;
            core.push(g_pop);
            g_pushed = idx + 1;
        }
    }
    if (k >= 0 && g_pushed > 0) {
        const int64_t k_lo = (g_pushed - 1) * dpa, k_hi = g_pushed * dpa - 1;
        if (k > k_hi) g_draw_waited.fetch_add(1, std::memory_order_relaxed);
        k = k < k_lo ? k_lo : (k > k_hi ? k_hi : k);
        if (k > k_prev) {
            if (k_prev >= 0 && k > k_prev + 1) {
                g_draw_skipped.fetch_add(static_cast<uint32_t>(k - k_prev - 1), std::memory_order_relaxed);
            }
            core.render(core.draw_time(k), grb);
            k_prev = k;
            drawn = true;
        }
    }
    xSemaphoreGive(g_lock);
    return drawn;
}

// The wait between two draw iterations. The next wake is one period after this one, on the draw grid. If that time has
// already passed (the iteration overran the period: a late draw), the next wake is the next tick instead, so the task
// always blocks at least until the next tick, every iteration: IDLE1 (which feeds the task watchdog) always gets core 1,
// and the next frame is rendered for the slot due at that wake, not for the one the overrun belonged to (draw_skipped
// counts the slots in between). The absolute grid alone did neither: after an overrun, xTaskDelayUntil kept the old
// grid, so every later call returned at once until the accumulated deficit had been paid back at (period - body) per
// iteration, each rendering a stale slot; with the body near the period that took tens of seconds of core 1 flat out
// (measured 2026-10-29: a 26 s run of 2,611 wakes without a block, IDLE1 at 9 %, task_wdt). Returns whether the task
// actually blocked (false only if the tick advanced between the two reads: counted late as well).
bool wait_next_wake(TickType_t& wake, TickType_t period) {
    const TickType_t now = xTaskGetTickCount();
    TickType_t next = wake + period;
    bool late = static_cast<int32_t>(next - now) <= 0;
    if (late) next = now + 1;
    const bool delayed = xTaskDelayUntil(&wake, next - wake) == pdTRUE;  // wake = next
    if (!delayed) late = true;
    if (late) g_draw_late.fetch_add(1, std::memory_order_relaxed);
    return delayed;
}

void draw_task(void*) {
    xSemaphoreTake(g_init_done, portMAX_DELAY);  // given back below for start()
    xSemaphoreGive(g_init_done);
    if (!g_init_ok) {
        vTaskDelete(nullptr);
        return;
    }
    prph::Core& core = *g_core;
    const int fps = core.config().draw_fps;
    TickType_t period = pdMS_TO_TICKS(1000) / static_cast<TickType_t>(fps);
    if (period < 1) period = 1;
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    // An iteration past the wake period is late (wait_next_wake): the event recorder's draw threshold.
    const uint32_t draw_spike_us = static_cast<uint32_t>(period) * portTICK_PERIOD_MS * 1000u;
    g_draw_spike_us.store(draw_spike_us, std::memory_order_relaxed);
#endif
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
    ESP_LOGI(TAG, "draw: %d fps (period %u ms), %d virtual px -> %d LEDs, core %d (parked until IDLE_SHOW)", fps,
             static_cast<unsigned>(period), core.config().n_virtual, core.n_leds(), xPortGetCoreID());
    for (;;) {
        // Parked until the mode is IDLE_SHOW and the strip is initialised (ddp_led does leds::init).
        while (!arbiter::wait_show(kWaitMs)) esp_task_wdt_reset();
        while (!leds::ready() && arbiter::mode() == arbiter::Mode::IdleShow) {
            esp_task_wdt_reset();
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        g_runs.fetch_add(1, std::memory_order_relaxed);
        g_t_draw.reset();
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
        ev_tasks_init(g_ts1, kDrawCore);
#endif
        g_drawing = true;
        ESP_LOGI(TAG, "IDLE_SHOW: drawing");

        uint32_t gen = 0;
        int64_t k_prev = -1;
        int ready = 0;           // the buffer holding the next frame to send ...
        bool have_ready = false;  // ... if there is one
        TickType_t wake = xTaskGetTickCount();
        const TickType_t wake0 = wake;
        const int64_t wake0_us = esp_timer_get_time();  // the grid's wall time: wake0_us + (wake - wake0) ms
        int64_t sec_start = esp_timer_get_time();
        uint32_t sec_frames = 0;
        while (arbiter::mode() == arbiter::Mode::IdleShow) {
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
            ev_before(g_ts1);
            const int64_t ev_t0 = esp_timer_get_time();
#endif
            xSemaphoreTake(g_lock, portMAX_DELAY);
            const uint32_t now_gen = g_gen;
            xSemaphoreGive(g_lock);
            if (now_gen != gen) {  // a restart: a new show, a new clock
                gen = now_gen;
                k_prev = -1;
                have_ready = false;
            }
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
            const int64_t ev_t1 = esp_timer_get_time();
#endif
            const bool sent = have_ready && leds::begin_as(arbiter::Source::Show, g_grb[ready]);  // strip mutex if true
            // The next frame, rendered while this one is on the wire: it goes out at the next wake.
            const int64_t t0 = esp_timer_get_time();
            const int64_t grid_us = wake0_us + static_cast<int64_t>(wake - wake0) * (1000 / configTICK_RATE_HZ) * 1000;
            const bool drawn = render_slot(grid_us, gen, k_prev, g_grb[ready ^ 1]);
            if (drawn) ddp::current_guard(g_grb[ready ^ 1]);  // the per-output hard cap, as on DDP frames
            const int64_t t1 = esp_timer_get_time();
            if (drawn) {
                g_t_draw.add(static_cast<uint32_t>(t1 - t0), static_cast<uint32_t>(fps));
            } else {
                g_draw_held.fetch_add(1, std::memory_order_relaxed);
            }
            if (sent) {
                leds::end_tx();
                ++sec_frames;
            }
            if (drawn) ready ^= 1;
            have_ready = drawn;
            const int64_t now = esp_timer_get_time();
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
            if (now - ev_t0 >= static_cast<int64_t>(draw_spike_us)) {
                const uint32_t seg[4] = {static_cast<uint32_t>(ev_t1 - ev_t0), static_cast<uint32_t>(t0 - ev_t1),
                                         static_cast<uint32_t>(t1 - t0), static_cast<uint32_t>(now - t1)};
                ev_draw(static_cast<uint32_t>(now - ev_t0), seg, g_pop);
            }
#endif
            if (now - sec_start >= 1000000) {
                g_fps.store(sec_frames, std::memory_order_relaxed);
                sec_frames = 0;
                sec_start = now;
            }
            wait_next_wake(wake, period);
            esp_task_wdt_reset();
        }
        g_drawing = false;
        g_fps.store(0, std::memory_order_relaxed);
        ESP_LOGI(TAG, "left IDLE_SHOW: draw parked");
    }
}

unsigned long stack_free(TaskHandle_t t) {
    return t == nullptr ? 0ul : static_cast<unsigned long>(uxTaskGetStackHighWaterMark(t));
}
}  // namespace

bool start() {
    g_cfg = core_config();
    // Core::init (on the analysis task) constructs Buffers in place: raw storage is enough. Never freed.
    g_buf = static_cast<prph::Buffers*>(heap_caps_malloc(sizeof(prph::Buffers), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (g_buf == nullptr) {
        ESP_LOGE(TAG, "Buffers (%u B) could not be allocated (largest block %u B): no on-device show",
                 static_cast<unsigned>(sizeof(prph::Buffers)),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
        return false;
    }
    g_core = ::new (static_cast<void*>(g_core_mem)) prph::Core();
    g_core->set_clock(esp_timer_get_time);  // per-stage timing; survives init() and restart()
    g_grb[0] = g_buf->grb;
    g_lock = xSemaphoreCreateMutex();
    g_qlock = xSemaphoreCreateMutex();
    g_init_done = xSemaphoreCreateBinary();
    capture::init();
    if (g_lock == nullptr || g_qlock == nullptr || g_init_done == nullptr ||
        xTaskCreatePinnedToCore(analyse_task, "hy_analyse", kAnalyseStack, nullptr, kAnalysePriority, &g_analyse_task,
                                kAnalyseCore) != pdPASS) {
        ESP_LOGE(TAG, "the analysis task could not be created");
        return false;
    }
    xSemaphoreTake(g_init_done, portMAX_DELAY);  // Core::init has run on hy_analyse
    xSemaphoreGive(g_init_done);                 // for the draw task
    if (!g_init_ok) {
        ESP_LOGE(TAG, "Core::init refused the config (analysis %d Hz, draw %d fps, %d virtual, LEDs %d + %d): no show",
                 g_cfg.analysis_hz, g_cfg.draw_fps, g_cfg.n_virtual, g_cfg.n_leds[0], g_cfg.n_leds[1]);
        return false;
    }
    if (xTaskCreatePinnedToCore(draw_task, "hy_draw", kDrawStack, nullptr, kDrawPriority, &g_draw_task, kDrawCore) !=
        pdPASS) {
        ESP_LOGE(TAG, "the draw task could not be created");
        return false;
    }
    heap_mark("show");
    ESP_LOGI(TAG, "Core %u B in .bss, Buffers %u B on the heap; draw %d fps, brightness %.3f, silence gate %s",
             static_cast<unsigned>(sizeof(prph::Core)), static_cast<unsigned>(sizeof(prph::Buffers)), g_cfg.draw_fps,
             static_cast<double>(g_cfg.brightness), g_cfg.silence_gate ? "on" : "off");
    return true;
}

void profile_reset() { g_prof_reset.store(true, std::memory_order_relaxed); }

void status_json(JsonW& j) {
    j.obj("show");
    const bool ok = g_init_ok.load();
    j.kv("started", ok);
    if (ok) {
        const prph::Config& c = g_core->config();
        j.kv("analysis_hz", c.analysis_hz);
        j.kv("hop", g_core->hop());
        j.kv("n_virtual", c.n_virtual);
        j.kv("n_leds", g_core->n_leds());
        j.kvf("brightness", c.brightness, 3);
        j.kv("silence_gate", c.silence_gate);
        const float g = g_gain_now.load(std::memory_order_relaxed);
        j.kvf("gain", g > 0.0f ? g : c.gain, 3);  // the bank's gain now (base x the learned offset)
        j.kvf("gain_base", c.gain, 3);
        j.obj("auto_gain");
        j.kv("on", c.auto_gain);
        if (c.auto_gain) {
            j.kvf("target_db", c.auto_gain_target_db, 1);
            j.kvf("offset_db", g_ag_offset.load(std::memory_order_relaxed), 2);
            j.kvf("median_db", g_ag_median.load(std::memory_order_relaxed), 1);
            j.kvf("learned_s", g_ag_learned.load(std::memory_order_relaxed), 0);
        }
        j.end_obj();
    }
    j.kv("runs", static_cast<unsigned long>(g_runs.load()));
    j.kv("analysing", g_analysing.load());
    j.kv("drawing", g_drawing.load());
    j.kv("draw_fps_set", settings().draw_fps);
    j.kv("fps", static_cast<unsigned long>(g_fps.load()));
    g_t_analyse.json(j, "us_analysis");
    g_t_draw.json(j, "us_draw");
    j.kv("draw_late", static_cast<unsigned long>(g_draw_late.load()));
    j.kv("draw_skipped", static_cast<unsigned long>(g_draw_skipped.load()));
    j.kv("draw_held", static_cast<unsigned long>(g_draw_held.load()));
    j.kv("draw_waited", static_cast<unsigned long>(g_draw_waited.load()));
    j.kv("queue_dropped", static_cast<unsigned long>(g_q_dropped.load()));
    j.kvf("push_lag_ms", static_cast<float>(g_lag_us.load()) * 1e-3f, 2);
    j.kv("stalls", static_cast<unsigned long>(g_stalls.load()));
    j.kv("gate_open", g_gate_open.load());
    j.kvf("gate_db", g_gate_db.load(), 1);
    j.kv("gate_opens", static_cast<unsigned long>(g_gate_opens.load()));
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    events_json(j);
#endif
    // Core's stages in microseconds: last, avg over the last second of analyses, max since IDLE_SHOW started (or
    // POST /profile/reset). feed_sum/analyse_sum are the per-analysis sums of the stages; feed_total/analyse_total
    // are the spans' own timings, so total minus sum is time lost to preemption.
    j.obj("stages_us");
    for (int st = 0; st < kProfRows; ++st) {
        const char* name = st < prph::kStageCount ? prph::Core::stage_name(st)
                                                  : (st == kProfFeedSum ? "feed_sum" : "analyse_sum");
        const Timing& t = g_t_stage[st];
        j.obj(name);
        j.kv("last", static_cast<unsigned long>(t.last.load()));
        j.kv("avg", static_cast<unsigned long>(t.mean.load()));
        j.kv("max", static_cast<unsigned long>(t.max.load()));
        j.end_obj();
    }
    j.end_obj();
    j.obj("stack_free_min");  // bytes never used (uxTaskGetStackHighWaterMark)
    j.kv("hy_analyse", stack_free(g_analyse_task));
    j.kv("hy_analyse_size", static_cast<unsigned long>(kAnalyseStack));
    j.kv("hy_draw", stack_free(g_draw_task));
    j.kv("hy_draw_size", static_cast<unsigned long>(kDrawStack));
    j.end_obj();
    j.end_obj();
}

}  // namespace lt::hybrid_show
