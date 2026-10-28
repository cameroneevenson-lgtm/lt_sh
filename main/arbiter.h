// The one owner of the LEDs (hybrid build, CONFIG_PRPH_HYBRID; docs/HYBRID_PLAN.md).
//   PC        a non-black DDP frame arrived within kPcHoldUs (2.5 s): the PC's frames are shown, as in the ddp build.
//   IDLE_DARK the PC is idle and idle_show is off: black.
//   IDLE_SHOW the PC is idle and idle_show is on: the on-device show draws.
// The tray's black keep-alives (all-zero frames, ~every 0.5 s when it is dark) are not PC activity: they never
// start PC mode, and in IDLE_SHOW they are not displayed. `idle_show` is the standing choice (NVS); the button
// flips it. The mode is an atomic read by leds::show_as(); transitions are serialised by a mutex.
#pragma once

#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

namespace lt {

class JsonW;

namespace arbiter {

enum class Mode : uint8_t { Pc = 0, IdleDark = 1, IdleShow = 2 };
// Who is asking to write the strip. A Pc-source frame is allowed in PC and IDLE_DARK (in IDLE_DARK it can only
// be black: the DDP path's black frames); a Show-source frame only in IDLE_SHOW.
enum class Source : uint8_t { Pc = 0, Show = 1 };

constexpr int64_t kPcHoldUs = 2'500'000;
constexpr EventBits_t kShowBit = 1;  // set exactly while the mode is IDLE_SHOW

// idle_show: the persisted standing choice (settings().idle_show). Creates the mutex and event group.
void init(bool idle_show);

Mode mode();
const char* mode_name(Mode m);
bool allows(Source s);  // the check leds::show_as makes
bool idle_show();

// ddp_rx, per complete frame: nonblack = the frame's per-output sums were not both zero. A non-black frame
// stamps the PC clock and switches to PC mode at once.
void note_frame(bool nonblack, int64_t now_us);
// ddp_rx, every wake (<= 250 ms): PC mode ends kPcHoldUs after the last non-black frame.
void tick(int64_t now_us);
// The standing choice changed (button task): leaves/enters IDLE_SHOW if the PC is idle.
void set_idle_show(bool on);
// Called (from whichever task made the transition) when the mode becomes IDLE_DARK, so the DDP side can put a
// black frame on the strip. Set once, before the tasks run.
void set_dark_hook(void (*fn)());

// Blocks until the mode is IDLE_SHOW or timeout_ms passes (< 5 s: callers reset the task watchdog).
bool wait_show(uint32_t timeout_ms);

int64_t last_nonblack_us();  // 0 = never
void status_json(JsonW& j);

}  // namespace arbiter
}  // namespace lt
