// The task watchdog's report, kept across the reset it causes. The IDF prints which watched tasks missed their reset
// only on the UART console; esp_task_wdt_isr_user_handler (called just before the panic) copies the same report, the
// task running on each core, the uptime and the OTA progress into RTC memory, which a software/panic reset keeps.
// After the reboot: logged once at boot and shown in /status fw.last_wdt.
#pragma once

namespace lt {

class JsonW;

namespace wdt_note {

// At boot, before anything else can trip the watchdog: takes the RTC record (if this boot follows a task_wdt reset)
// into RAM, logs it, and clears it.
void take_at_boot();
// fw.last_wdt: null if this boot did not follow a recorded task watchdog reset.
void status_json(JsonW& j);

}  // namespace wdt_note
}  // namespace lt
