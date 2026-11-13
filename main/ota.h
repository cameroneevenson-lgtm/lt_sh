// POST /ota: a raw app image in the body is written to the other slot, set as the boot partition, and the unit
// restarts. Bootloader rollback is on: the new build marks itself valid (mark_valid_once) only once the show is
// drawing and the HTTP server runs; a build that restarts before that is rolled back to the previous slot.
#pragma once

#include "esp_http_server.h"

namespace lt {

class JsonW;

namespace ota {

void log_boot_state();                 // at boot: running slot, its state, the app version
esp_err_t handle_post(httpd_req_t* req);
// Marks the running image valid if it is pending verification (no-op otherwise, and in the never-valid test build,
// which restarts itself instead). Safe to call more than once.
void mark_valid_once();
void status_json(JsonW& j);
// For the task watchdog's record (wdt_note): an upload in progress, and its bytes so far.
bool busy();
unsigned long received();

}  // namespace ota
}  // namespace lt
