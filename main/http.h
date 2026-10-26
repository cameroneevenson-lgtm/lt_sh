// esp_http_server on core 0:
//   GET  /         the endpoint list (text)
//   GET  /status   JSON: firmware, uptime, heap, net, show timing, mic level and rate, curve, settings, bench
//   GET  /capture?s=N   N seconds (1..300) of raw mic samples, int16 LE at 22.05 kHz, chunked
//   POST /ota      raw app image (dist/lt_sh_<ver>.bin) -> the other slot, then restart (ota.h)
// No authentication: trial firmware on a trusted LAN.
#pragma once

namespace lt::http {

bool start();
bool running();

}  // namespace lt::http
