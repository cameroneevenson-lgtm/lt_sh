// The two WS2812 outputs as ONE logical strip: LEDs 0..n0-1 on output 1, the next n1 on output 2
// (GPIO 16 and 12 on the reference unit, settings.cpp). RMT TX, one channel and one bytes encoder per output,
// both transmitted together. Call init() from the draw task: the RMT interrupts land on its core (1).
#pragma once

#include <cstdint>

namespace lt {

class JsonW;

namespace leds {

bool init();
// grb: n_leds_total() x 3 bytes, wire order. Starts both outputs, waits for both (~4.3 ms for 144 LEDs).
// The buffer must stay untouched until this returns. false on a driver error (counted).
bool show(const uint8_t* grb);
void status_json(JsonW& j);

}  // namespace leds
}  // namespace lt
