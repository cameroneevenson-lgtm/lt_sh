// The two WS2812 outputs as ONE logical strip: LEDs 0..n0-1 on output 1, the next n1 on output 2
// (GPIO 16 and 12 on the reference unit, settings.cpp). RMT TX, one channel and one bytes encoder per output,
// both transmitted together. Call init() from the draw task: the RMT interrupts land on its core (1).
#pragma once

#include <cstdint>

#include "arbiter.h"

namespace lt {

class JsonW;

namespace leds {

bool init();
// grb: n_leds_total() x 3 bytes, wire order. Starts both outputs, waits for both (~4.3 ms for 144 LEDs).
// The buffer must stay untouched until this returns. false on a driver error (counted).
bool show(const uint8_t* grb);
// True once init() has run (the strip is powered and the channels exist).
bool ready();

// The arbitrated writers (hybrid build; in other builds the mode is fixed at PC). A mutex serialises the strip:
// a source whose mode is not current transmits nothing and returns false.
// show_as: transmit + wait, whole frame (ddp_led).
bool show_as(arbiter::Source source, const uint8_t* grb);
// begin_as / end_tx: the draw task's split, so the next frame renders while this one is on the wire. begin_as
// returns true with the strip mutex HELD and the frame transmitting; end_tx waits for it and releases the mutex
// (the caller must call it, from the same task). false = nothing sent, mutex not held.
bool begin_as(arbiter::Source source, const uint8_t* grb);
bool end_tx();

void status_json(JsonW& j);

}  // namespace leds
}  // namespace lt
