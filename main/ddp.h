// The DDP receiver (build variant ddp, CONFIG_PRPH_DDP): the PC's finished show over UDP 4048, displayed as it
// arrives. The PC applies gamma, limiter, brightness and dither; the device only reorders RGB to the strip's GRB
// and clamps each output to 1200 mA as a backstop (docs/DDP_RECEIVER_PLAN.md).
//   ddp_rx  (core 1): socket on 4048 -> WLED's packet filters -> RGB->GRB copy into the filling buffer -> on a
//                     complete PUSH: current guard, publish as the ready frame, notify ddp_led. 2.5 s without a
//                     packet -> a black frame.
//   ddp_led (core 1): leds::init, a black frame, mark the image valid; then shows the newest ready frame.
// Three buffers: one transmitting, one ready, one filling. A ready frame replaced before it was shown is dropped.
#pragma once

namespace lt {

class JsonW;

namespace ddp {

// Allocates the three frame buffers and starts both tasks. false if the buffers could not be allocated.
bool start();
void status_json(JsonW& j);

}  // namespace ddp
}  // namespace lt
