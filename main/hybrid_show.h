// The on-device show of the hybrid build (CONFIG_PRPH_HYBRID): prph::Core (the real show, prph_strk's prph_core) in two
// tasks created once at boot and blocked on the arbiter's event group unless the mode is IDLE_SHOW.
//   hy_analyse (core 0, prio 5): Core::init once at boot; on entering IDLE_SHOW, Core::restart() (under the lock) and the
//                                mic on; then per hop of Core::hop() samples (the I2S read is the pacing): capture tap ->
//                                Core::feed -> Core::analyse -> a small queue, with the clock's offset. The mic is
//                                stopped (channel kept) on leaving.
//   hy_draw    (core 1, prio 5): at draw_fps, on the analysis clock: { lock } Core::push of each queued analysis the
//                                due slot follows, Core::render(Core::draw_time(k)) { unlock } into one of two grb
//                                buffers while the other is on the wire -> leds::begin_as/end_tx.
// Core lives in .bss (it is larger than any free heap block); Buffers is allocated once at boot from the heap (see start()).
#pragma once

namespace lt {

class JsonW;

namespace hybrid_show {

// Core::init + the Buffers allocation + both tasks. false if the Config is refused or memory is short (no show; the
// receiver still runs).
bool start();
void status_json(JsonW& j);
// Ask the analysis task to zero the per-stage max and means (POST /profile/reset), after its next analysis.
void profile_reset();
// The mic gain for the show (prph::Core::set_gain), applied by the analysis task before its next hop; a request made
// while the show is parked waits for the next start. From the button (home build).
void request_gain(float gain);

}  // namespace hybrid_show
}  // namespace lt
