// The on-device show of the hybrid build (CONFIG_PRPH_HYBRID): two tasks created once at boot and blocked on the
// arbiter's event group unless the mode is IDLE_SHOW.
//   hy_analyse (core 0, prio 5): mic read (the pacing) -> capture tap -> Core::feed/analyse -> seqlock publish.
//                                The mic is started on entering IDLE_SHOW and stopped (channel kept) on leaving.
//   hy_draw    (core 1, prio 5): at draw_fps: seqlock copy -> Interpolator -> Core::render -> output::finish into
//                                one of two grb buffers while the other is on the wire -> leds::begin_as/end_tx.
// PLACEHOLDER: prph_core's analyse/render are still stubs (the port lands in prph_core), so the picture is a
// minimum-level white bar that follows the mic, nothing else. Replace `placeholder_overlay()` when the core is real.
#pragma once

namespace lt {

class JsonW;

namespace hybrid_show {

// Allocates Buffers + the second grb buffer and creates both tasks. false if memory is short (no show; the
// receiver still runs).
bool start();
void status_json(JsonW& j);

}  // namespace hybrid_show
}  // namespace lt
