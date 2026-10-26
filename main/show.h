// The show's two tasks (plan "Architecture"):
//   prph_analyse (core 0): mic read (the pacing) -> capture tap -> Core::feed/analyse -> seqlock publish
//   prph_draw    (core 1): every 20 ms: seqlock copy -> Interpolator -> Core::render -> output::finish -> LEDs
// Buffers lives in internal RAM, allocated once here. With PRPH_SPIKE the analysis task runs the G1b
// benchmarks first and the draw task shows a test pattern with a mic level bar instead of the stub show.
#pragma once

namespace lt {

class JsonW;

namespace show {

// Allocates Buffers, starts both tasks. false if Buffers could not be allocated (nothing started).
bool start();
// True once the draw task has drawn its first frame after the startup sweep.
bool drawing();
void status_json(JsonW& j);

}  // namespace show
}  // namespace lt
