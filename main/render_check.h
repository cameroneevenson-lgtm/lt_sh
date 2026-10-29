// The render check: at boot, before the show, render_check_features.h's loud passage (50 draws, 28 ticks, the shadows'
// offsets on) goes through prph::effects::render, which reads its Gaussians from effects.cpp's table (513 floats, linear
// interpolation: docs/RENDER_LUT_PLAN.md 2c in prph_strk). The last frame is compared with render_check_ref.h, the same
// passage rendered on the host with an exact gauss() (std::exp, no table): the largest |difference| of the 864 floats
// against kTolerance 5e-4 (prph_core's effects-test bar after the table; the host's own table-vs-exact gap on this frame
// is 9.1e-5). It catches a wrong table, a broken newlib expf/sinf or a port slip on this FPU; the last draw is timed.
// Console and /status "render_check". The state (about 14 KB) comes from the heap and is freed.
#pragma once

namespace lt {

class JsonW;

namespace render_check {

// Runs the check (about 0.3 s). Returns whether it passed; the results stay for status_json.
bool run();
void status_json(JsonW& j);

}  // namespace render_check
}  // namespace lt
