// prph::Core -- the analysis + render spine, in the order of WledShow._frame's mono path (plan "Architecture").
// STUB: init/feed/analyse/render run but yield the silent frame; the leaf ports (tasks 6-23) fill them in.
#pragma once

#include <cstddef>

#include "prph/buffers.h"
#include "prph/config.h"
#include "prph/features.h"

namespace prph {

class Core {
public:
    // buf must outlive the Core and is owned by the caller.
    void init(const Config& cfg, Buffers& buf);
    // Append n samples (floats in -1..1) to the ring, times cfg.gain.
    void feed(const float* samples, size_t n);
    // One analysis step of dt seconds; fills out.
    void analyse(float dt, Features& out);
    // Draw one frame into rgb (n_virtual x 3, 0..1). mirror folds the second half onto the first.
    void render(const Features& f, int n_virtual, bool mirror, float* rgb) const;

    float elapsed() const { return t_; }

private:
    Config cfg_;
    Buffers* buf_ = nullptr;
    size_t ring_pos_ = 0;
    float t_ = 0.0f;
};

}  // namespace prph
