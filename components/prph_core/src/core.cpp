#include "prph/core.h"

#include <cmath>

#include "prph/output.h"

namespace prph {

void Core::init(const Config& cfg, Buffers& buf) {
    cfg_ = cfg;
    buf_ = &buf;
    ring_pos_ = 0;
    t_ = 0.0f;
    for (float& v : buf.ring) v = 0.0f;
    for (int i = 0; i < 1024; ++i) {
        buf.window1024[i] = 0.5f - 0.5f * std::cos(6.28318530717958647692f * static_cast<float>(i) / 1024.0f);
    }
    for (int i = 0; i < 2048; ++i) {
        buf.window2048[i] = 0.5f - 0.5f * std::cos(6.28318530717958647692f * static_cast<float>(i) / 2048.0f);
    }
    output::make_gamma_lut(cfg.gamma, buf.gamma_lut);
}

void Core::feed(const float* samples, size_t n) {
    if (buf_ == nullptr) return;
    for (size_t i = 0; i < n; ++i) {
        buf_->ring[ring_pos_] = samples[i] * cfg_.gain;
        ring_pos_ = (ring_pos_ + 1) % static_cast<size_t>(kRingSize);
    }
}

void Core::analyse(float dt, Features& out) {
    t_ += dt;
    out = Features();
    out.t = t_;
}

void Core::render(const Features& f, int n_virtual, bool mirror, float* rgb) const {
    (void)f;
    (void)mirror;
    for (int i = 0; i < n_virtual * 3; ++i) rgb[i] = 0.0f;
}

}  // namespace prph
