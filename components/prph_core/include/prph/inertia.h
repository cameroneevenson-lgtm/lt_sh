// prph::inertia -- port of prph_strk/inertia.py (the pieces wled_effects uses): a damped spring, a spring on the circle of
// hues, and the rise filter. Header-only, float only, no allocation.
//
// Spring: a damped mass pulled toward a target, x'' = w^2 (target - x) - 2 zeta w x', stepped by its exact solution for a
// target held over the step (stable at any dt, the same motion at 50, 100 and 200 fps). T is the response time,
// w = 2 pi / T. rise_decay: a first-order rise into a first-order decay, exact for any dt too.
#pragma once

#include <cmath>

namespace prph::inertia {

constexpr float kRest = 1e-9f;  // a spring this close to its target, and this slow (per response time), is at rest

constexpr float kTwoPi = 6.28318530717958647692f;

struct Transition {
    float a, b, c, d;  // e1 = a e0 + b v0 and v1 = c e0 + d v0
};

// The exact step of e'' = -w^2 e - 2 zeta w e' over dt (e the distance from a target held over the step, v its rate).
inline Transition transition(float omega, float zeta, float dt) {
    if (dt <= 0.0f) return {1.0f, 0.0f, 0.0f, 1.0f};
    const float w = omega;
    if (std::fabs(zeta - 1.0f) < 1e-9f) {  // critically damped
        const float decay = std::exp(-w * dt);
        return {(1.0f + w * dt) * decay, dt * decay, -w * w * dt * decay, (1.0f - w * dt) * decay};
    }
    if (zeta < 1.0f) {  // underdamped: rings
        const float wd = w * std::sqrt(1.0f - zeta * zeta);
        const float decay = std::exp(-zeta * w * dt);
        const float cs = std::cos(wd * dt), sn = std::sin(wd * dt);
        return {decay * (cs + zeta * w / wd * sn), decay * sn / wd, -decay * w * w / wd * sn,
                decay * (cs - zeta * w / wd * sn)};
    }
    const float root = std::sqrt(zeta * zeta - 1.0f);  // overdamped: two real decays
    const float r1 = -w * (zeta - root), r2 = -w * (zeta + root);
    const float e1 = std::exp(r1 * dt), e2 = std::exp(r2 * dt);
    const float span = r1 - r2;
    return {e2 - r2 * (e1 - e2) / span, (e1 - e2) / span, r2 * e2 - r2 * (r1 * e1 - r2 * e2) / span,
            (r1 * e1 - r2 * e2) / span};
}

// One value on a spring of response time T (seconds) and damping zeta (1: critically damped, no overshoot). Unset (until
// the first step) means the first step() starts at its target, at rest.
class Spring {
public:
    Spring() = default;
    explicit Spring(float T, float zeta = 1.0f) : zeta_(zeta) { set_T(T); }
    Spring(float T, float zeta, float value) : zeta_(zeta), value_(value), started_(true) { set_T(T); }

    float T() const { return T_; }
    void set_T(float T) {
        if (T == T_) return;  // the cached step is for the old T only when it changed
        T_ = T;
        omega_ = kTwoPi / T;
        dt_ = -1.0f;
    }
    bool started() const { return started_; }
    float value() const { return value_; }
    float velocity() const { return velocity_; }

    // The error (distance from the target) dt later, given the error now: moves the velocity too. step() is this on
    // value - target; the shadows' spring calls it with an error it keeps as whole waves plus a part.
    float advance(float e0, float dt) {
        const Transition k = coeffs(dt);
        const float e1 = k.a * e0 + k.b * velocity_;
        const float v1 = k.c * e0 + k.d * velocity_;
        if (std::fabs(e1) < kRest && std::fabs(v1) * T_ < kRest) {  // settled: exactly there, so a resting value never drifts
            velocity_ = 0.0f;
            return 0.0f;
        }
        velocity_ = v1;
        return e1;
    }

    // Moves the value toward `target` for dt seconds (the target held over the step) and returns it.
    float step(float target, float dt) {
        if (!started_) {
            value_ = target;
            velocity_ = 0.0f;
            started_ = true;
            return target;
        }
        if (dt <= 0.0f) return value_;
        value_ = target + advance(value_ - target, dt);
        return value_;
    }

    // step() toward the target the last call gave, over the dt since it, then pull toward `target` from now on: a change
    // heard on this frame starts moving the value from this frame's time, so its response in time is the same at any frame
    // rate.
    float follow(float target, float dt) {
        const float value = step(has_pull_ ? pull_ : target, dt);
        pull_ = target;
        has_pull_ = true;
        return value;
    }

    void kick(float impulse) {
        if (!started_) {
            value_ = 0.0f;
            started_ = true;
        }
        velocity_ += impulse;
    }

protected:
    Transition coeffs(float dt) {
        if (dt != dt_) {  // the draw rate is fixed, so this is nearly always the cached one
            dt_ = dt;
            step_ = transition(omega_, zeta_, dt);
        }
        return step_;
    }

    float T_ = 0.0f;
    float omega_ = 0.0f;
    float zeta_ = 1.0f;
    float value_ = 0.0f;
    float velocity_ = 0.0f;
    bool started_ = false;
    float dt_ = -1.0f;
    Transition step_ = {1.0f, 0.0f, 0.0f, 1.0f};
    bool has_pull_ = false;
    float pull_ = 0.0f;
};

// A Spring whose value is a turn of the wheel (0..1, wrapped): it always moves the short way round to its target.
class CircularSpring : public Spring {
public:
    CircularSpring() = default;
    explicit CircularSpring(float T, float zeta = 1.0f) : Spring(T, zeta) {}

    float step(float target, float dt) {
        target = wrap(target);
        if (!started_) {
            value_ = target;
            velocity_ = 0.0f;
            started_ = true;
            return target;
        }
        if (dt <= 0.0f) return value_;
        const float e0 = wrap(value_ - target + 0.5f) - 0.5f;
        value_ = wrap(target + advance(e0, dt));
        return value_;
    }

private:
    static float wrap(float x) { return x - std::floor(x); }  // Python's x % 1.0
};

// (inflow, level) dt later: inflow' = -inflow / rise_s, level' = inflow / rise_s - level / decay_s, solved exactly.
struct RiseDecay {
    float a = 1.0f, b = 1.0f, carry = 0.0f;  // inflow *= a; level = level * b + (old inflow) * carry
    bool active = false;                     // false: dt <= 0, nothing moves
};

inline RiseDecay rise_decay_coeffs(float dt, float rise_s, float decay_s) {
    RiseDecay r;
    if (dt <= 0.0f) return r;
    r.active = true;
    r.a = std::exp(-dt / rise_s);
    r.b = std::exp(-dt / decay_s);
    r.carry = (std::fabs(decay_s - rise_s) < 1e-12f) ? dt / rise_s * r.b : decay_s / (decay_s - rise_s) * (r.b - r.a);
    return r;
}

// The highest level a unit impulse into the inflow reaches: (rise / decay) ** (rise / (decay - rise)). inertia.peak_gain.
inline float peak_gain(float rise_s, float decay_s) {
    if (std::fabs(decay_s - rise_s) < 1e-12f) return 1.0f / 2.71828182845904523536f;
    return std::pow(rise_s / decay_s, rise_s / (decay_s - rise_s));
}

inline void rise_decay(float& inflow, float& level, const RiseDecay& r) {
    if (!r.active) return;
    level = level * r.b + inflow * r.carry;
    inflow = inflow * r.a;
}

}  // namespace prph::inertia
