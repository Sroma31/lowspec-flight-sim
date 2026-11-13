#pragma once

#include "types.hpp"

class FixedClock {
public:
    explicit FixedClock(f64 tick_hz = 60.0)
        : fixed_dt_(1.0 / tick_hz), accumulator_(0.0), tick_count_(0) {}

    void feed(f64 frame_dt_sec) {
        // Clamp frame spikes to prevent spiral-of-death on low-end CPUs
        if (frame_dt_sec < 0.0) frame_dt_sec = 0.0;
        if (frame_dt_sec > 0.25) frame_dt_sec = 0.25;
        accumulator_ += frame_dt_sec;
    }

    bool step_ready() {
        if (accumulator_ >= fixed_dt_) {
            accumulator_ -= fixed_dt_;
            ++tick_count_;
            return true;
        }
        return false;
    }

    f32 fixed_dt_f32() const { return static_cast<f32>(fixed_dt_); }
    f32 alpha() const { return clampf(static_cast<f32>(accumulator_ / fixed_dt_), 0.0f, 1.0f); }
    f64 remainder_sec() const { return accumulator_; }
    u64 tick_count() const { return tick_count_; }

private:
    f64 fixed_dt_;
    f64 accumulator_;
    u64 tick_count_;
};