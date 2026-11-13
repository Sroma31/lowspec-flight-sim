#pragma once

#include "../core/types.hpp"

constexpr u32 MAX_PLANES = 8;
constexpr u32 MAX_RINGS  = 12;
constexpr u32 MAX_CLOUDS = 24;

// Structure-of-Arrays (SoA) entity tables for cache-linear simulation ticks
struct PlaneSoA {
    u32 count = 0;

    SIMD_ALIGN f32 prev_x[MAX_PLANES] = {};
    SIMD_ALIGN f32 prev_y[MAX_PLANES] = {};
    SIMD_ALIGN f32 prev_z[MAX_PLANES] = {};

    SIMD_ALIGN f32 x[MAX_PLANES] = {};
    SIMD_ALIGN f32 y[MAX_PLANES] = {};
    SIMD_ALIGN f32 z[MAX_PLANES] = {};

    SIMD_ALIGN f32 vx[MAX_PLANES] = {};
    SIMD_ALIGN f32 vy[MAX_PLANES] = {};
    SIMD_ALIGN f32 vz[MAX_PLANES] = {};

    SIMD_ALIGN f32 yaw[MAX_PLANES] = {};
    SIMD_ALIGN f32 pitch[MAX_PLANES] = {};
    SIMD_ALIGN f32 roll[MAX_PLANES] = {};

    SIMD_ALIGN f32 airspeed[MAX_PLANES] = {};
    SIMD_ALIGN f32 throttle[MAX_PLANES] = {};
    SIMD_ALIGN f32 flaps[MAX_PLANES] = {};

    SIMD_ALIGN u8 is_player[MAX_PLANES] = {};
    SIMD_ALIGN u8 on_ground[MAX_PLANES] = {};
    SIMD_ALIGN u8 stalled[MAX_PLANES] = {};
    SIMD_ALIGN u8 active[MAX_PLANES] = {};
};

struct RingSoA {
    u32 count = 0;
    SIMD_ALIGN f32 x[MAX_RINGS] = {};
    SIMD_ALIGN f32 y[MAX_RINGS] = {};
    SIMD_ALIGN f32 z[MAX_RINGS] = {};
    SIMD_ALIGN f32 radius[MAX_RINGS] = {};
    SIMD_ALIGN u8 passed[MAX_RINGS] = {};
    SIMD_ALIGN u8 is_next[MAX_RINGS] = {};
};

struct CloudSoA {
    u32 count = 0;
    SIMD_ALIGN f32 prev_x[MAX_CLOUDS] = {};
    SIMD_ALIGN f32 prev_y[MAX_CLOUDS] = {};
    SIMD_ALIGN f32 x[MAX_CLOUDS] = {};
    SIMD_ALIGN f32 y[MAX_CLOUDS] = {};
    SIMD_ALIGN f32 z[MAX_CLOUDS] = {};
    SIMD_ALIGN f32 scale[MAX_CLOUDS] = {};
};

struct ControlInputs {
    f32 pitch_cmd = 0.0f;       // -1 (nose down) to +1 (nose up)
    f32 roll_cmd = 0.0f;        // -1 (bank left) to +1 (bank right)
    f32 throttle_delta = 0.0f;  // -1 to +1
    bool toggle_flaps = false;
    bool reset_flight = false;
};