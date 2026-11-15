#pragma once

#include "../core/types.hpp"

constexpr u32 MAX_PLANES = 8;
constexpr u32 MAX_OBSTACLES = 16;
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

    SIMD_ALIGN f32 prev_yaw[MAX_PLANES] = {};
    SIMD_ALIGN f32 prev_pitch[MAX_PLANES] = {};
    SIMD_ALIGN f32 prev_roll[MAX_PLANES] = {};

    SIMD_ALIGN f32 yaw[MAX_PLANES] = {};
    SIMD_ALIGN f32 pitch[MAX_PLANES] = {};
    SIMD_ALIGN f32 roll[MAX_PLANES] = {};

    SIMD_ALIGN f32 airspeed[MAX_PLANES] = {};
    SIMD_ALIGN f32 throttle[MAX_PLANES] = {};
    SIMD_ALIGN f32 flaps[MAX_PLANES] = {};
    SIMD_ALIGN f32 gear[MAX_PLANES] = {};
    SIMD_ALIGN f32 fuel[MAX_PLANES] = {};

    SIMD_ALIGN u8 is_player[MAX_PLANES] = {};
    SIMD_ALIGN u8 on_ground[MAX_PLANES] = {};
    SIMD_ALIGN u8 stalled[MAX_PLANES] = {};
    SIMD_ALIGN u8 active[MAX_PLANES] = {};
    SIMD_ALIGN f32 ground_h[MAX_PLANES] = {}; // cached terrain height, updated each physics tick
};

enum class ObstacleType : u8 {
    Ring = 0,
    Arch,
    KnifeEdgeGate,
    SlalomPylon,
    HangarTunnel
};

struct ObstacleSoA {
    u32 count = 0;
    SIMD_ALIGN f32 x[MAX_OBSTACLES] = {};
    SIMD_ALIGN f32 y[MAX_OBSTACLES] = {};
    SIMD_ALIGN f32 z[MAX_OBSTACLES] = {};        // Pass-through / collision center height
    SIMD_ALIGN f32 ground_z[MAX_OBSTACLES] = {}; // Terrain/water anchor height at (x, y)
    SIMD_ALIGN f32 yaw[MAX_OBSTACLES] = {};
    SIMD_ALIGN f32 target_roll[MAX_OBSTACLES] = {};
    SIMD_ALIGN f32 radius[MAX_OBSTACLES] = {};
    SIMD_ALIGN f32 height[MAX_OBSTACLES] = {};
    SIMD_ALIGN u8  type[MAX_OBSTACLES] = {};
    SIMD_ALIGN u8  passed[MAX_OBSTACLES] = {};
    SIMD_ALIGN u8  is_next[MAX_OBSTACLES] = {};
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
    bool toggle_gear = false;
    bool reset_flight = false;
};