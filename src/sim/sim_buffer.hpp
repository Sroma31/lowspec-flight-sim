#pragma once

#include "../core/types.hpp"
#include "soa_entities.hpp"

struct RenderPlane {
    f32 prev_x, prev_y, prev_z;
    f32 x, y, z;
    f32 prev_yaw, prev_pitch, prev_roll;
    f32 yaw, pitch, roll;
    f32 airspeed, throttle, flaps, gear, fuel;
    f32 ground_h;  // cached terrain height beneath plane
    u8 is_player, on_ground, stalled;
};

struct RenderObstacle {
    f32 x, y, z;
    f32 ground_z;
    f32 yaw, target_roll;
    f32 radius, height;
    u8 type;
    u8 passed;
    u8 is_next;
};

struct RenderCloud {
    f32 prev_x, prev_y;
    f32 x, y, z, scale;
};

struct SimSnapshot {
    u64 tick = 0;
    f32 last_frame_dt = 0.0166667f;
    u32 plane_count = 0;
    u32 obstacle_count = 0;
    u32 cloud_count = 0;

    RenderPlane planes[MAX_PLANES] = {};
    RenderObstacle obstacles[MAX_OBSTACLES] = {};
    RenderCloud clouds[MAX_CLOUDS] = {};

    f32 wind_x = 0.0f;
    f32 wind_y = 0.0f;
    u32 score = 0;
    u32 current_gate_idx = 0;
    u32 gates_cleared = 0;
    u32 combo_multiplier = 1;
    f32 combo_timer = 0.0f;
    char stunt_callout[32] = {};
    f32 stunt_callout_timer = 0.0f;
    char status_msg[64] = {};
};

// Double-buffered render snapshot (Rigs of Rods SimBuffer pattern)
class SimBuffer {
public:
    SimSnapshot& back_buffer() { return buffers_[write_idx_]; }

    void publish() {
        u32 tmp = read_idx_;
        read_idx_ = write_idx_;
        write_idx_ = tmp;
    }

    const SimSnapshot& front_buffer() const { return buffers_[read_idx_]; }

private:
    SimSnapshot buffers_[2] = {};
    u32 read_idx_ = 0;
    u32 write_idx_ = 1;
};