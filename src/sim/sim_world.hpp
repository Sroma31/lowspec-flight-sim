#pragma once

#include "../core/types.hpp"
#include "soa_entities.hpp"
#include "sim_buffer.hpp"

struct SimWorld {
    u64 internal_tick       = 0;
    u32 slow_execrate       = 10;
    f32 frame_dt            = 0.0166667f;
    f32 wind_x              = 0.0f;
    f32 wind_y              = 0.0f;
    u32 score               = 0;
    u32 current_gate_idx    = 0;
    u32 gates_cleared       = 0;
    u32 combo_multiplier    = 1;
    f32 combo_timer         = 0.0f;
    bool in_steep_dive      = false;
    f32 dive_start_z        = 0.0f;
    f32 stunt_callout_timer = 0.0f;
    char stunt_callout[32]  = {};
    char status_msg[64]     = {};

    ControlInputs inputs    = {};
    PlaneSoA planes         = {};
    ObstacleSoA obstacles   = {};
    CloudSoA clouds         = {};
    SimBuffer sim_buffer    = {};

    void init();
    void reset_player();
    void set_frame_dt(f32 dt) { frame_dt = dt; }
    void set_inputs(const ControlInputs& in);
    void publish_snapshot();
    const SimSnapshot& latest_snapshot() const { return sim_buffer.front_buffer(); }
    void step(f32 dt);
    void trigger_stunt(const char* name, u32 base_points);
};

void step_physics_soa(SimWorld& world, f32 dt);
void step_subsystems_slow(SimWorld& world, f32 dt);