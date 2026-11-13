#pragma once

#include "../core/types.hpp"
#include "sim_buffer.hpp"
#include "soa_entities.hpp"

class SimWorld {
public:
    PlaneSoA planes;
    RingSoA rings;
    CloudSoA clouds;
    ControlInputs inputs;
    SimBuffer sim_buffer;

    f32 wind_x = 2.5f;
    f32 wind_y = -1.0f;
    u32 score = 0;
    u32 rings_cleared = 0;
    u32 slow_execrate = 4; // 60 Hz / 4 = 15 Hz for AI & weather subsystems
    u64 internal_tick = 0;
    char status_msg[64] = {};

    void init();
    void reset_player();
    void set_inputs(const ControlInputs& in);
    void step(f32 dt);
    void publish_snapshot();

    const SimSnapshot& latest_snapshot() const {
        return sim_buffer.front_buffer();
    }
};

void step_physics_soa(SimWorld& world, f32 dt);
void step_subsystems_slow(SimWorld& world, f32 slow_dt);