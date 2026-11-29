#pragma once

#include "../core/types.hpp"
#include "soa_entities.hpp"
#include "sim_buffer.hpp"

struct Vec3f {
    f32 x, y, z;
};

// Player flight-model state that persists between physics ticks.
// Lives inside SimWorld (not in function-local statics) so that every world
// instance is independent, fully reset by reset_player(), and replayable.
struct PlayerFlightState {
    // Edge detection for toggle keys
    bool prev_flaps_key = false;
    bool prev_gear_key  = false;

    bool flaps_deployed = false;
    bool gear_deployed  = true;
    bool crashed        = false;
    bool grounded       = true;
    f32 liftoff_grace_timer = 0.0f;
    f32 max_flight_agl      = 0.0f;

    // Virtual stick state (adapts dynamically between Landing Mode and Stunt Mode)
    f32 stick_roll  = 0.0f;
    f32 stick_pitch = 0.0f;

    // Orthonormal 3D aircraft body basis in Sim world space (+X East, +Y North, +Z Up)
    Vec3f body_fwd   = {1.0f, 0.0f, 0.0f};
    Vec3f body_right = {0.0f, -1.0f, 0.0f};
    Vec3f body_up    = {0.0f, 0.0f, 1.0f};

    // Angular rates (rad/s)
    f32 roll_rate       = 0.0f;
    f32 pitch_rate      = 0.0f;
    f32 yaw_rate        = 0.0f;
    f32 world_turn_rate = 0.0f;

    // Aerobatic maneuver tracking accumulators
    f32 accum_roll          = 0.0f;
    f32 accum_pitch         = 0.0f;
    f32 peak_pitch_abs      = 0.0f;
    f32 min_climb_speed     = 999.0f;
    f32 entry_yaw           = 0.0f;
    f32 entry_z             = 0.0f;
    bool went_inverted      = false;
    bool reached_vertical   = false;
    bool hammerhead_pivoted = false;
    bool stall_turn_active  = false; // currently pivoting in a hammerhead / stall turn
    f32 inverted_hold_sec   = 0.0f;
    f32 knife_hold_sec      = 0.0f;
};

struct SimWorld {
    u64 internal_tick       = 0;
    f64 sim_time_sec        = 0.0;
    u32 slow_execrate       = 10;
    f32 frame_dt            = 0.0166667f;
    f32 wind_x              = 0.0f;
    f32 wind_y              = 0.0f;
    u32 score               = 0;
    f32 score_fraction      = 0.0f; // sub-point remainder of continuous scoring
    u32 tricks_completed    = 0; // aerobatic maneuvers & scored landings
    u32 combo_multiplier    = 1;
    f32 combo_timer         = 0.0f;
    f32 stunt_callout_timer = 0.0f;
    char stunt_callout[32]  = {};
    char status_msg[64]     = {};

    ControlInputs inputs    = {};
    PlayerFlightState flight = {};
    PlaneSoA planes         = {};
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
    void add_continuous_score(f32 points);
};

void step_physics_soa(SimWorld& world, f32 dt);
void step_subsystems_slow(SimWorld& world, f32 dt);
