#include "sim_world.hpp"
#include "../core/terrain.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

struct Vec3 {
    f32 x, y, z;
};

inline Vec3 v_add(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 v_scale(Vec3 a, f32 s) { return {a.x * s, a.y * s, a.z * s}; }
inline f32 v_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 v_cross(Vec3 a, Vec3 b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}
inline Vec3 v_norm(Vec3 a) {
    f32 l = std::sqrt(v_dot(a, a));
    if (l > 1e-7f) return {a.x / l, a.y / l, a.z / l};
    return {1.0f, 0.0f, 0.0f};
}

// Rodrigues' rotation formula around an arbitrary unit axis
inline Vec3 rotate_axis_angle(Vec3 v, Vec3 axis, f32 angle) {
    f32 c = std::cos(angle);
    f32 s = std::sin(angle);
    Vec3 ax_v = v_cross(axis, v);
    f32 dot = v_dot(axis, v);
    return v_add(
        v_add(v_scale(v, c), v_scale(ax_v, s)),
        v_scale(axis, dot * (1.0f - c))
    );
}

// Extract (yaw, pitch, roll) matching GL33Backend::Mat4::rotate_ypr
inline void basis_to_ypr(Vec3 fwd, Vec3 right, Vec3 up, f32& yaw, f32& pitch, f32& roll) {
    // Convert Sim (+X East, +Y North, +Z Up) -> GL (+X East, +Y Up, +Z South)
    f32 fx = fwd.x,   fy = fwd.z,   fz = -fwd.y;
    f32 ux = up.x,    uy = up.z,    uz = -up.y;
    f32 ry = right.z;

    pitch = std::asin(clampf(fy, -1.0f, 1.0f));
    f32 horiz = std::sqrt(fx * fx + fz * fz);
    if (horiz > 1e-3f) {
        yaw = std::atan2(-fz, fx);
    } else {
        yaw = (fy > 0.0f) ? std::atan2(uz, -ux) : std::atan2(-uz, ux);
    }
    roll = std::atan2(ry, uy);
}

inline f32 move_toward(f32 current, f32 target, f32 max_delta) {
    if (std::fabs(target - current) <= max_delta) return target;
    return current + ((target > current) ? max_delta : -max_delta);
}

// Blendable stick response curve:
// gear_factor = 0.0 (Stunt Mode / Gear Up) -> crisp linear-biased response
// gear_factor = 1.0 (Landing/Takeoff Mode / Gear Down) -> soft center expo for fine control
inline f32 shape_stick_mode(f32 s, f32 gear_factor) {
    f32 a = std::fabs(s);
    f32 linear_weight = lerpf(0.72f, 0.28f, gear_factor);
    return s * (linear_weight + (1.0f - linear_weight) * a * a);
}

// Runway 09 + North Tarmac Apron/Ramp (adjacent to Hangar & Control Tower)
inline bool is_on_airfield_ramp(f32 x, f32 y) {
    bool on_runway = (x >= -245.0f && x <= 245.0f && y >= -28.0f && y <= 28.0f);
    bool on_apron  = (x >= -140.0f && x <= 115.0f && y >= 28.0f  && y <= 96.0f);
    return on_runway || on_apron;
}

struct HullSample {
    const char* part_name;
    f32 fwd_off;
    f32 right_off;
    f32 up_off;
};

// 11-point structural collision hull matching the 3D aircraft mesh dimensions
constexpr HullSample AIRFRAME_HULL[] = {
    { "WINGTIP",        -0.35f,  8.75f,  0.46f }, // Right wingtip
    { "WINGTIP",        -0.35f, -8.75f,  0.46f }, // Left wingtip
    { "WING",            0.20f,  4.60f,  0.24f }, // Right mid-wing
    { "WING",            0.20f, -4.60f,  0.24f }, // Left mid-wing
    { "NOSE",            9.10f,  0.00f, -0.05f }, // Propeller spinner / nose
    { "CANOPY",          1.80f,  0.00f,  1.25f }, // Cockpit canopy top
    { "FUSELAGE",        0.50f,  0.00f, -0.55f }, // Lower belly
    { "TAIL FIN",       -8.10f,  0.00f,  2.85f }, // Vertical stabilizer top
    { "TAIL",           -8.60f,  0.00f,  0.20f }, // Rear tail cone
    { "HORIZONTAL TAIL",-7.65f,  3.10f,  0.32f }, // Right elevator tip
    { "HORIZONTAL TAIL",-7.65f, -3.10f,  0.32f }  // Left elevator tip
};

// Tricycle landing gear contact points relative to aircraft center
constexpr HullSample WHEEL_HULL[] = {
    { "LEFT MAIN",  -0.65f, -1.65f, -1.05f },
    { "RIGHT MAIN", -0.65f,  1.65f, -1.05f },
    { "NOSE WHEEL",  3.40f,  0.00f, -1.05f }
};

// Returns minimum vertical clearance (meters) of extended landing gear tires above surface
f32 compute_gear_clearance(Vec3 pos, Vec3 fwd, Vec3 right, Vec3 up, f32 gear_ext, bool& out_over_water) {
    Vec3 center = v_add(pos, v_scale(up, 1.05f));
    f32 min_clear = 9999.0f;
    out_over_water = false;

    for (const HullSample& ws : WHEEL_HULL) {
        Vec3 wp = v_add(
            center,
            v_add(
                v_add(v_scale(fwd, ws.fwd_off), v_scale(right, ws.right_off)),
                v_scale(up, ws.up_off * gear_ext)
            )
        );
        f32 th = terrain_height_at(wp.x, wp.y);
        if (th < -0.5f) {
            out_over_water = true;
            min_clear = std::min(min_clear, wp.z - (-1.5f));
        } else {
            min_clear = std::min(min_clear, wp.z - th);
        }
    }
    return min_clear;
}

// Checks all 11 airframe extremities against terrain, water, hangar shell, and control tower
bool check_airframe_collision(Vec3 pos, Vec3 fwd, Vec3 right, Vec3 up,
                              f32 gear_ext, const char*& out_reason) {
    Vec3 center = v_add(pos, v_scale(up, 1.05f));

    for (const HullSample& hs : AIRFRAME_HULL) {
        Vec3 wp = v_add(
            center,
            v_add(
                v_add(v_scale(fwd, hs.fwd_off), v_scale(right, hs.right_off)),
                v_scale(up, hs.up_off)
            )
        );

        // 1. Terrain & Ocean Surface Check
        f32 th = terrain_height_at(wp.x, wp.y);
        if (th < -0.5f) {
            if (wp.z <= -1.45f) {
                out_reason = "WATER SPLASHDOWN! PRESS [R] TO RESET";
                return true;
            }
        } else {
            if (wp.z <= th - 0.03f) {
                if (std::strstr(hs.part_name, "WING") != nullptr) {
                    out_reason = "WING STRUCK TERRAIN! PRESS [R] TO RESET";
                } else if (std::strstr(hs.part_name, "TAIL") != nullptr) {
                    out_reason = "TAIL STRIKE IMPACT! PRESS [R] TO RESET";
                } else if (gear_ext <= 0.15f) {
                    out_reason = "GEAR-UP BELLY CRASH! PRESS [R] TO RESET";
                } else if (gear_ext < 0.85f) {
                    out_reason = "GEAR IN TRANSIT CRASH! PRESS [R] TO RESET";
                } else {
                    out_reason = "TERRAIN IMPACT! PRESS [R] TO RESET";
                }
                return true;
            }
        }

        // 2. Quonset Barnstormer Hangar Shell Check (x in [-64, -20], y=76, radius=15)
        if (wp.x >= -64.0f && wp.x <= -20.0f && wp.z >= -0.2f && wp.z <= 15.4f) {
            f32 dy = wp.y - 76.0f;
            if (std::fabs(dy) <= 15.4f) {
                f32 rad = std::sqrt(dy * dy + std::max(0.0f, wp.z) * std::max(0.0f, wp.z));
                if (rad >= 14.2f) {
                    out_reason = "HANGAR COLLISION! PRESS [R] TO RESET";
                    return true;
                }
            }
        }

        // 3. Airfield Control Tower Check (x=26, y=72, height=44m)
        f32 tdx = wp.x - 26.0f;
        f32 tdy = wp.y - 72.0f;
        f32 tdist = std::sqrt(tdx * tdx + tdy * tdy);
        if (wp.z <= 28.0f && tdist <= 5.4f) {
            out_reason = "CONTROL TOWER IMPACT! PRESS [R] TO RESET";
            return true;
        }
        if (wp.z > 28.0f && wp.z <= 36.5f && tdist <= 7.8f) {
            out_reason = "CONTROL TOWER IMPACT! PRESS [R] TO RESET";
            return true;
        }
        if (wp.z > 36.5f && wp.z <= 44.0f && tdist <= 2.4f) {
            out_reason = "CONTROL TOWER IMPACT! PRESS [R] TO RESET";
            return true;
        }
    }

    return false;
}

} // namespace

void SimWorld::trigger_stunt(const char* name, u32 base_points) {
    u32 awarded = base_points * combo_multiplier;
    score += awarded;
    gates_cleared++; // tracks total aerobatic tricks & landings completed
    combo_timer = 6.5f;
    combo_multiplier = std::min(combo_multiplier + 1u, 5u);
    std::snprintf(stunt_callout, sizeof(stunt_callout), "%s +%u", name, awarded);
    stunt_callout_timer = 3.0f;
}

void step_physics_soa(SimWorld& world, f32 dt) {
    static bool prev_flaps_key = false;
    static bool flaps_deployed = false;
    static bool prev_gear_key  = false;
    static bool gear_deployed  = true;
    static bool crashed        = false;
    static bool grounded       = true;
    static f32 liftoff_grace_timer = 0.0f;
    static f32 max_flight_agl      = 0.0f;

    // Virtual stick state (adapts dynamically between Landing Mode and Stunt Mode)
    static f32 stick_roll  = 0.0f;
    static f32 stick_pitch = 0.0f;

    // Orthonormal 3D aircraft body basis in Sim world space (+X East, +Y North, +Z Up)
    static Vec3 body_fwd   = {1.0f, 0.0f, 0.0f};
    static Vec3 body_right = {0.0f, -1.0f, 0.0f};
    static Vec3 body_up    = {0.0f, 0.0f, 1.0f};

    // Angular rates (rad/s)
    static f32 roll_rate       = 0.0f;
    static f32 pitch_rate      = 0.0f;
    static f32 yaw_rate        = 0.0f;
    static f32 world_turn_rate = 0.0f;

    // Aerobatic maneuver tracking accumulators
    static f32 accum_roll          = 0.0f;
    static f32 accum_pitch         = 0.0f;
    static f32 peak_pitch_abs      = 0.0f;
    static f32 min_climb_speed     = 999.0f;
    static f32 entry_yaw           = 0.0f;
    static f32 entry_z             = 0.0f;
    static bool went_inverted      = false;
    static bool reached_vertical   = false;
    static bool hammerhead_pivoted = false;
    static f32 inverted_hold_sec   = 0.0f;
    static f32 knife_hold_sec      = 0.0f;

    auto reset_trick_trackers = [&](f32 cur_yaw, f32 cur_z) {
        accum_roll = 0.0f;
        accum_pitch = 0.0f;
        peak_pitch_abs = 0.0f;
        min_climb_speed = 999.0f;
        entry_yaw = cur_yaw;
        entry_z = cur_z;
        went_inverted = false;
        reached_vertical = false;
        hammerhead_pivoted = false;
    };

    if (world.inputs.reset_flight) {
        body_fwd   = {1.0f, 0.0f, 0.0f};
        body_right = {0.0f, -1.0f, 0.0f};
        body_up    = {0.0f, 0.0f, 1.0f};
        stick_roll = 0.0f;
        stick_pitch = 0.0f;
        roll_rate = 0.0f;
        pitch_rate = 0.0f;
        yaw_rate = 0.0f;
        world_turn_rate = 0.0f;
        flaps_deployed = false;
        gear_deployed = true;
        crashed = false;
        grounded = true;
        liftoff_grace_timer = 0.0f;
        max_flight_agl = 0.0f;
        inverted_hold_sec = 0.0f;
        knife_hold_sec = 0.0f;
        reset_trick_trackers(0.0f, 0.0f);
        world.reset_player();
        return;
    }

    PlaneSoA& p = world.planes;

    // Stop the simulation immediately when crashed (until [R] reset)
    if (crashed) {
        for (u32 i = 0; i < p.count; ++i) {
            p.prev_x[i] = p.x[i];
            p.prev_y[i] = p.y[i];
            p.prev_z[i] = p.z[i];
            p.prev_yaw[i] = p.yaw[i];
            p.prev_pitch[i] = p.pitch[i];
            p.prev_roll[i] = p.roll[i];
        }
        p.vx[0] = 0.0f;
        p.vy[0] = 0.0f;
        p.vz[0] = 0.0f;
        p.airspeed[0] = 0.0f;
        p.throttle[0] = 0.0f;
        return;
    }

    // Toggle flaps on rising edge of [F]
    if (world.inputs.toggle_flaps && !prev_flaps_key) {
        flaps_deployed = !flaps_deployed;
    }
    prev_flaps_key = world.inputs.toggle_flaps;

    // Toggle retractable landing gear on rising edge of [G] (squat switch prevents ground retraction)
    if (world.inputs.toggle_gear && !prev_gear_key) {
        if (!grounded) {
            gear_deployed = !gear_deployed;
        }
    }
    prev_gear_key = world.inputs.toggle_gear;

    if (liftoff_grace_timer > 0.0f) {
        liftoff_grace_timer = std::max(0.0f, liftoff_grace_timer - dt);
    }

    // Decay stunt combo and callout timers
    if (world.combo_timer > 0.0f) {
        world.combo_timer -= dt;
        if (world.combo_timer <= 0.0f) {
            world.combo_timer = 0.0f;
            world.combo_multiplier = 1;
        }
    }
    if (world.stunt_callout_timer > 0.0f) {
        world.stunt_callout_timer -= dt;
        if (world.stunt_callout_timer <= 0.0f) {
            world.stunt_callout_timer = 0.0f;
            world.stunt_callout[0] = '\0';
        }
    }

    // Store previous transform for smooth high-Hz render interpolation
    for (u32 i = 0; i < p.count; ++i) {
        p.prev_x[i] = p.x[i];
        p.prev_y[i] = p.y[i];
        p.prev_z[i] = p.z[i];
        p.prev_yaw[i] = p.yaw[i];
        p.prev_pitch[i] = p.pitch[i];
        p.prev_roll[i] = p.roll[i];
    }

    // Integrate AI airshow wingmen smoothly
    for (u32 i = 1; i < p.count; ++i) {
        if (!p.active[i]) continue;
        f32 turn_rate = std::sin(p.roll[i]) * 0.95f * (p.airspeed[i] / 42.0f);
        p.yaw[i] = wrap_angle(p.yaw[i] + turn_rate * dt);
        f32 horiz = p.airspeed[i] * std::cos(p.pitch[i]);
        p.vx[i] = std::cos(p.yaw[i]) * horiz;
        p.vy[i] = std::sin(p.yaw[i]) * horiz;
        p.vz[i] = p.airspeed[i] * std::sin(p.pitch[i]);
        p.x[i] += p.vx[i] * dt;
        p.y[i] += p.vy[i] * dt;
        p.z[i] += p.vz[i] * dt;
    }

    // Query real terrain elevation beneath aircraft
    f32 ground_h = terrain_height_at(p.x[0], p.y[0]);
    p.ground_h[0] = ground_h;
    const bool over_water = (ground_h < -0.5f);
    const f32 surface_h = over_water ? -1.5f : ground_h;

    if (grounded && over_water) {
        grounded = false;
    }

    const bool on_ramp = is_on_airfield_ramp(p.x[0], p.y[0]);

    // 1. Fuel Consumption, Ramp Refueling & Engine Flameout Logic
    bool refueling_now = false;
    if (grounded && on_ramp && p.airspeed[0] < 14.0f) {
        if (p.fuel[0] < 0.999f) {
            p.fuel[0] = std::min(1.0f, p.fuel[0] + 0.35f * dt); // ~2.8s full refill on ramp
            refueling_now = true;
        }
    } else if (!grounded || p.throttle[0] > 0.02f) {
        // ~100s at full throttle, ~180s at half throttle; airborne idle also sips fuel
        f32 burn_rate = (0.0014f + 0.0086f * p.throttle[0]);
        p.fuel[0] = std::max(0.0f, p.fuel[0] - burn_rate * dt);
    }

    const bool has_fuel = (p.fuel[0] > 0.0f);

    // Throttle spool-up / spool-down (cuts to 0 on fuel exhaustion)
    if (has_fuel) {
        f32 target_thr = clampf(p.throttle[0] + world.inputs.throttle_delta * 0.65f * dt, 0.0f, 1.0f);
        p.throttle[0] = move_toward(p.throttle[0], target_thr, 1.1f * dt);
    } else {
        p.throttle[0] = move_toward(p.throttle[0], 0.0f, 1.6f * dt);
    }

    f32 flaps_val = flaps_deployed ? 1.0f : 0.0f;
    p.flaps[0] = move_toward(p.flaps[0], flaps_val, 1.8f * dt);

    f32 gear_val = gear_deployed ? 1.0f : 0.0f;
    p.gear[0] = move_toward(p.gear[0], gear_val, 0.68f * dt); // ~1.45s full transit

    // 2. Dual-Mode Flight Controls:
    //    gear_mode = 1.0 (Gear Down -> Takeoff & Landing Mode: slowed, damped, fine precision)
    //    gear_mode = 0.0 (Gear Up   -> Aerobatic Stunt Mode: fast, snappy, full stunt authority)
    const f32 gear_mode = clampf(p.gear[0], 0.0f, 1.0f);

    const f32 raw_roll  = clampf(world.inputs.roll_cmd,  -1.0f, 1.0f);
    const f32 raw_pitch = clampf(world.inputs.pitch_cmd, -1.0f, 1.0f);

    f32 roll_stick_spd  = (std::fabs(raw_roll)  > 0.05f) ? lerpf(7.5f, 2.15f, gear_mode)
                                                         : lerpf(9.5f, 4.50f, gear_mode);
    f32 pitch_stick_spd = (std::fabs(raw_pitch) > 0.05f) ? lerpf(7.0f, 2.05f, gear_mode)
                                                         : lerpf(9.0f, 4.30f, gear_mode);

    stick_roll  = move_toward(stick_roll,  raw_roll,  roll_stick_spd  * dt);
    stick_pitch = move_toward(stick_pitch, raw_pitch, pitch_stick_spd * dt);

    const f32 roll_input  = shape_stick_mode(stick_roll,  gear_mode);
    const f32 pitch_input = shape_stick_mode(stick_pitch, gear_mode);

    bool is_vertical_climb = (!grounded && body_fwd.z > 0.88f);

    if (grounded) {
        // Tricycle gear rollout & takeoff rotation
        roll_rate = 0.0f;
        world_turn_rate = 0.0f;
        body_up = {0.0f, 0.0f, 1.0f};
        body_fwd.z = clampf(body_fwd.z, 0.0f, 0.20f); // max ~11.5 deg rotation on main wheels
        body_fwd = v_norm(body_fwd);
        body_right = v_norm(v_cross(body_fwd, body_up));
        body_up = v_norm(v_cross(body_right, body_fwd));

        // Elevator pitch authority during takeoff / landing rollout
        f32 rot_factor = clampf((p.airspeed[0] - 18.0f) / 6.0f, 0.0f, 1.0f);
        if (pitch_input > 0.0f && rot_factor > 0.0f && body_fwd.z < 0.20f) {
            f32 target_pitch_rate = pitch_input * 0.78f * rot_factor;
            pitch_rate = lerpf(pitch_rate, target_pitch_rate, clampf(7.5f * dt, 0.0f, 1.0f));
        } else {
            // Nose wheel smoothly settles onto runway as speed bleeds off after landing
            f32 current_pitch = std::asin(clampf(body_fwd.z, 0.0f, 1.0f));
            f32 settle_gain = (pitch_input < 0.0f) ? 1.45f : 0.85f;
            pitch_rate = lerpf(pitch_rate, -settle_gain * current_pitch, clampf(7.5f * dt, 0.0f, 1.0f));
        }

        // Progressive nosewheel steering so centerline corrections stay smooth
        f32 steer_factor = clampf(p.airspeed[0] / 12.0f, 0.0f, 1.0f);
        yaw_rate = lerpf(yaw_rate, -roll_input * 0.56f * steer_factor, clampf(8.0f * dt, 0.0f, 1.0f));
    } else if (is_vertical_climb && p.airspeed[0] < 24.0f) {
        // Hammerhead / Stall Turn: Left/Right pivots around vertical axis at the top of a climb
        f32 target_roll_rate  = roll_input * 1.8f;
        f32 target_pitch_rate = pitch_input * 2.1f;
        f32 target_yaw_rate   = -roll_input * 2.9f;

        roll_rate       = lerpf(roll_rate,  target_roll_rate,  clampf(9.5f * dt, 0.0f, 1.0f));
        pitch_rate      = lerpf(pitch_rate, target_pitch_rate, clampf(9.5f * dt, 0.0f, 1.0f));
        yaw_rate        = lerpf(yaw_rate,   target_yaw_rate,   clampf(8.5f * dt, 0.0f, 1.0f));
        world_turn_rate = lerpf(world_turn_rate, 0.0f, clampf(10.0f * dt, 0.0f, 1.0f));

        if (std::fabs(raw_roll) > 0.25f) {
            hammerhead_pivoted = true;
        }
    } else {
        // Stunt Mode (gear_mode = 0) vs. Landing/Takeoff Mode (gear_mode = 1)
        const f32 stunt_roll_rate    = 4.45f; // ~255 deg/s snappy aileron & barrel rolls
        const f32 landing_roll_rate  = 1.75f; // ~100 deg/s calm approach roll
        const f32 stunt_pitch_rate   = 2.75f; // ~158 deg/s crisp loops & split-S
        const f32 landing_pitch_rate = 1.32f; // ~75 deg/s steady glideslope & flare

        f32 base_roll_rate  = lerpf(stunt_roll_rate,  landing_roll_rate,  gear_mode);
        f32 base_pitch_rate = lerpf(stunt_pitch_rate, landing_pitch_rate, gear_mode);

        // Airflow effectiveness (stunt mode reaches full authority earlier so tricks stay crisp)
        f32 ref_speed      = lerpf(21.0f, 32.0f, gear_mode);
        f32 ctrl_authority = clampf(p.airspeed[0] / ref_speed, 0.30f, 1.30f);

        // Extra gentle damping if flaps are also lowered during landing
        f32 flap_damp = 1.0f - (p.flaps[0] * 0.14f * gear_mode);
        f32 low_alt_roll_scale = (liftoff_grace_timer > 0.0f) ? 0.35f : 1.0f;

        f32 target_roll_rate  = roll_input  * base_roll_rate  * ctrl_authority * flap_damp * low_alt_roll_scale;
        f32 target_pitch_rate = pitch_input * base_pitch_rate * ctrl_authority * flap_damp;

        // Wing-leveling assist: active mainly in Landing Mode (gear down); nearly off in Stunt Mode
        f32 max_bank_assist = lerpf(0.08f, 0.24f, gear_mode);
        f32 min_up_assist   = lerpf(0.996f, 0.970f, gear_mode);
        f32 assist_gain     = lerpf(1.10f, 2.25f, gear_mode);
        if (std::fabs(raw_roll) < 0.05f && body_up.z > min_up_assist && std::fabs(body_right.z) < max_bank_assist) {
            target_roll_rate += body_right.z * assist_gain;
        }

        // Coordinated Bank-to-Turn around World Up
        f32 bank_authority = clampf(body_up.z + 0.35f, -0.35f, 1.0f);
        f32 speed_factor   = clampf(p.airspeed[0] / 36.0f, 0.35f, 1.35f);
        f32 target_world_turn = body_right.z * 1.35f * bank_authority * speed_factor;

        // Angular responsiveness: snappy in Stunt Mode, damped in Landing Mode
        f32 roll_resp  = lerpf(13.5f, 7.2f, gear_mode);
        f32 pitch_resp = lerpf(12.0f, 6.8f, gear_mode);

        roll_rate       = lerpf(roll_rate,       target_roll_rate,  clampf(roll_resp  * dt, 0.0f, 1.0f));
        pitch_rate      = lerpf(pitch_rate,      target_pitch_rate, clampf(pitch_resp * dt, 0.0f, 1.0f));
        yaw_rate        = lerpf(yaw_rate,        0.0f,              clampf(9.0f * dt, 0.0f, 1.0f));
        world_turn_rate = lerpf(world_turn_rate, target_world_turn, clampf(6.5f * dt, 0.0f, 1.0f));
    }

    // Integrate local body rotations around orthonormal axes (gimbal-lock free)
    if (std::fabs(roll_rate) > 1e-5f) {
        body_right = rotate_axis_angle(body_right, body_fwd, roll_rate * dt);
        body_up    = rotate_axis_angle(body_up,    body_fwd, roll_rate * dt);
    }
    if (std::fabs(pitch_rate) > 1e-5f) {
        body_fwd = rotate_axis_angle(body_fwd, body_right, pitch_rate * dt);
        body_up  = rotate_axis_angle(body_up,  body_right, pitch_rate * dt);
    }
    if (std::fabs(yaw_rate) > 1e-5f) {
        body_fwd   = rotate_axis_angle(body_fwd,   body_up, yaw_rate * dt);
        body_right = rotate_axis_angle(body_right, body_up, yaw_rate * dt);
    }
    if (std::fabs(world_turn_rate) > 1e-5f) {
        const Vec3 world_up = {0.0f, 0.0f, 1.0f};
        body_fwd   = rotate_axis_angle(body_fwd,   world_up, world_turn_rate * dt);
        body_right = rotate_axis_angle(body_right, world_up, world_turn_rate * dt);
        body_up    = rotate_axis_angle(body_up,    world_up, world_turn_rate * dt);
    }

    // Re-orthonormalize basis every tick
    body_fwd = v_norm(body_fwd);
    if (grounded) {
        body_up = {0.0f, 0.0f, 1.0f};
        body_fwd.z = clampf(body_fwd.z, 0.0f, 0.20f);
        body_fwd = v_norm(body_fwd);
    }
    body_right = v_norm(v_cross(body_fwd, body_up));
    body_up    = v_norm(v_cross(body_right, body_fwd));

    // Extract Euler angles for rendering & telemetry
    f32 new_yaw = 0.0f, new_pitch = 0.0f, new_roll = 0.0f;
    basis_to_ypr(body_fwd, body_right, body_up, new_yaw, new_pitch, new_roll);

    if (std::fabs(wrap_angle(new_yaw - p.prev_yaw[0])) > PI_F * 0.5f) {
        p.prev_yaw[0]  = new_yaw;
        p.prev_roll[0] = new_roll;
    }
    p.yaw[0]   = new_yaw;
    p.pitch[0] = new_pitch;
    p.roll[0]  = new_roll;

    // 3. Aerobatic Thrust (requires fuel!), Gravity, Gear/Flap Drag & Lift Forces
    const f32 max_thrust = 48.0f;
    const f32 gravity    = 9.81f;
    f32 thrust_acc = has_fuel ? (p.throttle[0] * max_thrust) : 0.0f;

    f32 gravity_along_nose = -gravity * body_fwd.z;
    // Extended gear (+0.0028) and flaps (+0.0024) provide realistic approach drag
    f32 drag_coeff = 0.0036f
                   + p.flaps[0] * 0.0024f
                   + p.gear[0]  * 0.0028f
                   + std::fabs(roll_rate) * 0.0003f;
    f32 drag_acc = drag_coeff * p.airspeed[0] * p.airspeed[0];

    f32 rolling_friction = 0.0f;
    if (grounded) {
        bool wheel_brakes = (world.inputs.throttle_delta < 0.0f && p.throttle[0] <= 0.05f);
        rolling_friction = (on_ramp ? 1.2f : 5.5f) + (wheel_brakes ? 15.0f : 0.0f);
    }

    p.airspeed[0] = std::max(0.0f, p.airspeed[0] + (thrust_acc + gravity_along_nose - drag_acc - rolling_friction) * dt);

    Vec3 vel = v_scale(body_fwd, p.airspeed[0]);
    const f32 liftoff_speed = flaps_deployed ? 23.5f : 26.0f;

    if (grounded) {
        if (p.airspeed[0] >= liftoff_speed && body_fwd.z >= 0.075f) {
            // Clean Liftoff!
            grounded = false;
            liftoff_grace_timer = 0.45f;
            p.vx[0] = vel.x;
            p.vy[0] = vel.y;
            p.vz[0] = std::max(vel.z, 2.8f);
        } else {
            // Roll along runway surface keeping main wheels in contact
            Vec3 horiz_dir = v_norm({body_fwd.x, body_fwd.y, 0.0f});
            p.vx[0] = horiz_dir.x * p.airspeed[0];
            p.vy[0] = horiz_dir.y * p.airspeed[0];
            p.vz[0] = 0.0f;
            p.z[0] = surface_h + std::max(0.0f, body_fwd.z * 0.65f);
        }
    } else {
        f32 lift_ref_speed = flaps_deployed ? 21.0f : 23.5f;
        f32 speed_ratio = clampf(p.airspeed[0] / lift_ref_speed, 0.0f, 1.65f);
        f32 wing_lift = (gravity * speed_ratio) * body_up.z;
        f32 inverted_trim = (body_up.z < -0.5f) ? (gravity * 0.85f * speed_ratio) : 0.0f;
        f32 knife_lift    = std::fabs(body_right.z) * gravity * 0.88f * speed_ratio;
        f32 net_vert_accel = wing_lift + inverted_trim + knife_lift - gravity;

        f32 target_vz = vel.z + net_vert_accel * 0.45f;
        p.vx[0] = vel.x;
        p.vy[0] = vel.y;
        p.vz[0] = lerpf(p.vz[0], target_vz, clampf(6.5f * dt, 0.0f, 1.0f));
    }

    p.stalled[0] = (!grounded && p.airspeed[0] < 16.0f && body_fwd.z < 0.75f) ? 1 : 0;
    p.on_ground[0] = grounded ? 1 : 0;

    Vec3 start_pos = {p.x[0], p.y[0], p.z[0]};
    f32 impact_vz = p.vz[0];

    p.x[0] += p.vx[0] * dt;
    p.y[0] += p.vy[0] * dt;
    p.z[0] += p.vz[0] * dt;

    // 4. Tricycle Landing Gear Touchdown (Priority) & Full Airframe Collision Hull
    f32 new_ground_h = terrain_height_at(p.x[0], p.y[0]);
    p.ground_h[0] = new_ground_h;
    bool new_over_water = (new_ground_h < -0.5f);
    f32 new_surface_h = new_over_water ? -1.5f : new_ground_h;

    if (grounded) {
        p.z[0] = new_surface_h + std::max(0.0f, body_fwd.z * 0.65f);
    }

    // Check Tricycle Wheel Touchdown BEFORE fuselage/tail check when airborne & gear locked down
    if (!grounded && liftoff_grace_timer <= 0.0f && p.gear[0] > 0.85f) {
        bool wheel_water = false;
        f32 wheel_clear = compute_gear_clearance(
            {p.x[0], p.y[0], p.z[0]}, body_fwd, body_right, body_up, p.gear[0], wheel_water
        );

        if (wheel_clear <= 0.02f) {
            if (wheel_water || new_over_water) {
                crashed = true;
                p.vx[0] = 0.0f; p.vy[0] = 0.0f; p.vz[0] = 0.0f;
                p.airspeed[0] = 0.0f; p.throttle[0] = 0.0f;
                std::snprintf(world.status_msg, sizeof(world.status_msg), "WATER SPLASHDOWN! PRESS [R] TO RESET");
                return;
            }

            f32 slope = terrain_slope_at(p.x[0], p.y[0]);
            bool landed_on_ramp = is_on_airfield_ramp(p.x[0], p.y[0]);
            f32 max_sink_rate = landed_on_ramp ? -11.5f : -7.5f;
            bool upright_roll  = (body_up.z > 0.90f); // bank within ~25 deg
            bool safe_flare    = (body_fwd.z >= -0.14f && body_fwd.z <= 0.25f); // -8 deg to +14.5 deg

            if (upright_roll && safe_flare && impact_vz >= max_sink_rate && slope <= 0.22f) {
                // Valid Tricycle Touchdown! Seat main wheels cleanly on surface
                grounded = true;
                p.on_ground[0] = 1;
                gear_deployed = true;
                p.vz[0] = 0.0f;
                body_up = {0.0f, 0.0f, 1.0f};
                body_fwd.z = clampf(body_fwd.z, 0.0f, 0.20f);
                body_fwd = v_norm(body_fwd);
                body_right = v_norm(v_cross(body_fwd, body_up));
                body_up = v_norm(v_cross(body_right, body_fwd));
                p.z[0] = new_surface_h + std::max(0.0f, body_fwd.z * 0.65f);

                // Award landing score if pilot climbed above 25m AGL during flight
                if (max_flight_agl >= 25.0f) {
                    if (landed_on_ramp) {
                        if (impact_vz >= -3.2f) {
                            world.trigger_stunt("GREASER RAMP LANDING", 800);
                        } else {
                            world.trigger_stunt("RAMP LANDING", 450);
                        }
                    } else {
                        world.trigger_stunt("FIELD LANDING (NO FUEL)", 200);
                    }
                }
                max_flight_agl = 0.0f;
                reset_trick_trackers(p.yaw[0], p.z[0]);
            }
        }
    }

    // Sweep midpoint and endpoint across all 11 structural hull points (wings, tail, nose, belly)
    const char* crash_reason = nullptr;
    for (int sub = 1; sub <= 2; ++sub) {
        f32 t = static_cast<f32>(sub) * 0.5f;
        Vec3 test_pos = {
            lerpf(start_pos.x, p.x[0], t),
            lerpf(start_pos.y, p.y[0], t),
            lerpf(start_pos.z, p.z[0], t)
        };
        if (check_airframe_collision(test_pos, body_fwd, body_right, body_up, p.gear[0], crash_reason)) {
            p.x[0] = test_pos.x;
            p.y[0] = test_pos.y;
            p.z[0] = test_pos.z;
            crashed = true;
            p.vx[0] = 0.0f;
            p.vy[0] = 0.0f;
            p.vz[0] = 0.0f;
            p.airspeed[0] = 0.0f;
            p.throttle[0] = 0.0f;
            std::snprintf(world.status_msg, sizeof(world.status_msg), "%s", crash_reason);
            return;
        }
    }

    // 5. Real-Time Freestyle Aerobatic & Approach Mode Telemetry Engine
    f32 agl = std::max(0.0f, p.z[0] - new_surface_h);
    if (!grounded) {
        max_flight_agl = std::max(max_flight_agl, agl);
    }

    i32 fuel_pct = static_cast<i32>(p.fuel[0] * 100.0f + 0.5f);

    if (grounded) {
        inverted_hold_sec = 0.0f;
        knife_hold_sec = 0.0f;
        reset_trick_trackers(p.yaw[0], p.z[0]);

        if (refueling_now) {
            std::snprintf(world.status_msg, sizeof(world.status_msg),
                          "REFUELING ON RAMP: %d%% | HOLD [S] BRAKES", fuel_pct);
        } else if (!has_fuel && !on_ramp) {
            std::snprintf(world.status_msg, sizeof(world.status_msg),
                          "OUT OF FUEL OFF-RAMP! PRESS [R] TO RESET");
        } else if (p.airspeed[0] >= liftoff_speed - 2.0f) {
            std::snprintf(world.status_msg, sizeof(world.status_msg),
                          "TAKEOFF MODE FUEL:%d%% | PULL [DOWN] ROTATE!", fuel_pct);
        } else if (p.airspeed[0] > 3.0f) {
            std::snprintf(world.status_msg, sizeof(world.status_msg),
                          "ROLLING %.0f/%.0fKT FUEL:%d%% | [S] BRAKES",
                          p.airspeed[0] * 1.94f, liftoff_speed * 1.94f, fuel_pct);
        } else {
            std::snprintf(world.status_msg, sizeof(world.status_msg),
                          "RAMP [GEAR:DN] FUEL:%d%% | [W] THR [G] STUNT", fuel_pct);
        }
        return;
    }

    // Accumulate angular rotations while airborne
    accum_roll  += roll_rate * dt;
    accum_pitch += pitch_rate * dt;
    peak_pitch_abs = std::max(peak_pitch_abs, std::fabs(p.pitch[0]));

    if (body_up.z < -0.60f) {
        went_inverted = true;
    }
    if (body_fwd.z > 0.90f) {
        reached_vertical = true;
        min_climb_speed = std::min(min_climb_speed, p.airspeed[0]);
    }

    // Continuous Trick A: Sustained Inverted Flight
    bool is_inverted = (body_up.z < -0.72f && std::fabs(body_fwd.z) < 0.48f);
    if (is_inverted) {
        inverted_hold_sec += dt;
        world.score += static_cast<u32>(110.0f * static_cast<f32>(world.combo_multiplier) * dt);
        if (inverted_hold_sec >= 3.0f) {
            world.trigger_stunt("INVERTED PASS", 400);
            inverted_hold_sec = 0.0f;
        }
    } else {
        inverted_hold_sec = 0.0f;
    }

    // Continuous Trick B: Sustained Knife-Edge Flight (wings 90 deg vertical)
    bool is_knife_edge = (std::fabs(body_right.z) > 0.82f && std::fabs(body_up.z) < 0.35f && std::fabs(body_fwd.z) < 0.48f);
    if (is_knife_edge) {
        knife_hold_sec += dt;
        world.score += static_cast<u32>(95.0f * static_cast<f32>(world.combo_multiplier) * dt);
        if (knife_hold_sec >= 2.5f) {
            world.trigger_stunt("KNIFE-EDGE PASS", 350);
            knife_hold_sec = 0.0f;
        }
    } else {
        knife_hold_sec = 0.0f;
    }

    // Continuous Trick C: Low-Altitude Daredevil Buzzing
    bool low_buzz = (agl < 16.0f && p.airspeed[0] > 24.0f);
    if (low_buzz) {
        u32 rate = is_inverted ? 180u : 75u;
        world.score += static_cast<u32>(static_cast<f32>(rate * world.combo_multiplier) * dt);
    }

    // Barnstormer Quonset Hangar Clean Fly-Through Bonus
    bool in_hangar_y = (std::fabs(p.y[0] - 76.0f) <= 14.2f);
    bool in_hangar_z = (p.z[0] >= 0.0f && p.z[0] <= 14.2f);
    bool inside_x      = (p.x[0] >= -64.0f && p.x[0] <= -20.0f);
    bool prev_inside_x = (p.prev_x[0] >= -64.0f && p.prev_x[0] <= -20.0f);
    if (in_hangar_y && in_hangar_z && prev_inside_x && !inside_x) {
        world.trigger_stunt("BARNSTORMER HANGAR", 600);
    }

    // Check Maneuver Completion when returning to upright, near-level flight
    bool back_upright_level = (body_up.z > 0.78f && std::fabs(body_fwd.z) < 0.42f);
    if (back_upright_level) {
        f32 abs_roll  = std::fabs(accum_roll);
        f32 abs_pitch = std::fabs(accum_pitch);
        f32 heading_change = std::fabs(wrap_angle(p.yaw[0] - entry_yaw));

        if (reached_vertical && hammerhead_pivoted && min_climb_speed < 26.0f && heading_change > 2.0f) {
            world.trigger_stunt("HAMMERHEAD TURN", 650);
            reset_trick_trackers(p.yaw[0], p.z[0]);
        } else if (abs_pitch >= 5.10f && abs_roll < 2.20f) {
            if (accum_pitch > 0.0f) {
                world.trigger_stunt("INSIDE LOOP", 500);
            } else {
                world.trigger_stunt("OUTSIDE LOOP", 750);
            }
            reset_trick_trackers(p.yaw[0], p.z[0]);
        } else if (went_inverted && abs_pitch >= 2.25f && abs_roll >= 2.15f && heading_change >= 2.05f) {
            if (p.z[0] > entry_z + 12.0f) {
                world.trigger_stunt("IMMELMANN TURN", 550);
            } else {
                world.trigger_stunt("SPLIT-S REVERSAL", 550);
            }
            reset_trick_trackers(p.yaw[0], p.z[0]);
        } else if (abs_roll >= 5.30f) {
            i32 full_rolls = static_cast<i32>((abs_roll + 0.85f) / (2.0f * PI_F));
            if (full_rolls >= 3) {
                world.trigger_stunt("TRIPLE ROLL", 1400);
            } else if (full_rolls == 2) {
                world.trigger_stunt("DOUBLE ROLL", 750);
            } else if (peak_pitch_abs > 0.45f) {
                world.trigger_stunt("BARREL ROLL", 450);
            } else {
                world.trigger_stunt("AILERON ROLL", 300);
            }
            reset_trick_trackers(p.yaw[0], p.z[0]);
        } else if (abs_roll < 0.35f && abs_pitch < 0.35f && !went_inverted) {
            entry_yaw = p.yaw[0];
            entry_z   = p.z[0];
            accum_roll  *= 0.90f;
            accum_pitch *= 0.90f;
            peak_pitch_abs *= 0.90f;
        }
    }

    // 6. Live Flight Mode, Fuel Indicator & Approach Guidance Banner (<= 63 chars)
    const char* gear_tag = (p.gear[0] > 0.95f) ? "GEAR:DN"
                         : (p.gear[0] < 0.05f) ? "GEAR:UP"
                                               : "GEAR:TR";

    f32 brg_deg = std::atan2(-p.y[0], -185.0f - p.x[0]) * (180.0f / PI_F);
    if (brg_deg < 0.0f) brg_deg += 360.0f;

    // Critical Fuel Out / Engine Flameout Banner
    if (!has_fuel) {
        if (agl < 45.0f && !gear_deployed) {
            std::snprintf(world.status_msg, sizeof(world.status_msg),
                          "NO FUEL! PRESS [G] GEAR! RAMP HDG %03.0f", brg_deg);
        } else {
            std::snprintf(world.status_msg, sizeof(world.status_msg),
                          "ENGINE OUT - FUEL 0%%! RAMP HDG %03.0f [%s]", brg_deg, gear_tag);
        }
        return;
    }

    bool approach_active = (!is_inverted && !is_knife_edge && agl < 140.0f &&
                           (gear_deployed || (p.throttle[0] < 0.45f && p.vz[0] < -0.5f)));

    if (approach_active) {
        i32 sink_fpm = static_cast<i32>(p.vz[0] * 196.85f);

        // Gear-Up Landing Warning when low & descending
        if (agl < 45.0f && !gear_deployed && p.vz[0] < -0.8f) {
            std::snprintf(world.status_msg, sizeof(world.status_msg),
                          "!! GEAR UP - PRESS [G] !! FUEL:%d%% | %+dFPM", fuel_pct, sink_fpm);
            return;
        }

        // Runway 09 / Ramp Approach & Glideslope Guidance
        f32 dist_to_thresh = -220.0f - p.x[0];
        bool aligned_y = (std::fabs(p.y[0]) < 35.0f);
        bool aligned_hdg = (std::fabs(wrap_angle(p.yaw[0])) < 0.48f); // facing East (~090)

        if (p.x[0] >= -245.0f && p.x[0] <= 210.0f && std::fabs(p.y[0]) < 85.0f && agl < 14.0f) {
            std::snprintf(world.status_msg, sizeof(world.status_msg),
                          "FINAL RAMP [%s] FUEL:%d%% | FLARE [DOWN]", gear_tag, fuel_pct);
        } else if (dist_to_thresh > 40.0f && dist_to_thresh < 1500.0f && aligned_y && aligned_hdg) {
            f32 glide_deg = std::atan2(agl, dist_to_thresh) * (180.0f / PI_F);
            const char* gs_cue = (glide_deg > 6.2f) ? "HIGH"
                               : (glide_deg < 2.4f) ? "LOW"
                                                    : "ON GS";
            std::snprintf(world.status_msg, sizeof(world.status_msg),
                          "FINAL 09 [%s] FUEL:%d%% | %s | %+dFPM",
                          gear_tag, fuel_pct, gs_cue, sink_fpm);
        } else {
            std::snprintf(world.status_msg, sizeof(world.status_msg),
                          "LAND MODE [%s] FUEL:%d%% | RAMP %03.0f | %+d",
                          gear_tag, fuel_pct, brg_deg, sink_fpm);
        }
    } else if (fuel_pct <= 22) {
        std::snprintf(world.status_msg, sizeof(world.status_msg),
                      "LOW FUEL %d%%! LAND ON RAMP (HDG %03.0f) [%s]",
                      fuel_pct, brg_deg, gear_tag);
    } else if (agl < 22.0f && p.vz[0] < -5.5f && !is_inverted) {
        std::snprintf(world.status_msg, sizeof(world.status_msg),
                      "!! TERRAIN PULL UP !! FUEL:%d%% [%s]", fuel_pct, gear_tag);
    } else if (is_inverted && low_buzz) {
        std::snprintf(world.status_msg, sizeof(world.status_msg),
                      "INVERTED DECK BUZZ 2X! FUEL:%d%% [%s]", fuel_pct, gear_tag);
    } else if (is_inverted) {
        std::snprintf(world.status_msg, sizeof(world.status_msg),
                      "INVERTED PASS - HOLD! FUEL:%d%% [%s]", fuel_pct, gear_tag);
    } else if (is_knife_edge) {
        std::snprintf(world.status_msg, sizeof(world.status_msg),
                      "KNIFE-EDGE - HOLD! FUEL:%d%% [%s]", fuel_pct, gear_tag);
    } else if (low_buzz) {
        std::snprintf(world.status_msg, sizeof(world.status_msg),
                      "LOW ALTITUDE BUZZ! FUEL:%d%% [%s]", fuel_pct, gear_tag);
    } else if (body_fwd.z > 0.88f) {
        std::snprintf(world.status_msg, sizeof(world.status_msg),
                      "VERTICAL CLIMB! FUEL:%d%% [%s]", fuel_pct, gear_tag);
    } else {
        std::snprintf(world.status_msg, sizeof(world.status_msg),
                      "STUNT MODE [%s] FUEL:%d%% | [G] LAND MODE", gear_tag, fuel_pct);
    }
}

void SimWorld::reset_player() {
    planes.x[0] = -185.0f;
    planes.y[0] = 0.0f;
    planes.z[0] = 0.0f;
    planes.prev_x[0] = planes.x[0];
    planes.prev_y[0] = planes.y[0];
    planes.prev_z[0] = planes.z[0];
    planes.vx[0] = 0.0f;
    planes.vy[0] = 0.0f;
    planes.vz[0] = 0.0f;
    planes.yaw[0] = 0.0f;
    planes.pitch[0] = 0.0f;
    planes.roll[0] = 0.0f;
    planes.prev_yaw[0] = 0.0f;
    planes.prev_pitch[0] = 0.0f;
    planes.prev_roll[0] = 0.0f;
    planes.airspeed[0] = 0.0f;
    planes.throttle[0] = 0.0f;
    planes.flaps[0] = 0.0f;
    planes.gear[0] = 1.0f;
    planes.fuel[0] = 1.0f;
    planes.on_ground[0] = 1;
    planes.stalled[0] = 0;
    planes.ground_h[0] = 0.0f;

    combo_multiplier = 1;
    combo_timer = 0.0f;
    in_steep_dive = false;
    dive_start_z = 0.0f;
    stunt_callout_timer = 0.0f;
    stunt_callout[0] = '\0';
    current_gate_idx = 0;
    gates_cleared = 0;

    std::snprintf(status_msg, sizeof(status_msg), "RAMP [GEAR:DN] FUEL:100%% | [W] THR [G] STUNT");
}

void SimWorld::init() {
    internal_tick = 0;
    score = 0;
    current_gate_idx = 0;
    gates_cleared = 0;
    combo_multiplier = 1;
    combo_timer = 0.0f;
    in_steep_dive = false;
    dive_start_z = 0.0f;
    stunt_callout_timer = 0.0f;
    stunt_callout[0] = '\0';
    inputs = {};

    planes.count = 4;
    for (u32 i = 0; i < planes.count; ++i) {
        planes.is_player[i] = (i == 0) ? 1 : 0;
        planes.active[i] = 1;
        if (i > 0) {
            f32 angle = (2.0f * PI_F * static_cast<f32>(i)) / static_cast<f32>(planes.count);
            f32 rad = 520.0f + static_cast<f32>(i) * 260.0f;
            planes.x[i] = std::cos(angle) * rad;
            planes.y[i] = std::sin(angle) * rad;
            planes.z[i] = 135.0f + static_cast<f32>(i) * 30.0f;
            planes.prev_x[i] = planes.x[i];
            planes.prev_y[i] = planes.y[i];
            planes.prev_z[i] = planes.z[i];
            planes.yaw[i] = wrap_angle(angle + PI_F * 0.5f);
            planes.pitch[i] = 0.0f;
            planes.roll[i] = 0.16f;
            planes.prev_yaw[i] = planes.yaw[i];
            planes.prev_pitch[i] = 0.0f;
            planes.prev_roll[i] = 0.16f;
            planes.airspeed[i] = 44.0f;
            planes.throttle[i] = 0.72f;
            planes.flaps[i] = 0.0f;
            planes.gear[i] = 0.0f;
            planes.fuel[i] = 1.0f;
            planes.on_ground[i] = 0;
            planes.stalled[i] = 0;
        }
    }

    reset_player();

    // Open sky for freestyle aerobatics
    obstacles.count = 0;

    clouds.count = MAX_CLOUDS;
    for (u32 i = 0; i < clouds.count; ++i) {
        f32 a = static_cast<f32>(i) * 2.39996f;
        f32 r = 320.0f + static_cast<f32>((i * 187) % 2200);
        clouds.x[i] = std::cos(a) * r;
        clouds.y[i] = std::sin(a) * r;
        clouds.z[i] = 165.0f + static_cast<f32>((i * 41) % 150);
        clouds.prev_x[i] = clouds.x[i];
        clouds.prev_y[i] = clouds.y[i];
        clouds.scale[i] = 18.0f + static_cast<f32>(i % 8) * 3.5f;
    }

    publish_snapshot();
}

void SimWorld::set_inputs(const ControlInputs& in) {
    inputs = in;
}

void SimWorld::publish_snapshot() {
    SimSnapshot& out = sim_buffer.back_buffer();
    out.tick = internal_tick;
    out.last_frame_dt = frame_dt;
    out.wind_x = wind_x;
    out.wind_y = wind_y;
    out.score = score;
    out.current_gate_idx = current_gate_idx;
    out.gates_cleared = gates_cleared;
    out.combo_multiplier = combo_multiplier;
    out.combo_timer = combo_timer;
    std::snprintf(out.stunt_callout, sizeof(out.stunt_callout), "%s", stunt_callout);
    out.stunt_callout_timer = stunt_callout_timer;
    out.plane_count = std::min<u32>(planes.count, MAX_PLANES);
    out.obstacle_count = 0;
    out.cloud_count = std::min<u32>(clouds.count, MAX_CLOUDS);
    std::snprintf(out.status_msg, sizeof(out.status_msg), "%s", status_msg);

    for (u32 i = 0; i < out.plane_count; ++i) {
        RenderPlane& rp = out.planes[i];
        rp.x = planes.x[i];
        rp.y = planes.y[i];
        rp.z = planes.z[i];
        rp.prev_x = planes.prev_x[i];
        rp.prev_y = planes.prev_y[i];
        rp.prev_z = planes.prev_z[i];
        rp.prev_yaw = planes.prev_yaw[i];
        rp.prev_pitch = planes.prev_pitch[i];
        rp.prev_roll = planes.prev_roll[i];
        rp.yaw = planes.yaw[i];
        rp.pitch = planes.pitch[i];
        rp.roll = planes.roll[i];
        rp.airspeed = planes.airspeed[i];
        rp.throttle = planes.throttle[i];
        rp.flaps = planes.flaps[i];
        rp.gear = planes.gear[i];
        rp.fuel = planes.fuel[i];
        rp.ground_h = planes.ground_h[i];
        rp.stalled = planes.stalled[i];
        rp.is_player = planes.is_player[i];
        rp.on_ground = planes.on_ground[i];
    }

    for (u32 i = 0; i < out.cloud_count; ++i) {
        RenderCloud& rc = out.clouds[i];
        rc.x = clouds.x[i];
        rc.y = clouds.y[i];
        rc.z = clouds.z[i];
        rc.prev_x = clouds.prev_x[i];
        rc.prev_y = clouds.prev_y[i];
        rc.scale = clouds.scale[i];
    }

    sim_buffer.publish();
}

void SimWorld::step(f32 dt) {
    ++internal_tick;
    step_physics_soa(*this, dt);

    if (slow_execrate > 0 && (internal_tick % slow_execrate) == 0) {
        step_subsystems_slow(*this, dt * static_cast<f32>(slow_execrate));
    }

    publish_snapshot();
}