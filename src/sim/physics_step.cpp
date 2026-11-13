#include "sim_world.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

inline f32 move_toward(f32 current, f32 target, f32 max_delta) {
    if (std::fabs(target - current) <= max_delta) return target;
    return current + ((target > current) ? max_delta : -max_delta);
}

} // namespace

void step_physics_soa(SimWorld& world, f32 dt) {
    static bool prev_flaps_key = false;
    static bool flaps_deployed = false;
    static f32 pitch_vel = 0.0f;
    static f32 yaw_vel = 0.0f;

    // Toggle flaps on rising edge of [F]
    if (world.inputs.toggle_flaps && !prev_flaps_key) {
        flaps_deployed = !flaps_deployed;
    }
    prev_flaps_key = world.inputs.toggle_flaps;

    if (world.inputs.reset_flight) {
        pitch_vel = 0.0f;
        yaw_vel = 0.0f;
        flaps_deployed = false;
        world.reset_player();
        return;
    }

    PlaneSoA& p = world.planes;

    // Store previous position for smooth render interpolation
    p.prev_x[0] = p.x[0];
    p.prev_y[0] = p.y[0];
    p.prev_z[0] = p.z[0];

    // 1. Gradual Throttle Spool-Up / Spool-Down
    f32 target_thr = clampf(p.throttle[0] + world.inputs.throttle_delta * 0.55f * dt, 0.0f, 1.0f);
    p.throttle[0] = move_toward(p.throttle[0], target_thr, 0.85f * dt);

    // 2. Smooth Control Surface & Angular Inertia (gradual turns + full dive authority)
    const bool on_ground = (p.z[0] <= 0.05f && p.vz[0] <= 0.1f);
    f32 ctrl_authority = clampf(p.airspeed[0] / 26.0f, 0.15f, 1.25f);

    // Target roll angle up to 68 degrees with smooth aerodynamic damping
    f32 target_roll = on_ground ? 0.0f : (world.inputs.roll_cmd * (68.0f * PI_F / 180.0f));
    f32 roll_response = on_ground ? 6.0f : (2.6f * ctrl_authority);
    p.roll[0] = lerpf(p.roll[0], target_roll, clampf(roll_response * dt, 0.0f, 1.0f));

    // Allow steep dives (-75 deg) and climbs (+75 deg) when airborne
    f32 max_pitch_up   = 75.0f * (PI_F / 180.0f);
    f32 max_pitch_down = on_ground ? 0.0f : (-75.0f * (PI_F / 180.0f));

    f32 desired_pitch_rate = world.inputs.pitch_cmd * 1.15f * ctrl_authority;
    if (!on_ground && p.airspeed[0] < 22.0f) {
        desired_pitch_rate -= (22.0f - p.airspeed[0]) * 0.045f;
    }

    pitch_vel = lerpf(pitch_vel, desired_pitch_rate, clampf(5.5f * dt, 0.0f, 1.0f));
    p.pitch[0] = clampf(p.pitch[0] + pitch_vel * dt, max_pitch_down, max_pitch_up);

    // 3. Coordinated Bank-to-Turn Yaw (gradual aerodynamic turn proportional to sin(roll))
    f32 desired_yaw_rate = 0.0f;
    if (on_ground) {
        desired_yaw_rate = world.inputs.roll_cmd * 0.75f * clampf(p.airspeed[0] / 15.0f, 0.0f, 1.0f);
    } else {
        f32 speed_factor = clampf(p.airspeed[0] / 38.0f, 0.35f, 1.35f);
        desired_yaw_rate = std::sin(p.roll[0]) * 1.05f * speed_factor;
    }
    yaw_vel = lerpf(yaw_vel, desired_yaw_rate, clampf(3.2f * dt, 0.0f, 1.0f));
    p.yaw[0] = wrap_angle(p.yaw[0] + yaw_vel * dt);

    // 4. Thrust, Drag, Gravity & Lift Forces
    f32 flaps_val = flaps_deployed ? 1.0f : 0.0f;
    p.flaps[0] = move_toward(p.flaps[0], flaps_val, 1.5f * dt);

    const f32 max_thrust = 42.0f;
    const f32 gravity    = 9.81f;
    f32 thrust_acc = p.throttle[0] * max_thrust;

    // Diving accelerates the aircraft; climbing bleeds energy naturally
    f32 gravity_along_nose = -gravity * std::sin(p.pitch[0]);
    f32 drag_coeff = 0.0042f + p.flaps[0] * 0.0028f + std::fabs(std::sin(p.roll[0])) * 0.0014f;
    f32 drag_acc = drag_coeff * p.airspeed[0] * p.airspeed[0];

    p.airspeed[0] = std::max(0.0f, p.airspeed[0] + (thrust_acc + gravity_along_nose - drag_acc) * dt);

    // Lift & vertical velocity
    f32 lift_coeff = 0.34f + p.flaps[0] * 0.16f + std::sin(p.pitch[0]) * 0.45f;
    f32 vertical_lift = lift_coeff * p.airspeed[0] * std::cos(p.roll[0]);
    p.stalled[0] = (!on_ground && p.airspeed[0] < 21.0f && p.pitch[0] > 0.15f) ? 1 : 0;

    f32 forward_horiz = p.airspeed[0] * std::cos(p.pitch[0]);
    p.vx[0] = std::cos(p.yaw[0]) * forward_horiz;
    p.vy[0] = std::sin(p.yaw[0]) * forward_horiz;

    if (on_ground) {
        if (p.pitch[0] > 0.03f && p.airspeed[0] > 26.0f) {
            p.vz[0] = p.airspeed[0] * std::sin(p.pitch[0]);
        } else {
            p.vz[0] = 0.0f;
            p.z[0] = 0.0f;
        }
    } else {
        f32 target_vz = p.airspeed[0] * std::sin(p.pitch[0]) + (vertical_lift - gravity) * 0.22f;
        if (p.stalled[0]) target_vz -= 8.5f;
        p.vz[0] = lerpf(p.vz[0], target_vz, clampf(4.0f * dt, 0.0f, 1.0f));
    }

    p.x[0] += p.vx[0] * dt;
    p.y[0] += p.vy[0] * dt;
    p.z[0] += p.vz[0] * dt;

    // Ground contact / landing check
    if (p.z[0] <= 0.0f) {
        p.z[0] = 0.0f;
        p.vz[0] = 0.0f;
        if (p.pitch[0] < 0.0f) {
            p.pitch[0] = 0.0f;
            pitch_vel = 0.0f;
        }
        p.roll[0] *= 0.85f;
    }
}

void SimWorld::reset_player() {
    planes.x[0] = -180.0f;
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
    planes.airspeed[0] = 0.0f;
    planes.throttle[0] = 0.0f;
    planes.flaps[0] = 0.0f;
    planes.stalled[0] = 0;
    std::snprintf(status_msg, sizeof(status_msg), "READY ON RUNWAY 09");
}

void SimWorld::init() {
    internal_tick = 0;
    score = 0;
    rings_cleared = 0;
    std::memset(&inputs, 0, sizeof(inputs));

    // Player + AI traffic
    planes.count = 4;
    for (u32 i = 0; i < planes.count; ++i) {
        planes.is_player[i] = (i == 0) ? 1 : 0;
        if (i > 0) {
            f32 angle = (2.0f * PI_F * static_cast<f32>(i)) / static_cast<f32>(planes.count);
            planes.x[i] = std::cos(angle) * 420.0f;
            planes.y[i] = std::sin(angle) * 420.0f;
            planes.z[i] = 110.0f + static_cast<f32>(i) * 25.0f;
            planes.prev_x[i] = planes.x[i];
            planes.prev_y[i] = planes.y[i];
            planes.prev_z[i] = planes.z[i];
            planes.yaw[i] = wrap_angle(angle + PI_F * 0.5f);
            planes.pitch[i] = 0.0f;
            planes.roll[i] = 0.15f;
            planes.airspeed[i] = 44.0f;
            planes.throttle[i] = 0.72f;
            planes.flaps[i] = 0.0f;
            planes.stalled[i] = 0;
        }
    }
    reset_player();

    // Checkpoint rings around the island
    rings.count = 8;
    for (u32 i = 0; i < rings.count; ++i) {
        f32 a = (2.0f * PI_F * static_cast<f32>(i)) / static_cast<f32>(rings.count);
        rings.x[i] = std::cos(a) * 520.0f;
        rings.y[i] = std::sin(a) * 520.0f;
        rings.z[i] = 75.0f + std::sin(a * 2.0f) * 35.0f;
        rings.radius[i] = 24.0f;
        rings.passed[i] = 0;
        rings.is_next[i] = (i == 0) ? 1 : 0;
    }

    // Volumetric cloud layer
    clouds.count = 16;
    for (u32 i = 0; i < clouds.count; ++i) {
        f32 a = static_cast<f32>(i) * 2.39996f;
        f32 r = 240.0f + static_cast<f32>((i * 97) % 620);
        clouds.x[i] = std::cos(a) * r;
        clouds.y[i] = std::sin(a) * r;
        clouds.z[i] = 155.0f + static_cast<f32>((i * 29) % 85);
        clouds.prev_x[i] = clouds.x[i];
        clouds.prev_y[i] = clouds.y[i];
        clouds.scale[i] = 14.0f + static_cast<f32>(i % 7) * 2.5f;
    }

    publish_snapshot();
}

void SimWorld::set_inputs(const ControlInputs& in) {
    inputs = in;
}

void SimWorld::publish_snapshot() {
    SimSnapshot& out = sim_buffer.back_buffer();
    out.tick = internal_tick;
    out.score = score;
    out.rings_cleared = rings_cleared;
    out.plane_count = std::min<u32>(planes.count, MAX_PLANES);
    out.ring_count = std::min<u32>(rings.count, MAX_RINGS);
    out.cloud_count = std::min<u32>(clouds.count, MAX_CLOUDS);
    std::memcpy(out.status_msg, status_msg, sizeof(out.status_msg));

    for (u32 i = 0; i < out.plane_count; ++i) {
        RenderPlane& rp = out.planes[i];
        rp.x = planes.x[i];
        rp.y = planes.y[i];
        rp.z = planes.z[i];
        rp.prev_x = planes.prev_x[i];
        rp.prev_y = planes.prev_y[i];
        rp.prev_z = planes.prev_z[i];
        rp.yaw = planes.yaw[i];
        rp.pitch = planes.pitch[i];
        rp.roll = planes.roll[i];
        rp.airspeed = planes.airspeed[i];
        rp.throttle = planes.throttle[i];
        rp.flaps = planes.flaps[i];
        rp.stalled = planes.stalled[i];
        rp.is_player = planes.is_player[i];
    }

    for (u32 i = 0; i < out.ring_count; ++i) {
        RenderRing& rr = out.rings[i];
        rr.x = rings.x[i];
        rr.y = rings.y[i];
        rr.z = rings.z[i];
        rr.radius = rings.radius[i];
        rr.passed = rings.passed[i];
        rr.is_next = rings.is_next[i];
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