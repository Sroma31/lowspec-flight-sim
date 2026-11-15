#include "sim_world.hpp"

void step_subsystems_slow(SimWorld& world, f32 slow_dt) {
    // 1. AI patrol aircraft orbit guidance (throttled to 15 Hz via execrate)
    PlaneSoA& p = world.planes;
    for (u32 i = 1; i < p.count; ++i) {
        if (!p.active[i]) continue;
        f32 target_r = (i == 1) ? 750.0f : (i == 2 ? 1400.0f : 1900.0f);
        f32 curr_r = std::sqrt(p.x[i] * p.x[i] + p.y[i] * p.y[i]);
        f32 radial_err = clampf((curr_r - target_r) * 0.003f, -0.25f, 0.25f);
        p.roll[i] = 0.24f + radial_err;
        p.pitch[i] = clampf(((120.0f + i * 45.0f) - p.z[i]) * 0.01f, -0.15f, 0.15f);
    }

    // 2. Smooth atmospheric wind oscillation
    f32 t = static_cast<f32>(world.internal_tick) * 0.0166667f;
    world.wind_x = 2.2f + std::sin(t * 0.15f) * 1.4f;
    world.wind_y = -0.8f + std::cos(t * 0.11f) * 1.2f;

    // 3. Drift clouds across the island
    CloudSoA& c = world.clouds;
    for (u32 i = 0; i < c.count; ++i) {
        c.prev_x[i] = c.x[i];
        c.prev_y[i] = c.y[i];
        c.x[i] += world.wind_x * 1.4f * slow_dt;
        c.y[i] += world.wind_y * 1.4f * slow_dt;

        if (c.x[i] > 2600.0f)  { c.x[i] = -2600.0f; c.prev_x[i] = c.x[i]; }
        if (c.x[i] < -2600.0f) { c.x[i] =  2600.0f; c.prev_x[i] = c.x[i]; }
        if (c.y[i] > 2600.0f)  { c.y[i] = -2600.0f; c.prev_y[i] = c.y[i]; }
        if (c.y[i] < -2600.0f) { c.y[i] =  2600.0f; c.prev_y[i] = c.y[i]; }
    }
}