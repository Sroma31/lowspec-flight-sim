// Headless regression tests for the flight model, trick scoring and CPU renderer.
// No window, GPU or test framework needed: build target `sim_tests`, run with ctest.

#include "core/terrain.hpp"
#include "core/types.hpp"
#include "render/quality.hpp"
#include "render/software/sw_backend.hpp"
#include "sim/sim_world.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

int g_failures = 0;
int g_checks = 0;

#define CHECK(cond, ...)                                                        \
    do {                                                                        \
        ++g_checks;                                                             \
        if (!(cond)) {                                                          \
            ++g_failures;                                                       \
            std::printf("  FAIL %s:%d: %s -- ", __FILE__, __LINE__, #cond);     \
            std::printf(__VA_ARGS__);                                           \
            std::printf("\n");                                                  \
        }                                                                       \
    } while (0)

constexpr f32 DT = 1.0f / 60.0f;

// Steps the world and records every distinct stunt callout that appears.
struct Flight {
    SimWorld w;
    std::vector<std::string> tricks;
    char last_callout[32] = {};

    Flight() { w.init(); }

    ControlInputs& in() { return w.inputs; }
    PlayerFlightState& fs() { return w.flight; }
    f32 speed() const { return w.planes.airspeed[0]; }
    f32 alt() const { return w.planes.z[0]; }

    void step(int ticks = 1) {
        for (int i = 0; i < ticks; ++i) {
            w.step(DT);
            if (w.stunt_callout[0] && std::strcmp(last_callout, w.stunt_callout) != 0) {
                tricks.emplace_back(w.stunt_callout);
            }
            std::snprintf(last_callout, sizeof(last_callout), "%s", w.stunt_callout);
        }
    }

    bool has_trick(const char* name) const {
        for (const std::string& t : tricks) {
            if (t.find(name) == 0) return true;
        }
        return false;
    }

    // Full-throttle takeoff roll, rotation and climb to `target_alt` with the gear raised.
    bool take_off_and_climb(f32 target_alt) {
        in().throttle_delta = 1.0f;
        for (int i = 0; i < 60 * 15 && speed() < 27.0f; ++i) step();
        in().pitch_cmd = 1.0f;
        for (int i = 0; i < 60 * 5 && fs().grounded; ++i) step();
        if (fs().grounded) return false;
        for (int i = 0; i < 60 * 60 && alt() < target_alt && !fs().crashed; ++i) {
            in().pitch_cmd = (fs().body_fwd.z > 0.30f) ? -0.4f : (fs().body_fwd.z < 0.20f ? 0.4f : 0.0f);
            step();
        }
        in().pitch_cmd = 0.0f;
        in().toggle_gear = true;
        step();
        in().toggle_gear = false;
        step(120);
        return !fs().crashed && alt() >= target_alt;
    }

    void level_off() {
        for (int i = 0; i < 60 * 10 && std::fabs(fs().body_fwd.z) > 0.03f; ++i) {
            in().pitch_cmd = (fs().body_fwd.z > 0.0f) ? -0.5f : 0.5f;
            step();
        }
        in().pitch_cmd = 0.0f;
    }
};

void test_compass_heading() {
    CHECK(std::fabs(compass_heading_deg(0.0f) - 90.0f) < 0.01f, "East should be 090");
    CHECK(std::fabs(compass_heading_deg(PI_F * 0.5f) - 0.0f) < 0.01f, "North should be 000");
    CHECK(std::fabs(compass_heading_deg(PI_F) - 270.0f) < 0.01f, "West should be 270");
    CHECK(std::fabs(compass_heading_deg(-PI_F * 0.5f) - 180.0f) < 0.01f, "South should be 180");
}

void test_initial_state() {
    Flight f;
    CHECK(f.fs().grounded, "aircraft must start on the ground");
    CHECK(!f.fs().crashed, "aircraft must not start crashed");
    CHECK(f.w.planes.gear[0] == 1.0f, "gear must start down");
    CHECK(f.w.planes.fuel[0] == 1.0f, "fuel must start full");
    CHECK(f.w.score == 0 && f.w.tricks_completed == 0, "score must start at zero");
}

void test_takeoff_performance() {
    Flight f;
    f.in().throttle_delta = 1.0f;
    f.step(60 * 4);
    // Takeoff roll must be brisk but not rocket-like (old tuning reached 84 m/s on the runway)
    CHECK(f.speed() > 18.0f && f.speed() < 32.0f, "airspeed after 4 s of full throttle = %.1f", f.speed());
    f.step(60 * 10);
    CHECK(f.fs().grounded, "without back stick the aircraft should stay on the runway");
    CHECK(f.speed() < 45.0f, "ground speed without rotating should stay bounded, got %.1f", f.speed());
}

void test_full_back_stick_takeoff_no_tail_strike() {
    Flight f;
    f.in().throttle_delta = 1.0f;
    f.in().pitch_cmd = 1.0f; // full back stick for the whole takeoff roll
    for (int i = 0; i < 60 * 15 && f.fs().grounded && !f.fs().crashed; ++i) f.step();
    CHECK(!f.fs().crashed, "tail strike during takeoff roll: %s", f.w.status_msg);
    CHECK(!f.fs().grounded, "aircraft should have lifted off");
}

void test_hold_rotation_after_liftoff_no_tail_strike() {
    // Rotate at Vr as the HUD says ("PULL [DOWN] ROTATE!") and keep holding the stick
    Flight f;
    f.in().throttle_delta = 1.0f;
    f.step(60 * 4);
    f.in().pitch_cmd = 1.0f;
    for (int i = 0; i < 90 && !f.fs().crashed; ++i) f.step();
    f.in().pitch_cmd = 0.0f;
    for (int i = 0; i < 60 * 3 && !f.fs().crashed; ++i) f.step();
    CHECK(!f.fs().crashed, "crash right after liftoff: %s", f.w.status_msg);
    CHECK(f.alt() > 20.0f, "aircraft should be climbing, z=%.1f", f.alt());
}

void test_gear_toggle() {
    Flight f;
    f.in().toggle_gear = true;
    f.step(30);
    f.in().toggle_gear = false;
    f.step(30);
    CHECK(f.fs().gear_deployed, "gear must not retract on the ground (squat switch)");

    Flight g;
    CHECK(g.take_off_and_climb(120.0f), "takeoff and climb failed: %s", g.w.status_msg);
    CHECK(!g.fs().gear_deployed && g.w.planes.gear[0] < 0.05f, "gear should be retracted, gear=%.2f",
          g.w.planes.gear[0]);
}

void test_inside_loop_scored() {
    Flight f;
    CHECK(f.take_off_and_climb(220.0f), "takeoff failed: %s", f.w.status_msg);
    f.level_off();
    f.step(60 * 8); // build speed
    u32 score_before = f.w.score;
    f.in().pitch_cmd = 1.0f;
    for (int i = 0; i < 60 * 15; ++i) {
        f.step();
        if (i > 60 && f.fs().body_up.z > 0.8f && std::fabs(f.fs().body_fwd.z) < 0.2f) break;
    }
    f.in().pitch_cmd = 0.0f;
    f.step(60);
    CHECK(!f.fs().crashed, "crashed during loop: %s", f.w.status_msg);
    CHECK(f.has_trick("INSIDE LOOP"), "inside loop not detected (%zu tricks)", f.tricks.size());
    CHECK(f.w.score >= score_before + 500, "loop should award >= 500 points");
    CHECK(f.w.tricks_completed >= 1, "tricks counter not incremented");
}

void test_aileron_roll_scored() {
    Flight f;
    CHECK(f.take_off_and_climb(220.0f), "takeoff failed: %s", f.w.status_msg);
    f.level_off();
    f.step(60 * 4);
    f.in().roll_cmd = 1.0f;
    for (int i = 0; i < 60 * 3; ++i) {
        f.step();
        // stop once one full roll has been accumulated and we're upright again
        if (std::fabs(f.fs().accum_roll) > 5.6f && f.fs().body_up.z > 0.9f) break;
    }
    f.in().roll_cmd = 0.0f;
    f.step(60);
    CHECK(f.has_trick("AILERON ROLL") || f.has_trick("BARREL ROLL"), "roll not detected (%zu tricks)",
          f.tricks.size());
}

void test_hammerhead_scored() {
    Flight f;
    CHECK(f.take_off_and_climb(160.0f), "takeoff failed: %s", f.w.status_msg);
    f.level_off();
    f.step(60 * 8);
    f.in().pitch_cmd = 1.0f; // pull to vertical
    for (int i = 0; i < 60 * 5 && f.fs().body_fwd.z < 0.95f; ++i) f.step();
    f.in().pitch_cmd = 0.0f;
    f.in().throttle_delta = -1.0f; // bleed speed in the vertical
    for (int i = 0; i < 60 * 20 && f.speed() > 20.0f; ++i) f.step();
    f.in().roll_cmd = 1.0f; // rudder pivot
    for (int i = 0; i < 60 * 5 && f.fs().body_fwd.z > -0.9f; ++i) f.step();
    f.in().roll_cmd = 0.0f;
    f.in().throttle_delta = 1.0f;
    f.in().pitch_cmd = 1.0f; // pull out of the dive
    for (int i = 0; i < 60 * 10; ++i) {
        f.step();
        if (f.fs().body_up.z > 0.8f && std::fabs(f.fs().body_fwd.z) < 0.3f) break;
    }
    f.in().pitch_cmd = 0.0f;
    f.step(60);
    CHECK(!f.fs().crashed, "crashed during hammerhead: %s", f.w.status_msg);
    CHECK(f.has_trick("HAMMERHEAD TURN"), "hammerhead not detected (%zu tricks)", f.tricks.size());
}

void test_stalled_nose_drops() {
    Flight f;
    CHECK(f.take_off_and_climb(200.0f), "takeoff failed: %s", f.w.status_msg);
    f.in().pitch_cmd = 1.0f;
    for (int i = 0; i < 60 * 5 && f.fs().body_fwd.z < 0.95f; ++i) f.step();
    f.in().pitch_cmd = 0.0f;
    f.in().throttle_delta = -1.0f;
    f.step(60 * 12); // hands off, idle: the aircraft must not hang in the air nose-up
    CHECK(f.fs().body_fwd.z < 0.3f, "nose should have dropped after the stall, fwd.z=%.2f", f.fs().body_fwd.z);
}

void test_service_ceiling() {
    Flight f;
    CHECK(f.take_off_and_climb(100.0f), "takeoff failed: %s", f.w.status_msg);
    f32 max_alt = 0.0f;
    for (int i = 0; i < 60 * 300; ++i) {
        f.w.planes.fuel[0] = 1.0f; // isolate the climb limit from fuel exhaustion
        f.in().pitch_cmd = (f.fs().body_fwd.z > 0.45f) ? -0.3f : (f.fs().body_fwd.z < 0.35f ? 0.3f : 0.0f);
        f.step();
        max_alt = std::max(max_alt, f.alt());
    }
    CHECK(max_alt < 1600.0f, "climb should be limited by the engine lapse, reached %.0f m", max_alt);
    CHECK(max_alt > 700.0f, "aircraft should still reach high altitude, reached %.0f m", max_alt);
}

void test_continuous_score_not_truncated() {
    SimWorld w;
    w.init();
    for (int i = 0; i < 60; ++i) w.add_continuous_score(110.0f * DT); // 1 s at 110 pts/s
    CHECK(w.score >= 109 && w.score <= 110, "expected ~110 points, got %u", w.score);
}

void test_landing_scored() {
    Flight f;
    SimWorld& w = f.w;
    // Stabilized final approach to Runway 09, gear and flaps down
    w.planes.x[0] = -700.0f;
    w.planes.z[0] = 45.0f;
    w.planes.airspeed[0] = 30.0f;
    w.planes.vx[0] = 30.0f;
    w.planes.throttle[0] = 0.35f;
    w.planes.flaps[0] = 1.0f;
    f.fs().grounded = false;
    f.fs().flaps_deployed = true;
    f.fs().max_flight_agl = 60.0f;

    for (int t = 0; t < 60 * 60 && !f.fs().crashed; ++t) {
        f32 agl = w.planes.z[0] - terrain_height_at(w.planes.x[0], w.planes.y[0]);
        f32 target_vz = (agl > 12.0f) ? -2.5f : -0.8f;
        f32 err = target_vz - w.planes.vz[0];
        f.in().pitch_cmd = (err > 0.3f) ? 0.35f : (err < -0.3f ? -0.35f : 0.0f);
        f.in().throttle_delta = (f.speed() > 28.0f) ? -0.5f : (f.speed() < 25.0f ? 0.5f : 0.0f);
        if (f.fs().grounded) {
            f.in().pitch_cmd = 0.0f;
            f.in().throttle_delta = -1.0f; // idle + wheel brakes
        }
        f.step();
        if (f.fs().grounded && f.speed() < 1.0f) break;
    }
    CHECK(!f.fs().crashed, "crashed on landing: %s", w.status_msg);
    CHECK(f.fs().grounded, "aircraft should be on the ground");
    CHECK(f.has_trick("GREASER RAMP LANDING") || f.has_trick("RAMP LANDING"), "landing not scored (%zu tricks)",
          f.tricks.size());
}

void test_crash_and_reset() {
    Flight f;
    CHECK(f.take_off_and_climb(80.0f), "takeoff failed: %s", f.w.status_msg);
    f.in().pitch_cmd = -1.0f; // push into a steep dive, then hold it into the ground
    for (int i = 0; i < 60 * 5 && f.fs().body_fwd.z > -0.6f; ++i) f.step();
    f.in().pitch_cmd = 0.0f;
    for (int i = 0; i < 60 * 30 && !f.fs().crashed; ++i) f.step();
    CHECK(f.fs().crashed, "aircraft should have crashed");
    CHECK(f.speed() == 0.0f, "crashed aircraft must be stopped");

    f.in() = ControlInputs{};
    f.in().reset_flight = true;
    f.step();
    f.in().reset_flight = false;
    f.step();
    CHECK(!f.fs().crashed, "reset must clear the crash state");
    CHECK(f.fs().grounded && f.fs().gear_deployed, "reset must put the aircraft on the runway, gear down");
    CHECK(std::fabs(f.w.planes.x[0] + 185.0f) < 1.0f, "reset position x=%.1f", f.w.planes.x[0]);

    // A brand-new world must be independent of the crashed one (no hidden global state)
    Flight fresh;
    CHECK(!fresh.fs().crashed && fresh.fs().grounded, "new world inherited state from another world");
}

void test_worlds_are_independent_and_deterministic() {
    Flight a, b;
    for (int i = 0; i < 60 * 30; ++i) {
        // Fly `a` and `b` with identical inputs, interleaved with a third noisy world
        f32 pitch = (i > 360 && i < 480) ? 0.6f : 0.0f;
        f32 roll = (i > 900 && i < 960) ? 1.0f : 0.0f;
        a.in().throttle_delta = b.in().throttle_delta = 1.0f;
        a.in().pitch_cmd = b.in().pitch_cmd = pitch;
        a.in().roll_cmd = b.in().roll_cmd = roll;
        a.step();
        Flight noise;
        noise.in().reset_flight = true;
        noise.step();
        b.step();
    }
    CHECK(a.w.planes.x[0] == b.w.planes.x[0] && a.w.planes.y[0] == b.w.planes.y[0] &&
          a.w.planes.z[0] == b.w.planes.z[0],
          "identical inputs produced different trajectories");
    CHECK(a.w.score == b.w.score, "identical inputs produced different scores");
}

void test_software_renderer_smoke() {
    SimWorld w;
    w.init();
    SwBackend sw;
    CHECK(sw.init(320, 240), "software backend init failed");
    FrameTelemetry tel;
    RenderDebugFlags flags;
    sw.render(w.latest_snapshot(), 0.5f, flags, tel);
    const u32* fb = sw.framebuffer_argb();
    CHECK(fb != nullptr, "no framebuffer");
    // Sky at the top, terrain at the bottom: the two must differ
    CHECK(fb[5 * 320 + 160] != fb[235 * 320 + 160], "frame looks blank");

    // Orientation: facing East from the runway, the East Ridge peak (north-east, 145 m)
    // must appear on the LEFT half of the screen (regression test for a mirrored view).
    SwBackend wide;
    const int W = 1280;
    wide.init(W, 720);
    w.planes.z[0] = 40.0f;
    w.planes.prev_z[0] = 40.0f;
    w.publish_snapshot();
    wide.render(w.latest_snapshot(), 1.0f, flags, tel);
    const u32* img = wide.framebuffer_argb();
    // The ridge is rendered as rock/snow (unsaturated grey/white); count those pixels in a band
    // below the HUD panels, on each side of the aircraft sprite.
    auto is_rock_or_snow = [](u32 c) {
        int r = (c >> 16) & 0xFF, g = (c >> 8) & 0xFF, b = c & 0xFF;
        int mx = std::max(r, std::max(g, b)), mn = std::min(r, std::min(g, b));
        return mx > 90 && (mx - mn) < 22;
    };
    int left_rock = 0, right_rock = 0;
    for (int y = 160; y < 330; ++y) {
        for (int x = 0; x < W; ++x) {
            if (x >= 560 && x < 720) continue;
            if (is_rock_or_snow(img[y * W + x])) (x < 560 ? left_rock : right_rock)++;
        }
    }
    CHECK(left_rock > right_rock * 2, "expected the NE ridge on the left: left %d px, right %d px",
          left_rock, right_rock);
}

void test_quality_presets() {
    GraphicsSettings lo = settings_for_preset(QualityPreset::Low);
    GraphicsSettings me = settings_for_preset(QualityPreset::Medium);
    GraphicsSettings hi = settings_for_preset(QualityPreset::High);
    CHECK(lo.render_scale < me.render_scale && me.render_scale <= hi.render_scale, "render scale must grow with quality");
    CHECK(lo.msaa_samples <= me.msaa_samples && me.msaa_samples <= hi.msaa_samples, "MSAA must grow with quality");
    CHECK(lo.shadow_res == 0 && hi.shadow_res > 0, "Low has no shadow map, High has one");
    CHECK(!lo.detail_shading && hi.detail_shading, "detail shading only on High");

    QualityPreset q = QualityPreset::High;
    CHECK(parse_quality("LOW", q) && q == QualityPreset::Low, "parse LOW");
    CHECK(parse_quality("medium", q) && q == QualityPreset::Medium, "parse medium");
    CHECK(parse_quality("Auto", q) && q == QualityPreset::Auto, "parse Auto");
    CHECK(!parse_quality("ultra", q), "unknown preset must be rejected");
}

void test_quality_from_gpu_name() {
    struct Case { const char* vendor; const char* renderer; QualityPreset expected; };
    const Case cases[] = {
        {"Mesa", "llvmpipe (LLVM 20.1.2, 256 bits)", QualityPreset::Low},
        {"Microsoft Corporation", "GDI Generic", QualityPreset::Low},
        {"Intel", "Intel(R) HD Graphics 3000", QualityPreset::Low},
        {"Intel", "Mesa Intel(R) HD Graphics 4000 (IVB GT2)", QualityPreset::Low},
        {"Broadcom", "V3D 4.2", QualityPreset::Low},
        {"Intel", "Mesa Intel(R) UHD Graphics 620 (KBL GT2)", QualityPreset::Medium},
        {"Intel", "Intel(R) Iris(R) Xe Graphics", QualityPreset::High},
        {"ATI Technologies Inc.", "AMD Radeon(TM) R5 Graphics", QualityPreset::Medium},
        {"NVIDIA Corporation", "NVIDIA GeForce GTX 1050/PCIe/SSE2", QualityPreset::High},
        {"ATI Technologies Inc.", "AMD Radeon RX 580", QualityPreset::High},
        {"AMD", "AMD Radeon Graphics (renoir, LLVM 15.0.7)", QualityPreset::Medium},
        {"Unknown", "Some Future GPU", QualityPreset::Medium},
    };
    for (const Case& c : cases) {
        QualityPreset got = preset_from_gpu_name(c.vendor, c.renderer);
        CHECK(got == c.expected, "'%s' -> %s, expected %s", c.renderer, quality_name(got), quality_name(c.expected));
    }
}

void test_auto_quality_governor() {
    AutoQualityGovernor gov;
    bool dropped = false;
    for (int i = 0; i < 600 && !dropped; ++i) dropped = gov.feed(16.7, 9.0, QualityPreset::High); // GPU fine
    CHECK(!dropped, "must not step down when the GPU keeps up");

    gov.reset();
    int frames = 0;
    while (!gov.feed(33.0, 25.0, QualityPreset::High) && frames < 1000) ++frames; // GPU too slow
    CHECK(frames < 300, "should step down within a few seconds of sustained slowness (%d frames)", frames);

    gov.reset();
    bool any = false;
    for (int i = 0; i < 600; ++i) any |= gov.feed(40.0, -1.0, QualityPreset::Low); // already lowest
    CHECK(!any, "Low is the floor");

    gov.reset();
    frames = 0;
    while (!gov.feed(30.0, -1.0, QualityPreset::Medium) && frames < 1000) ++frames; // no timers: frame time
    CHECK(frames < 300, "frame-time fallback should also step down (%d frames)", frames);
}

} // namespace

int main() {
    struct Test { const char* name; void (*fn)(); };
    const Test tests[] = {
        {"compass_heading", test_compass_heading},
        {"initial_state", test_initial_state},
        {"takeoff_performance", test_takeoff_performance},
        {"full_back_stick_takeoff_no_tail_strike", test_full_back_stick_takeoff_no_tail_strike},
        {"hold_rotation_after_liftoff_no_tail_strike", test_hold_rotation_after_liftoff_no_tail_strike},
        {"gear_toggle", test_gear_toggle},
        {"inside_loop_scored", test_inside_loop_scored},
        {"aileron_roll_scored", test_aileron_roll_scored},
        {"hammerhead_scored", test_hammerhead_scored},
        {"stalled_nose_drops", test_stalled_nose_drops},
        {"service_ceiling", test_service_ceiling},
        {"continuous_score_not_truncated", test_continuous_score_not_truncated},
        {"landing_scored", test_landing_scored},
        {"crash_and_reset", test_crash_and_reset},
        {"worlds_are_independent_and_deterministic", test_worlds_are_independent_and_deterministic},
        {"software_renderer_smoke", test_software_renderer_smoke},
        {"quality_presets", test_quality_presets},
        {"quality_from_gpu_name", test_quality_from_gpu_name},
        {"auto_quality_governor", test_auto_quality_governor},
    };

    for (const Test& t : tests) {
        int before = g_failures;
        t.fn();
        std::printf("[%s] %s\n", g_failures == before ? " OK " : "FAIL", t.name);
    }
    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
