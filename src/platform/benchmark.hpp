#pragma once

#include "../core/frame_telemetry.hpp"
#include "../render/quality.hpp"
#include "../sim/sim_world.hpp"
#include <algorithm>
#include <cstdio>
#include <vector>

// Options shared by main() and the platform presenters
struct RunOptions {
    i32 width = 1280;
    i32 height = 720;
    bool force_sw = false;
    QualityPreset quality = QualityPreset::Auto;
    bool vsync = true;
    f32 benchmark_sec = 0.0f; // > 0: fly the autopilot route for this much sim time, print a report, exit
};

// Deterministic autopilot for benchmarks: takeoff, climb out of the runway corridor,
// gear up, then a wide climbing orbit over the island so the whole scene is rendered.
// Reads only sim state, so the route is identical on every machine.
class BenchmarkPilot {
public:
    void update(const SimWorld& w, ControlInputs& in) {
        in = ControlInputs{};
        const PlayerFlightState& f = w.flight;
        const PlaneSoA& p = w.planes;

        if (f.crashed) { // should not happen, but never stall a benchmark
            in.reset_flight = true;
            gear_toggled_ = false;
            return;
        }

        in.throttle_delta = 1.0f;
        if (f.grounded) {
            in.pitch_cmd = (p.airspeed[0] >= 27.0f) ? 1.0f : 0.0f;
            return;
        }

        const f32 z = p.z[0];
        if (!gear_toggled_ && z > 50.0f) {
            in.toggle_gear = true; // one rising edge -> gear up (stunt mode)
            gear_toggled_ = true;
        }

        // Pitch: hold a climb attitude, level off around the cruise altitude
        const f32 target_fwd_z = clampf((CRUISE_ALT - z) * 0.006f, -0.10f, 0.35f);
        in.pitch_cmd = clampf((target_fwd_z - f.body_fwd.z) * 5.0f, -1.0f, 1.0f);

        // Roll: wings level in the climb-out, then a gentle left orbit
        // (sim right_z is negative in a right bank, positive in a left bank)
        const f32 target_right_z = (z > 150.0f) ? 0.10f : 0.0f;
        in.roll_cmd = clampf((f.body_right.z - target_right_z) * 4.0f, -1.0f, 1.0f);
    }

private:
    static constexpr f32 CRUISE_ALT = 300.0f; // clears the highest peak (~260 m)
    bool gear_toggled_ = false;
};

class BenchmarkRecorder {
public:
    void add_frame(f64 frame_ms, const FrameTelemetry& t, f64 sim_time_sec) {
        if (sim_time_sec < WARMUP_SEC) return; // skip startup, shader warm-up, takeoff roll
        frame_ms_.push_back(frame_ms);
        wall_sec_ += frame_ms * 0.001;
        if (t.gpu_total_ms >= 0.0) {
            gpu_shadow_ += t.gpu_shadow_ms;
            gpu_scene_ += t.gpu_scene_ms;
            gpu_post_ += t.gpu_post_ms;
            gpu_hud_ += t.gpu_hud_ms;
            gpu_total_ += t.gpu_total_ms;
            ++gpu_samples_;
        }
        cpu_render_ += t.last_render_ms;
        sim_ms_ += t.last_sim_ms;
    }

    void print_report(const char* backend, const char* device, const char* quality_line,
                      i32 width, i32 height, f32 sim_seconds, bool vsync) const {
        std::printf("\n=== Low-Spec Flight Sim benchmark ===\n");
        std::printf("Renderer : %s (%s)\n", backend, device);
        std::printf("Window   : %dx%d, vsync %s, %.0f s simulated route\n",
                    width, height, vsync ? "on" : "off", static_cast<f64>(sim_seconds));
        std::printf("Quality  : %s\n", quality_line);
        if (frame_ms_.empty()) {
            std::printf("No frames recorded (route shorter than the %.0f s warm-up).\n", WARMUP_SEC);
            return;
        }
        std::vector<f64> sorted = frame_ms_;
        std::sort(sorted.begin(), sorted.end());
        const size_t n = sorted.size();
        f64 sum = 0.0;
        for (f64 v : sorted) sum += v;
        const f64 avg = sum / static_cast<f64>(n);
        const f64 p99 = sorted[std::min(n - 1, static_cast<size_t>(static_cast<f64>(n) * 0.99))];
        std::printf("Frames   : %zu in %.1f s\n", n, wall_sec_);
        std::printf("FPS      : avg %.1f, 1%% low %.1f  (frame avg %.2f ms, p99 %.2f ms)\n",
                    1000.0 / avg, 1000.0 / p99, avg, p99);
        std::printf("CPU      : sim %.3f ms, draw submission %.2f ms per frame\n",
                    sim_ms_ / static_cast<f64>(n), cpu_render_ / static_cast<f64>(n));
        if (gpu_samples_ > 0) {
            const f64 k = 1.0 / static_cast<f64>(gpu_samples_);
            std::printf("GPU      : total %.2f ms = shadows %.2f + scene %.2f + upscale %.2f + HUD %.2f\n",
                        gpu_total_ * k, gpu_shadow_ * k, gpu_scene_ * k, gpu_post_ * k, gpu_hud_ * k);
        } else {
            std::printf("GPU      : timer queries not available\n");
        }
    }

private:
    static constexpr f64 WARMUP_SEC = 8.0;
    std::vector<f64> frame_ms_;
    f64 wall_sec_ = 0.0;
    f64 gpu_shadow_ = 0.0, gpu_scene_ = 0.0, gpu_post_ = 0.0, gpu_hud_ = 0.0, gpu_total_ = 0.0;
    i32 gpu_samples_ = 0;
    f64 cpu_render_ = 0.0;
    f64 sim_ms_ = 0.0;
};

// One-line description of the active quality settings for the benchmark report.
// gs == nullptr means the CPU software renderer is active.
inline void format_quality_line(char* out, size_t size, const GraphicsSettings* gs, QualityPreset requested) {
    if (!gs) {
        std::snprintf(out, size, "CPU software renderer");
        return;
    }
    std::snprintf(out, size, "%s%s, 3D at %d%%, MSAA %dx, shadows %s, %s shading",
                  requested == QualityPreset::Auto ? "auto -> " : "",
                  quality_name(gs->preset), static_cast<int>(gs->render_scale * 100.0f + 0.5f),
                  gs->msaa_samples, gs->shadow_res > 0 ? "on" : "off",
                  gs->detail_shading ? "detailed" : "simple");
}
