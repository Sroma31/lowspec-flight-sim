#include "core/types.hpp"
#include "platform/app_host.hpp"
#include "platform/benchmark.hpp"
#include "render/software/sw_backend.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>

int run_native_windowed(const RunOptions& opts);

namespace {

void print_usage(const char* exe) {
    std::printf(
        "Usage: %s [options]\n"
        "  --width <px>        Window width in pixels (default: 1280)\n"
        "  --height <px>       Window height in pixels (default: 720)\n"
        "  --backend=<gl|sw>   Renderer: OpenGL 3.3 (default, auto-fallback) or CPU software\n"
        "  --sw                Same as --backend=sw\n"
        "  --quality=<q>       auto (default) | low | medium | high  (GPU renderer)\n"
        "                        low:    50%% 3D resolution, no AA, blob shadow, simple shading\n"
        "                        medium: 75%% 3D resolution, 2x MSAA, shadows, simple shading\n"
        "                        high:   full resolution, 4x MSAA, shadows, detailed shading\n"
        "                        auto:   pick from the GPU, step down at runtime if too slow\n"
        "  --no-vsync          Disable vertical sync\n"
        "  --benchmark [sec]   Fly a fixed autopilot route for <sec> of sim time (default 60),\n"
        "                      print FPS and GPU time per pass, then exit (vsync off)\n"
        "  --headless [N]      Run N frames without a window (CPU renderer) and exit\n"
        "  --help              Show this help message\n\n"
        "Flight Controls:\n"
        "  W / S            Increase / Decrease throttle (wheel brakes on ground at idle)\n"
        "  Up / Down        Pitch nose down / Pitch nose up\n"
        "  Left / Right     Bank left / Bank right\n"
        "  G                Toggle landing gear (Up / Down)\n"
        "  F                Toggle flaps (0 / 15 deg)\n"
        "  R                Reset aircraft to Runway 09\n"
        "  F2               Toggle wireframe / dirty-rect debug view\n"
        "  F3               Toggle camera follow mode\n"
        "  F4               Cycle graphics quality (Auto / Low / Medium / High)\n"
        "  Esc              Quit\n",
        exe);
}

int run_headless(i32 width, i32 height, i32 frames) {
    SwBackend sw_backend;
    sw_backend.init(width, height);

    AppHost host;
    host.init(&sw_backend, width, height);

    BenchmarkPilot pilot;
    const f64 fixed_dt = 1.0 / 60.0;
    for (i32 i = 0; i < frames; ++i) {
        pilot.update(host.world(), host.mutable_inputs());
        host.tick_frame(fixed_dt);
    }

    const SimWorld& w = host.world();
    std::printf("Headless run complete: %d frames @ %dx%d\n", frames, width, height);
    std::printf("  last frame: sim %.3f ms, CPU raster %.2f ms\n",
                host.telemetry().last_sim_ms, host.telemetry().last_render_ms);
    std::printf("  player: x=%.1f z=%.1f m, airspeed %.1f m/s, score %u, tricks %u\n",
                w.planes.x[0], w.planes.z[0], w.planes.airspeed[0], w.score, w.tricks_completed);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    RunOptions opts;
    bool headless = false;
    bool vsync_set = false;
    i32 headless_frames = 300;

    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        if (std::strcmp(a, "--help") == 0 || std::strcmp(a, "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        } else if (std::strcmp(a, "--sw") == 0 || std::strcmp(a, "--software") == 0 ||
                   std::strcmp(a, "--backend=sw") == 0) {
            opts.force_sw = true;
        } else if (std::strcmp(a, "--backend=gl") == 0) {
            opts.force_sw = false;
        } else if (std::strncmp(a, "--quality=", 10) == 0) {
            if (!parse_quality(a + 10, opts.quality)) {
                std::fprintf(stderr, "Unknown quality '%s' (auto, low, medium, high)\n", a + 10);
                return 2;
            }
        } else if (std::strcmp(a, "--no-vsync") == 0) {
            opts.vsync = false;
            vsync_set = true;
        } else if (std::strcmp(a, "--vsync") == 0) {
            opts.vsync = true;
            vsync_set = true;
        } else if (std::strcmp(a, "--width") == 0 && i + 1 < argc) {
            i32 v = static_cast<i32>(std::atoi(argv[++i]));
            if (v >= 320 && v <= 7680) opts.width = v;
        } else if (std::strcmp(a, "--height") == 0 && i + 1 < argc) {
            i32 v = static_cast<i32>(std::atoi(argv[++i]));
            if (v >= 240 && v <= 4320) opts.height = v;
        } else if (std::strcmp(a, "--benchmark") == 0) {
            opts.benchmark_sec = 60.0f;
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                f32 sec = static_cast<f32>(std::atof(argv[++i]));
                if (sec > 0.0f) opts.benchmark_sec = sec;
            }
        } else if (std::strcmp(a, "--headless") == 0) {
            headless = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                i32 f = static_cast<i32>(std::atoi(argv[++i]));
                if (f > 0) headless_frames = f;
            }
        } else {
            std::fprintf(stderr, "Unknown option: %s (see --help)\n", a);
            return 2;
        }
    }

    if (headless) {
        return run_headless(opts.width, opts.height, headless_frames);
    }

    // Benchmarks measure what the GPU can do, so vsync is off unless explicitly requested
    if (opts.benchmark_sec > 0.0f && !vsync_set) {
        opts.vsync = false;
    }

    return run_native_windowed(opts);
}
