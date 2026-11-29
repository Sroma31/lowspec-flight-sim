#include "core/types.hpp"
#include "platform/app_host.hpp"
#include "render/software/sw_backend.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>

int run_native_windowed(i32 width, i32 height, bool force_sw);

namespace {

void print_usage(const char* exe) {
    std::printf(
        "Usage: %s [options]\n"
        "  --width <px>     Window width in pixels (default: 1280)\n"
        "  --height <px>    Window height in pixels (default: 720)\n"
        "  --backend=<gl|sw> Renderer: OpenGL 3.3 (default, auto-fallback) or CPU software\n"
        "  --sw             Same as --backend=sw\n"
        "  --headless [N]   Run N headless simulation/render frames (default: 300) and exit\n"
        "  --help           Show this help message\n\n"
        "Flight Controls:\n"
        "  W / S            Increase / Decrease throttle (wheel brakes on ground at idle)\n"
        "  Up / Down        Pitch nose down / Pitch nose up\n"
        "  Left / Right     Bank left / Bank right\n"
        "  G                Toggle landing gear (Up / Down)\n"
        "  F                Toggle flaps (0 / 15 deg)\n"
        "  R                Reset aircraft to Runway 09\n"
        "  F2               Toggle wireframe / dirty-rect debug view\n"
        "  F3               Toggle camera follow mode\n"
        "  Esc              Quit\n",
        exe);
}

int run_headless_benchmark(i32 width, i32 height, i32 frames) {
    SwBackend sw_backend;
    sw_backend.init(width, height);

    AppHost host;
    host.init(&sw_backend, width, height);

    // Apply full throttle and slight climb input during automated test run
    host.mutable_inputs().throttle_delta = 1.0f;

    const f64 fixed_dt = 1.0 / 60.0;
    i32 rotate_frame = -1;
    for (i32 i = 0; i < frames; ++i) {
        // Rotate once takeoff speed is reached, hold for 1.5 s, then release
        if (rotate_frame < 0 && host.world().planes.airspeed[0] >= 27.0f) {
            rotate_frame = i;
            host.mutable_inputs().pitch_cmd = 0.45f;
        } else if (rotate_frame >= 0 && i == rotate_frame + 90) {
            host.mutable_inputs().pitch_cmd = 0.0f;
        }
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
    i32 width = 1280;
    i32 height = 720;
    bool force_sw = false;
    bool headless = false;
    i32 headless_frames = 300;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        } else if (std::strcmp(argv[i], "--sw") == 0 || std::strcmp(argv[i], "--software") == 0 ||
                   std::strcmp(argv[i], "--backend=sw") == 0) {
            force_sw = true;
        } else if (std::strcmp(argv[i], "--backend=gl") == 0) {
            force_sw = false;
        } else if (std::strcmp(argv[i], "--width") == 0 && i + 1 < argc) {
            i32 v = static_cast<i32>(std::atoi(argv[++i]));
            if (v >= 320 && v <= 7680) width = v;
        } else if (std::strcmp(argv[i], "--height") == 0 && i + 1 < argc) {
            i32 v = static_cast<i32>(std::atoi(argv[++i]));
            if (v >= 240 && v <= 4320) height = v;
        } else if (std::strcmp(argv[i], "--headless") == 0) {
            headless = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                i32 f = static_cast<i32>(std::atoi(argv[++i]));
                if (f > 0) headless_frames = f;
            }
        } else {
            std::fprintf(stderr, "Unknown option: %s (see --help)\n", argv[i]);
            return 2;
        }
    }

    if (headless) {
        return run_headless_benchmark(width, height, headless_frames);
    }

    return run_native_windowed(width, height, force_sw);
}