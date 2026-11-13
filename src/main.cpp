#include <chrono>
#include <cstdio>
#include <cstring>
#include "core/types.hpp"
#include "sim/sim_world.hpp"

int run_native_windowed(i32 width, i32 height, bool force_sw);

static int run_headless_benchmark() {
    SimWorld world;
    world.init();

    ControlInputs in{};
    in.throttle_delta = 1.0f;
    world.set_inputs(in);

    constexpr u64 TICKS_30_MIN = 60ULL * 60ULL * 30ULL;
    auto t0 = std::chrono::steady_clock::now();

    for (u64 tick = 0; tick < TICKS_30_MIN; ++tick) {
        if (tick == 180) { in.pitch_cmd = 0.65f; world.set_inputs(in); }
        else if (tick == 420) { in.pitch_cmd = 0.05f; in.roll_cmd = 0.25f; world.set_inputs(in); }
        world.step(1.0f / 60.0f);
    }

    auto t1 = std::chrono::steady_clock::now();
    f64 elapsed_ms = std::chrono::duration<f64, std::milli>(t1 - t0).count();
    const SimSnapshot& snap = world.latest_snapshot();

    std::printf("=== HEADLESS DETERMINISTIC FLIGHT BENCHMARK ===\n");
    std::printf("Simulated Time : 30.0 min (%llu ticks @ 60 Hz)\n", static_cast<unsigned long long>(TICKS_30_MIN));
    std::printf("Wall-Clock Time: %.2f ms (%.0fx real-time)\n", elapsed_ms, (30.0 * 60.0 * 1000.0) / elapsed_ms);
    std::printf("Final Position : X=%.1f m, Y=%.1f m, ALT=%.1f m, SPD=%.1f m/s\n",
                snap.planes[0].x, snap.planes[0].y, snap.planes[0].z, snap.planes[0].airspeed);
    return 0;
}

int main(int argc, char** argv) {
    bool force_sw = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--headless") == 0) return run_headless_benchmark();
        if (std::strcmp(argv[i], "--backend=sw") == 0) force_sw = true;
    }
    return run_native_windowed(1280, 720, force_sw);
}