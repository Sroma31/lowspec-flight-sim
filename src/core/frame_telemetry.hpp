#pragma once

#include "types.hpp"

// Pure in-memory frame & timing telemetry (avoids disk I/O stalls during gameplay)
struct FrameTelemetry {
    static constexpr u32 HISTORY_SIZE = 120;

    f64 frame_ms_history[HISTORY_SIZE] = {};
    u32 cursor = 0;

    f64 last_frame_ms = 16.67;
    f64 last_sim_ms = 0.0;
    f64 last_render_ms = 0.0;
    f64 dt_remainder_sec = 0.0;

    // GPU time per render pass from timer queries (ms). Negative = not available.
    f64 gpu_shadow_ms = -1.0;
    f64 gpu_scene_ms  = -1.0;
    f64 gpu_post_ms   = -1.0; // MSAA resolve + upscale blit
    f64 gpu_hud_ms    = -1.0;
    f64 gpu_total_ms  = -1.0;

    u32 dirty_rect_count = 0;
    f32 dirty_pixel_pct = 0.0f;

    void record_frame(f64 frame_ms, f64 sim_ms, f64 render_ms, f64 remainder_sec) {
        last_frame_ms = frame_ms;
        last_sim_ms = sim_ms;
        last_render_ms = render_ms;
        dt_remainder_sec = remainder_sec;
        frame_ms_history[cursor] = frame_ms;
        cursor = (cursor + 1) % HISTORY_SIZE;
    }

    f32 avg_fps() const {
        f64 sum = 0.0;
        u32 valid = 0;
        for (u32 i = 0; i < HISTORY_SIZE; ++i) {
            if (frame_ms_history[i] > 0.001) {
                sum += frame_ms_history[i];
                ++valid;
            }
        }
        if (valid == 0) return 60.0f;
        f64 avg_ms = sum / static_cast<f64>(valid);
        return static_cast<f32>(1000.0 / avg_ms);
    }
};