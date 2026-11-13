#pragma once

#include "../render_backend.hpp"
#include "dirty_rects.hpp"
#include <vector>

class SwBackend : public IRenderBackend {
public:
    bool init(i32 width, i32 height) override;
    void resize(i32 width, i32 height) override;
    void render(const SimSnapshot& snap,
                f32 alpha,
                const RenderDebugFlags& flags,
                FrameTelemetry& telemetry) override;

    const u32* framebuffer_argb() const override { return front_buffer_.data(); }
    i32 width() const override { return width_; }
    i32 height() const override { return height_; }

    const DirtyRectTracker& dirty_tracker() const { return curr_dirty_; }

private:
    f32 sample_terrain_height(f32 wx, f32 wy) const;
    u32 sample_terrain_color(f32 wx, f32 wy, f32 h, f32 dist, f32 time_sec) const;

    bool project_point_3d(f32 wx, f32 wy, f32 wz,
                          f32 cam_x, f32 cam_y, f32 cam_z,
                          f32 cos_y, f32 sin_y,
                          f32 cos_r, f32 sin_r,
                          f32 horizon_y, f32 focal,
                          i32& out_sx, i32& out_sy, f32& out_depth) const;

    void draw_player_aircraft(i32 cx, i32 cy, f32 roll, f32 pitch, f32 throttle,
                              f32 airspeed, f32 flaps, bool stalled);

    void fill_rect(i32 x0, i32 y0, i32 x1, i32 y1, u32 color, u8 alpha = 255);
    void draw_rect_outline(i32 x0, i32 y0, i32 x1, i32 y1, u32 color);
    void fill_circle(i32 cx, i32 cy, i32 radius, u32 color, u8 alpha = 255);
    void draw_ellipse_ring(i32 cx, i32 cy, i32 rx, i32 ry, u32 color);
    void draw_line(i32 x0, i32 y0, i32 x1, i32 y1, u32 color);
    void fill_triangle(i32 x0, i32 y0, i32 x1, i32 y1, i32 x2, i32 y2, u32 color);
    void draw_text(i32 x, i32 y, const char* str, u32 color, i32 scale = 1);

    i32 width_ = 0;
    i32 height_ = 0;

    std::vector<u32> front_buffer_;
    std::vector<i32> y_buffer_; // Per-column occlusion buffer for Comanche-style voxel terrain

    DirtyRectTracker curr_dirty_;
};