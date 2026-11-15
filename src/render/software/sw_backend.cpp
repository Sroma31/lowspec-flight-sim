#include "sw_backend.hpp"
#include "../../core/terrain.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

struct Glyph5x7 {
    char ch;
    u8 cols[5];
};

constexpr Glyph5x7 FONT_5X7[] = {
    {' ', {0x00,0x00,0x00,0x00,0x00}}, {'-', {0x08,0x08,0x08,0x08,0x08}},
    {'.', {0x00,0x60,0x60,0x00,0x00}}, {':', {0x00,0x36,0x36,0x00,0x00}},
    {'/', {0x20,0x10,0x08,0x04,0x02}}, {'!', {0x00,0x00,0x5F,0x00,0x00}},
    {'+', {0x08,0x08,0x3E,0x08,0x08}}, {'%', {0x23,0x13,0x08,0x64,0x62}},
    {'(', {0x00,0x1C,0x22,0x41,0x00}}, {')', {0x00,0x41,0x22,0x1C,0x00}},
    {'[', {0x00,0x7F,0x41,0x41,0x00}}, {']', {0x00,0x41,0x41,0x7F,0x00}},
    {'0', {0x3E,0x51,0x49,0x45,0x3E}}, {'1', {0x00,0x42,0x7F,0x40,0x00}},
    {'2', {0x42,0x61,0x51,0x49,0x46}}, {'3', {0x21,0x41,0x45,0x4B,0x31}},
    {'4', {0x18,0x14,0x12,0x7F,0x10}}, {'5', {0x27,0x45,0x45,0x45,0x39}},
    {'6', {0x3C,0x4A,0x49,0x49,0x30}}, {'7', {0x01,0x71,0x09,0x05,0x03}},
    {'8', {0x36,0x49,0x49,0x49,0x36}}, {'9', {0x06,0x49,0x49,0x29,0x1E}},
    {'A', {0x7E,0x11,0x11,0x11,0x7E}}, {'B', {0x7F,0x49,0x49,0x49,0x36}},
    {'C', {0x3E,0x41,0x41,0x41,0x22}}, {'D', {0x7F,0x41,0x41,0x22,0x1C}},
    {'E', {0x7F,0x49,0x49,0x49,0x41}}, {'F', {0x7F,0x09,0x09,0x09,0x01}},
    {'G', {0x3E,0x41,0x49,0x49,0x7A}}, {'H', {0x7F,0x08,0x08,0x08,0x7F}},
    {'I', {0x00,0x41,0x7F,0x41,0x00}}, {'J', {0x20,0x40,0x41,0x3F,0x01}},
    {'K', {0x7F,0x08,0x14,0x22,0x41}}, {'L', {0x7F,0x40,0x40,0x40,0x40}},
    {'M', {0x7F,0x02,0x0C,0x02,0x7F}}, {'N', {0x7F,0x04,0x08,0x10,0x7F}},
    {'O', {0x3E,0x41,0x41,0x41,0x3E}}, {'P', {0x7F,0x09,0x09,0x09,0x06}},
    {'Q', {0x3E,0x41,0x51,0x21,0x5E}}, {'R', {0x7F,0x09,0x19,0x29,0x46}},
    {'S', {0x46,0x49,0x49,0x49,0x31}}, {'T', {0x01,0x01,0x7F,0x01,0x01}},
    {'U', {0x3F,0x40,0x40,0x40,0x3F}}, {'V', {0x1F,0x20,0x40,0x20,0x1F}},
    {'W', {0x3F,0x40,0x38,0x40,0x3F}}, {'X', {0x63,0x14,0x08,0x14,0x63}},
    {'Y', {0x07,0x08,0x70,0x08,0x07}}, {'Z', {0x61,0x51,0x49,0x45,0x43}}
};

const u8* lookup_glyph(char c) {
    if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    for (const auto& g : FONT_5X7) {
        if (g.ch == c) return g.cols;
    }
    return FONT_5X7[0].cols;
}

inline u32 lerp_color(u32 c0, u32 c1, f32 t) {
    u32 a = static_cast<u32>(clampf(t, 0.0f, 1.0f) * 255.0f);
    return blend_argb(c0, c1, static_cast<u8>(a));
}

// Fast deterministic trigonometric heightfield for island hills & distant mountains
inline f32 mountain_ridge(f32 wx, f32 wy) {
    f32 n1 = std::sin(wx * 0.0065f) * std::cos(wy * 0.0065f);
    f32 n2 = std::sin((wx + wy) * 0.014f + 1.1f) * 0.5f;
    f32 n3 = std::cos((wx - wy) * 0.029f) * 0.25f;
    return n1 + n2 + n3;
}

} // namespace

bool SwBackend::init(i32 width, i32 height) {
    resize(width, height);
    return true;
}

void SwBackend::resize(i32 width, i32 height) {
    if (width <= 0) width = 640;
    if (height <= 0) height = 360;
    width_ = width;
    height_ = height;
    const size_t total = static_cast<size_t>(width_) * static_cast<size_t>(height_);
    front_buffer_.assign(total, pack_argb(255, 115, 175, 235));
    y_buffer_.assign(static_cast<size_t>(width_), height_);
    curr_dirty_.reset(width_, height_);
}

f32 SwBackend::sample_terrain_height(f32 wx, f32 wy) const {
    return terrain_height_at(wx, wy);
}

u32 SwBackend::sample_terrain_color(f32 wx, f32 wy, f32 h, f32 dist, f32 time_sec) const {
    const u32 col_fog        = pack_argb(255, 178, 212, 242);
    const u32 col_ocean_deep = pack_argb(255, 18, 68, 128);
    const u32 col_ocean_mid  = pack_argb(255, 28, 98, 165);
    const u32 col_shallow    = pack_argb(255, 52, 162, 188);
    const u32 col_sand       = pack_argb(255, 224, 204, 148);
    const u32 col_grass_dark = pack_argb(255, 48, 114, 56);
    const u32 col_grass_lite = pack_argb(255, 74, 146, 72);
    const u32 col_forest     = pack_argb(255, 32, 86, 44);
    const u32 col_rock       = pack_argb(255, 118, 114, 108);
    const u32 col_snow       = pack_argb(255, 242, 246, 252);
    const u32 col_asphalt    = pack_argb(255, 48, 52, 58);
    const u32 col_marking    = pack_argb(255, 238, 242, 246);

    u32 base = col_ocean_deep;

    // 1. Runway 09 (-230..230 X, -26..26 Y)
    if (h < 0.5f && wx >= -230.0f && wx <= 230.0f && wy >= -26.0f && wy <= 26.0f) {
        base = col_asphalt;
        bool center_dash = (std::fabs(wy) < 1.8f) && ((static_cast<i32>(wx + 300.0f) % 34) < 18);
        bool edge_stripe = (std::fabs(wy) > 22.0f && std::fabs(wy) < 24.5f);
        bool threshold   = (std::fabs(wx) > 202.0f && std::fabs(wx) < 222.0f) &&
                           ((static_cast<i32>(wy + 30.0f) % 6) < 3);
        if (center_dash || edge_stripe || threshold) {
            base = col_marking;
        }
    } else if (h > 0.2f) {
        // Elevated terrain coloring by altitude & slope-like procedural variation
        if (h > 92.0f) {
            base = col_snow;
        } else if (h > 52.0f) {
            base = col_rock;
        } else {
            f32 patch = std::sin(wx * 0.045f) * std::cos(wy * 0.045f);
            base = (patch > 0.25f) ? col_forest : ((patch > -0.25f) ? col_grass_dark : col_grass_lite);
        }
    } else {
        // Sea-level island vs beach vs ocean
        f32 r = std::sqrt(wx * wx + wy * wy);
        f32 coast_r = 680.0f + std::sin(wx * 0.008f) * 55.0f + std::cos(wy * 0.009f) * 55.0f;

        if (r < coast_r - 22.0f) {
            f32 patch = std::sin(wx * 0.04f) * std::cos(wy * 0.04f);
            base = (patch > 0.35f) ? col_forest : ((patch > -0.2f) ? col_grass_lite : col_grass_dark);
        } else if (r < coast_r) {
            base = col_sand;
        } else if (r < coast_r + 55.0f) {
            base = col_shallow;
        } else {
            f32 wave = std::sin(wx * 0.035f + time_sec * 1.8f) + std::cos(wy * 0.045f - time_sec * 1.3f);
            base = (wave > 0.65f) ? col_ocean_mid : col_ocean_deep;
        }
    }

    // Distance atmospheric aerial perspective fog
    f32 fog_t = clampf((dist - 450.0f) / 1850.0f, 0.0f, 0.92f);
    return lerp_color(base, col_fog, fog_t * fog_t);
}

bool SwBackend::project_point_3d(f32 wx, f32 wy, f32 wz,
                                 f32 cam_x, f32 cam_y, f32 cam_z,
                                 f32 cos_y, f32 sin_y,
                                 f32 cos_r, f32 sin_r,
                                 f32 horizon_y, f32 focal,
                                 i32& out_sx, i32& out_sy, f32& out_depth) const {
    f32 dx = wx - cam_x;
    f32 dy = wy - cam_y;

    // Transform into camera space (forward = +X, right = +Y)
    f32 forward = dx * cos_y + dy * sin_y;
    f32 right   = -dx * sin_y + dy * cos_y;
    if (forward <= 6.0f) return false;

    f32 inv_z = focal / forward;
    f32 px = right * inv_z;
    f32 py = (cam_z - wz) * inv_z;

    // Apply camera roll around screen center
    f32 rx = px * cos_r - py * sin_r;
    f32 ry = px * sin_r + py * cos_r;

    out_sx = (width_ / 2) + static_cast<i32>(rx);
    out_sy = static_cast<i32>(horizon_y + ry);
    out_depth = forward;
    return true;
}

void SwBackend::render(const SimSnapshot& snap,
                       f32 alpha,
                       const RenderDebugFlags& flags,
                       FrameTelemetry& telemetry) {
    if (width_ <= 0 || height_ <= 0) return;

    curr_dirty_.reset(width_, height_);
    curr_dirty_.mark_full_screen(); // Full-screen 3D perspective sweep

    // 1. Interpolated player state for smooth chase camera
    f32 px = 0.0f, py = 0.0f, pz = 0.0f;
    f32 yaw = 0.0f, pitch = 0.0f, roll = 0.0f;
    f32 airspeed = 0.0f, throttle = 0.0f, flaps = 0.0f, fuel = 1.0f;
    bool stalled = false;

    if (snap.plane_count > 0) {
        const RenderPlane& pl = snap.planes[0];
        px = lerpf(pl.prev_x, pl.x, alpha);
        py = lerpf(pl.prev_y, pl.y, alpha);
        pz = lerpf(pl.prev_z, pl.z, alpha);
        yaw = pl.yaw;
        pitch = pl.pitch;
        roll = pl.roll;
        airspeed = pl.airspeed;
        throttle = pl.throttle;
        flaps = pl.flaps;
        fuel = clampf(pl.fuel, 0.0f, 1.0f);
        stalled = (pl.stalled != 0);
    }

    // Chase camera positioned behind and slightly above the aircraft
    f32 cos_y = std::cos(yaw);
    f32 sin_y = std::sin(yaw);
    f32 cam_dist = 34.0f;
    f32 cam_x = px - cos_y * cam_dist;
    f32 cam_y = py - sin_y * cam_dist;
    f32 cam_z = std::max(7.5f, pz + 9.5f - std::sin(pitch) * 10.0f);

    f32 cam_roll = roll * 0.55f; // Subtle camera bank for strong spatial feel
    f32 cos_r = std::cos(-cam_roll);
    f32 sin_r = std::sin(-cam_roll);

    f32 focal = static_cast<f32>(width_) * 0.62f;
    f32 horizon_y = static_cast<f32>(height_) * 0.43f + std::sin(pitch) * focal * 0.72f;
    f32 time_sec = static_cast<f32>(snap.tick) * 0.0166667f;

    // 2. Render Tilted Sky Gradient & Horizon Glow
    const u32 sky_zenith  = pack_argb(255, 24, 78, 158);
    const u32 sky_mid     = pack_argb(255, 86, 152, 224);
    const u32 sky_horizon = pack_argb(255, 184, 216, 244);
    const u32 sea_base    = pack_argb(255, 20, 74, 136);

    f32 half_w = static_cast<f32>(width_) * 0.5f;
    f32 tan_r = std::tan(cam_roll);

    for (i32 y = 0; y < height_; ++y) {
        u32* row = front_buffer_.data() + static_cast<size_t>(y) * static_cast<size_t>(width_);
        for (i32 x = 0; x < width_; ++x) {
            f32 local_hor = horizon_y + (static_cast<f32>(x) - half_w) * tan_r;
            f32 dy = local_hor - static_cast<f32>(y);
            if (dy >= 0.0f) {
                f32 t = clampf(dy / (static_cast<f32>(height_) * 0.55f), 0.0f, 1.0f);
                row[x] = (t < 0.45f)
                       ? lerp_color(sky_horizon, sky_mid, t / 0.45f)
                       : lerp_color(sky_mid, sky_zenith, (t - 0.45f) / 0.55f);
            } else {
                row[x] = sea_base;
            }
        }
    }

    // Sun disc in the sky
    i32 sun_x, sun_y;
    f32 sun_d;
    if (project_point_3d(cam_x + 1800.0f, cam_y - 900.0f, cam_z + 620.0f,
                         cam_x, cam_y, cam_z, cos_y, sin_y, cos_r, sin_r,
                         horizon_y, focal, sun_x, sun_y, sun_d)) {
        fill_circle(sun_x, sun_y, 34, pack_argb(255, 255, 242, 195), 75);
        fill_circle(sun_x, sun_y, 18, pack_argb(255, 255, 250, 225), 220);
    }

    // 3. Comanche-style Voxel Space Front-to-Back Terrain Raycasting
    // Horizontal column step = 2px on low-spec for ultra-fast CPU fill with crisp detail
    const i32 col_step = 2;
    f32 cos_cr = std::cos(cam_roll);
    f32 sin_cr = std::sin(cam_roll);

    for (i32 sx = 0; sx < width_; sx += col_step) {
        i32 y_top = height_; // Occlusion horizon per column (front-to-back)
        f32 screen_dx = static_cast<f32>(sx) - half_w;

        // Ray march from near plane to far horizon with adaptive step size
        f32 dist = 16.0f;
        f32 step_d = 3.5f;

        while (dist < 2300.0f && y_top > 0) {
            // Un-roll screen column direction into camera plane
            f32 right_norm = (screen_dx * cos_cr) / focal;
            f32 ray_x = cos_y - sin_y * right_norm;
            f32 ray_y = sin_y + cos_y * right_norm;

            f32 wx = cam_x + ray_x * dist;
            f32 wy = cam_y + ray_y * dist;

            f32 h = sample_terrain_height(wx, wy);

            // Project column top onto screen with camera roll
            f32 py_cam = (cam_z - h) * (focal / dist);
            f32 sy_f = horizon_y + screen_dx * sin_cr + py_cam * cos_cr;
            i32 sy = static_cast<i32>(sy_f);

            if (sy < y_top) {
                u32 col = sample_terrain_color(wx, wy, h, dist, time_sec);
                // Simple directional sun shading on mountain slopes
                if (h > 1.0f) {
                    f32 h_sun = sample_terrain_height(wx + 8.0f, wy - 8.0f);
                    f32 slope = clampf((h - h_sun) * 0.045f, -0.35f, 0.35f);
                    if (slope > 0.0f) {
                        col = lerp_color(col, pack_argb(255, 255, 250, 230), slope);
                    } else {
                        col = lerp_color(col, pack_argb(255, 18, 28, 48), -slope);
                    }
                }

                i32 draw_y0 = std::max(0, sy);
                i32 draw_y1 = std::min(height_, y_top);
                for (i32 y = draw_y0; y < draw_y1; ++y) {
                    u32* row = front_buffer_.data() + static_cast<size_t>(y) * static_cast<size_t>(width_);
                    row[sx] = col;
                    if (sx + 1 < width_) row[sx + 1] = col;
                }
                y_top = draw_y0;
            }

            dist += step_d;
            step_d *= 1.018f; // Perspective step growth
        }

        for (i32 k = 0; k < col_step && (sx + k) < width_; ++k) {
            y_buffer_[sx + k] = y_top;
        }
    }

    // 4. Render 3D Perspective Stunt Circuit Obstacles & Ground Pylons
    for (u32 i = 0; i < snap.obstacle_count; ++i) {
        const RenderObstacle& ob = snap.obstacles[i];
        if (static_cast<ObstacleType>(ob.type) == ObstacleType::HangarTunnel && !ob.is_next) continue;
        i32 rx, ry, gx, gy;
        f32 depth, gdepth;
        if (!project_point_3d(ob.x, ob.y, ob.z,
                              cam_x, cam_y, cam_z, cos_y, sin_y, cos_r, sin_r,
                              horizon_y, focal, rx, ry, depth)) {
            continue;
        }
        if (depth > 2100.0f) continue;

        i32 rad_px = static_cast<i32>((ob.radius * focal) / depth);
        if (rad_px < 4) rad_px = 4;
        if (rad_px > 260) rad_px = 260;

        u32 col = ob.is_next ? pack_argb(255, 255, 215, 40)
                : (ob.passed ? pack_argb(255, 75, 235, 120)
                             : pack_argb(255, 80, 205, 255));

        if (project_point_3d(ob.x, ob.y, sample_terrain_height(ob.x, ob.y),
                             cam_x, cam_y, cam_z, cos_y, sin_y, cos_r, sin_r,
                             horizon_y, focal, gx, gy, gdepth)) {
            draw_line(gx, gy, rx, ry, pack_argb(255, 190, 205, 220));
        }

        draw_ellipse_ring(rx, ry, rad_px, rad_px, col);
        if (rad_px > 10) {
            draw_ellipse_ring(rx, ry, rad_px - 2, rad_px - 2, col);
        }
    }

    // 5. Render AI Patrol Aircraft in 3D Perspective
    for (u32 i = 1; i < snap.plane_count; ++i) {
        const RenderPlane& ai = snap.planes[i];
        f32 ax = lerpf(ai.prev_x, ai.x, alpha);
        f32 ay = lerpf(ai.prev_y, ai.y, alpha);
        f32 az = lerpf(ai.prev_z, ai.z, alpha);

        i32 sx, sy;
        f32 depth;
        if (!project_point_3d(ax, ay, az,
                              cam_x, cam_y, cam_z, cos_y, sin_y, cos_r, sin_r,
                              horizon_y, focal, sx, sy, depth)) {
            continue;
        }
        i32 span = std::max(5, static_cast<i32>((14.0f * focal) / depth));
        fill_triangle(sx, sy - span / 3, sx - span, sy + span / 4, sx + span, sy + span / 4,
                      pack_argb(255, 245, 120, 55));
        fill_circle(sx, sy, std::max(2, span / 4), pack_argb(255, 255, 235, 210));
    }

    // 6. Render Volumetric Multi-Puff Clouds in 3D Perspective
    for (u32 i = 0; i < snap.cloud_count; ++i) {
        const RenderCloud& cl = snap.clouds[i];
        f32 cx_w = lerpf(cl.prev_x, cl.x, alpha);
        f32 cy_w = lerpf(cl.prev_y, cl.y, alpha);

        i32 sx, sy;
        f32 depth;
        if (!project_point_3d(cx_w, cy_w, cl.z,
                              cam_x, cam_y, cam_z, cos_y, sin_y, cos_r, sin_r,
                              horizon_y, focal, sx, sy, depth)) {
            continue;
        }
        if (depth > 2000.0f) continue;

        i32 r = std::max(6, static_cast<i32>((cl.scale * focal) / depth));
        if (sx < -r * 2 || sx > width_ + r * 2) continue;

        fill_circle(sx - r / 2, sy + r / 6, (r * 3) / 4, pack_argb(255, 210, 224, 240), 130);
        fill_circle(sx + r / 2, sy + r / 6, (r * 3) / 4, pack_argb(255, 215, 228, 242), 130);
        fill_circle(sx, sy - r / 6, r, pack_argb(255, 248, 252, 255), 150);
    }

    // 7. Render Player Ground Shadow & Detailed Foreground Chase Aircraft
    if (snap.plane_count > 0) {
        f32 ground_h = sample_terrain_height(px, py);
        i32 sh_x, sh_y;
        f32 sh_d;
        if (project_point_3d(px, py, ground_h,
                             cam_x, cam_y, cam_z, cos_y, sin_y, cos_r, sin_r,
                             horizon_y, focal, sh_x, sh_y, sh_d)) {
            f32 alt_above = std::max(0.0f, pz - ground_h);
            i32 sh_rad = std::max(6, static_cast<i32>(38.0f / (1.0f + alt_above * 0.03f)));
            fill_circle(sh_x, sh_y, sh_rad, pack_argb(255, 12, 20, 18), 115);
        }

        i32 plane_cx = width_ / 2;
        i32 plane_cy = static_cast<i32>(height_ * 0.69f) - static_cast<i32>(std::sin(pitch) * 28.0f);
        f32 effective_throttle = (fuel > 0.001f) ? throttle : 0.0f;
        draw_player_aircraft(plane_cx, plane_cy, roll * 0.65f, pitch,
                             effective_throttle, airspeed, flaps, stalled);
    }

    // 8. Center Pitch Ladder / Flight Path Reticle
    i32 hud_cx = width_ / 2;
    i32 hud_cy = height_ / 2;
    u32 reticle_col = pack_argb(255, 90, 245, 165);
    draw_line(hud_cx - 24, hud_cy, hud_cx - 8, hud_cy, reticle_col);
    draw_line(hud_cx + 8, hud_cy, hud_cx + 24, hud_cy, reticle_col);
    draw_line(hud_cx, hud_cy - 12, hud_cx, hud_cy - 4, reticle_col);

    // Roll / Bank Alignment Indicator for Knife-Edge Stunt Gates
    if (snap.obstacle_count > 0 && snap.current_gate_idx < snap.obstacle_count) {
        const RenderObstacle& next_ob = snap.obstacles[snap.current_gate_idx];
        if (static_cast<ObstacleType>(next_ob.type) == ObstacleType::KnifeEdgeGate && snap.plane_count > 0) {
            f32 dx = next_ob.x - px, dy = next_ob.y - py, dz = next_ob.z - pz;
            f32 dist_gate = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (dist_gate < 850.0f) {
                f32 player_roll = snap.planes[0].roll;
                f32 target_r = next_ob.target_roll;
                f32 roll_diff = std::fabs(wrap_angle(player_roll - target_r));
                bool aligned = (roll_diff <= (22.0f * PI_F / 180.0f));
                u32 align_col = aligned ? pack_argb(255, 60, 245, 110) : pack_argb(255, 255, 185, 45);

                f32 c_rot = std::cos(-target_r);
                f32 s_rot = std::sin(-target_r);
                draw_line(hud_cx - static_cast<i32>(42.0f * c_rot), hud_cy - static_cast<i32>(42.0f * s_rot),
                          hud_cx - static_cast<i32>(24.0f * c_rot), hud_cy - static_cast<i32>(24.0f * s_rot), align_col);
                draw_line(hud_cx + static_cast<i32>(24.0f * c_rot), hud_cy + static_cast<i32>(24.0f * s_rot),
                          hud_cx + static_cast<i32>(42.0f * c_rot), hud_cy + static_cast<i32>(42.0f * s_rot), align_col);
                draw_text(hud_cx - 44, hud_cy - 30, aligned ? "BANK ALIGNED: 2X" : "ALIGN WINGS", align_col, 1);
            }
        }
    }

    // 9. Glass-Cockpit HUD (Top-Left, with Fuel Gauge & Mode Indicator)
    fill_rect(10, 10, 365, 142, pack_argb(255, 10, 18, 30), 195);
    draw_rect_outline(10, 10, 365, 142, pack_argb(255, 70, 145, 215));

    if (snap.plane_count > 0) {
        const RenderPlane& pl = snap.planes[0];
        i32 hdg = static_cast<i32>((pl.yaw * 180.0f / PI_F) + 360.0f) % 360;
        i32 fuel_pct = static_cast<i32>(fuel * 100.0f + 0.5f);
        bool low_fuel = (fuel <= 0.22f);
        bool crit_fuel = (fuel <= 0.12f);

        char line1[64], line2[64], line3[64], line4[64], fuel_lbl[40];
        std::snprintf(line1, sizeof(line1), "SPD:%3.0f KT  ALT:%4.0f M  HDG:%03d",
                      pl.airspeed * 1.94f, pl.z, hdg);
        std::snprintf(line2, sizeof(line2), "THR:%3.0f%%   FLP:%s   TRICKS:%u  SCORE:%u",
                      pl.throttle * 100.0f, pl.flaps > 0.5f ? "15" : "00",
                      snap.gates_cleared, snap.score);
        std::snprintf(line3, sizeof(line3), "%s",
                      pl.stalled ? "!! STALL WARNING - LOWER NOSE !!" : snap.status_msg);

        bool alert = pl.stalled || crit_fuel ||
                     (std::strncmp(snap.status_msg, "!!", 2) == 0) ||
                     (std::strstr(snap.status_msg, "NO FUEL") != nullptr) ||
                     (std::strstr(snap.status_msg, "ENGINE OUT") != nullptr) ||
                     (std::strstr(snap.status_msg, "OUT OF FUEL") != nullptr);

        draw_text(18, 18, line1, pack_argb(255, 120, 245, 180), 1);
        draw_text(18, 34, line2, pack_argb(255, 225, 238, 252), 1);

        // Fuel Gauge Bar + Percentage + Active Mode
        u32 fuel_col = crit_fuel ? pack_argb(255, 255, 65, 65)
                     : (low_fuel ? pack_argb(255, 255, 198, 45)
                                 : pack_argb(255, 60, 235, 145));
        draw_text(18, 52, "FUEL:", pack_argb(255, 215, 235, 250), 1);
        const i32 gx0 = 52, gy0 = 51, gx1 = 162, gy1 = 59;
        fill_rect(gx0, gy0, gx1, gy1, pack_argb(255, 20, 32, 48));
        if (fuel > 0.001f) {
            i32 fill_x1 = gx0 + 1 + static_cast<i32>(fuel * static_cast<f32>(gx1 - gx0 - 2));
            fill_rect(gx0 + 1, gy0 + 1, fill_x1, gy1 - 1, fuel_col);
        }
        for (i32 q = 1; q <= 3; ++q) {
            i32 tx = gx0 + ((gx1 - gx0) * q) / 4;
            draw_line(tx, gy0 + 1, tx, gy1 - 1, pack_argb(255, 10, 18, 30));
        }
        draw_rect_outline(gx0, gy0, gx1, gy1,
                          crit_fuel ? pack_argb(255, 255, 85, 85) : pack_argb(255, 90, 175, 235));

        const char* mode_tag = (fuel <= 0.001f) ? "ENGINE OUT"
                             : (pl.gear > 0.5f) ? "LAND MODE"
                                                : "STUNT MODE";
        std::snprintf(fuel_lbl, sizeof(fuel_lbl), "%3d%% [%s]", fuel_pct, mode_tag);
        draw_text(168, 52, fuel_lbl, fuel_col, 1);

        draw_text(18, 70, line3, alert ? pack_argb(255, 255, 85, 85) : pack_argb(255, 255, 215, 95), 1);

        // Combo & stunt callout
        std::snprintf(line4, sizeof(line4), "COMBO: x%u", snap.combo_multiplier);
        draw_text(18, 88, line4, pack_argb(255, 255, 215, 45), 1);
        if (snap.combo_timer > 0.0f) {
            i32 fill_w = static_cast<i32>(clampf(snap.combo_timer / 6.5f, 0.0f, 1.0f) * 80.0f);
            fill_rect(95, 90, 95 + fill_w, 96, pack_argb(255, 255, 215, 45));
        }
        if (snap.stunt_callout_timer > 0.0f && snap.stunt_callout[0] != '\0') {
            draw_text(18, 106, snap.stunt_callout, pack_argb(255, 90, 245, 215), 1);
        }

        draw_text(18, 124, "[W/S] THR [ARROWS] STICK [G] GEAR [F] FLAPS [R] RESET", pack_argb(255, 155, 182, 212), 1);
    }

    // 10. Top-Right CPU Architecture Telemetry
    i32 rx0 = width_ - 290;
    if (rx0 > 375) {
        fill_rect(rx0, 10, width_ - 10, 68, pack_argb(255, 10, 18, 30), 195);
        draw_rect_outline(rx0, 10, width_ - 10, 68, pack_argb(255, 70, 145, 215));
        char perf1[64], perf2[64], perf3[64];
        std::snprintf(perf1, sizeof(perf1), "VOXEL/MODE7 CPU | FPS:%5.1f", telemetry.avg_fps());
        std::snprintf(perf2, sizeof(perf2), "SIM:60HZ (%.2fMS)  RASTER:%.2fMS",
                      telemetry.last_sim_ms, telemetry.last_render_ms);
        std::snprintf(perf3, sizeof(perf3), "RES:%dx%d  AEROBATIC STUNT", width_, height_);
        draw_text(rx0 + 8, 18, perf1, pack_argb(255, 110, 230, 255), 1);
        draw_text(rx0 + 8, 34, perf2, pack_argb(255, 255, 200, 100), 1);
        draw_text(rx0 + 8, 50, perf3, pack_argb(255, 185, 208, 230), 1);
    }

    // 11. Tactical Mini-Radar (Bottom-Right, with Refueling Ramp Marker)
    i32 rad_r = 52;
    i32 rad_cx = width_ - rad_r - 16;
    i32 rad_cy = height_ - rad_r - 16;
    if (rad_cx > 120 && rad_cy > 140) {
        fill_circle(rad_cx, rad_cy, rad_r, pack_argb(255, 10, 22, 34), 195);
        draw_ellipse_ring(rad_cx, rad_cy, rad_r, rad_r, pack_argb(255, 70, 155, 225));
        draw_ellipse_ring(rad_cx, rad_cy, rad_r / 2, rad_r / 2, pack_argb(255, 40, 90, 135));

        const f32 radar_scale = static_cast<f32>(rad_r) / 2100.0f;
        // Runway line on radar
        draw_line(rad_cx - static_cast<i32>(230.0f * radar_scale), rad_cy,
                  rad_cx + static_cast<i32>(230.0f * radar_scale), rad_cy,
                  pack_argb(255, 160, 170, 180));

        // North refueling ramp pad marker
        u32 ramp_col = (fuel < 0.25f) ? pack_argb(255, 255, 198, 45) : pack_argb(255, 80, 215, 255);
        draw_line(rad_cx - static_cast<i32>(140.0f * radar_scale),
                  rad_cy + static_cast<i32>(56.0f * radar_scale),
                  rad_cx + static_cast<i32>(115.0f * radar_scale),
                  rad_cy + static_cast<i32>(56.0f * radar_scale),
                  ramp_col);

        // Obstacles on radar
        for (u32 i = 0; i < snap.obstacle_count; ++i) {
            i32 bx = rad_cx + static_cast<i32>(snap.obstacles[i].x * radar_scale);
            i32 by = rad_cy + static_cast<i32>(snap.obstacles[i].y * radar_scale);
            u32 bcol = snap.obstacles[i].is_next ? pack_argb(255, 255, 220, 50)
                     : (snap.obstacles[i].passed ? pack_argb(255, 65, 225, 120)
                                                 : pack_argb(255, 70, 195, 255));
            fill_circle(bx, by, snap.obstacles[i].is_next ? 3 : 2, bcol);
        }

        // Player blip & heading vector on radar
        i32 pbx = rad_cx + static_cast<i32>(px * radar_scale);
        i32 pby = rad_cy + static_cast<i32>(py * radar_scale);
        fill_circle(pbx, pby, 3, pack_argb(255, 90, 255, 130));
        draw_line(pbx, pby,
                  pbx + static_cast<i32>(std::cos(yaw) * 10.0f),
                  pby + static_cast<i32>(std::sin(yaw) * 10.0f),
                  pack_argb(255, 90, 255, 130));
    }

    if (flags.show_dirty_rects) {
        draw_rect_outline(2, 2, width_ - 3, height_ - 3, pack_argb(255, 255, 45, 215));
    }

    telemetry.dirty_rect_count = 1;
    telemetry.dirty_pixel_pct = 100.0f;
}

void SwBackend::draw_player_aircraft(i32 cx, i32 cy, f32 roll, f32 pitch, f32 throttle,
                                     f32 airspeed, f32 flaps, bool stalled) {
    f32 cr = std::cos(roll);
    f32 sr = std::sin(roll);
    f32 pitch_lift = -std::sin(pitch) * 18.0f;

    auto xform = [&](f32 lx, f32 ly, i32& ox, i32& oy) {
        ox = cx + static_cast<i32>(lx * cr - ly * sr);
        oy = cy + static_cast<i32>(lx * sr + ly * cr);
    };

    const u32 col_wing_top   = stalled ? pack_argb(255, 235, 65, 65) : pack_argb(255, 228, 236, 246);
    const u32 col_wing_shade = stalled ? pack_argb(255, 165, 35, 35) : pack_argb(255, 142, 162, 188);
    const u32 col_stripe     = pack_argb(255, 32, 118, 228);
    const u32 col_fuselage   = pack_argb(255, 246, 250, 255);
    const u32 col_canopy     = pack_argb(255, 55, 165, 235);
    const u32 col_canopy_hi  = pack_argb(255, 175, 232, 255);
    const u32 col_nozzle     = pack_argb(255, 42, 48, 58);

    // Key airframe vertices in aircraft-local screen coordinates
    i32 nose_x, nose_y, tail_x, tail_y;
    i32 lw_tip_x, lw_tip_y, rw_tip_x, rw_tip_y;
    i32 lw_root_x, lw_root_y, rw_root_x, rw_root_y;
    i32 l_stab_x, l_stab_y, r_stab_x, r_stab_y;
    i32 fin_top_x, fin_top_y;

    xform(0.0f, -22.0f + pitch_lift, nose_x, nose_y);
    xform(0.0f,  16.0f, tail_x, tail_y);
    xform(-112.0f, 10.0f + pitch_lift * 0.35f, lw_tip_x, lw_tip_y);
    xform( 112.0f, 10.0f + pitch_lift * 0.35f, rw_tip_x, rw_tip_y);
    xform(-16.0f,  -4.0f, lw_root_x, lw_root_y);
    xform( 16.0f,  -4.0f, rw_root_x, rw_root_y);
    xform(-44.0f,  18.0f, l_stab_x, l_stab_y);
    xform( 44.0f,  18.0f, r_stab_x, r_stab_y);
    xform(  0.0f, -24.0f, fin_top_x, fin_top_y);

    // 1. Wingtip condensation trails at high speed
    if (airspeed > 36.0f) {
        u8 trail_a = static_cast<u8>(clampf((airspeed - 36.0f) * 3.0f, 20.0f, 130.0f));
        for (i32 k = 1; k <= 5; ++k) {
            fill_circle(lw_tip_x - static_cast<i32>(sr * k * 5),
                        lw_tip_y + k * 6, 2, pack_argb(255, 245, 250, 255), trail_a);
            fill_circle(rw_tip_x - static_cast<i32>(sr * k * 5),
                        rw_tip_y + k * 6, 2, pack_argb(255, 245, 250, 255), trail_a);
        }
    }

    // 2. Main swept wings + underside shadow bevel
    fill_triangle(lw_root_x, lw_root_y, lw_tip_x, lw_tip_y, tail_x - 10, tail_y, col_wing_top);
    fill_triangle(rw_root_x, rw_root_y, rw_tip_x, rw_tip_y, tail_x + 10, tail_y, col_wing_top);
    draw_line(lw_tip_x, lw_tip_y, tail_x - 10, tail_y, col_wing_shade);
    draw_line(rw_tip_x, rw_tip_y, tail_x + 10, tail_y, col_wing_shade);

    // Blue racing stripes & extended flap indicators
    i32 l_mid_x = (lw_root_x + lw_tip_x) / 2;
    i32 l_mid_y = (lw_root_y + lw_tip_y) / 2;
    i32 r_mid_x = (rw_root_x + rw_tip_x) / 2;
    i32 r_mid_y = (rw_root_y + rw_tip_y) / 2;
    draw_line(l_mid_x, l_mid_y - 2, l_mid_x, l_mid_y + 9, col_stripe);
    draw_line(r_mid_x, r_mid_y - 2, r_mid_x, r_mid_y + 9, col_stripe);

    if (flaps > 0.5f) {
        draw_line(lw_root_x, tail_y - 2, l_mid_x, l_mid_y + 9, pack_argb(255, 255, 165, 45));
        draw_line(rw_root_x, tail_y - 2, r_mid_x, r_mid_y + 9, pack_argb(255, 255, 165, 45));
    }

    // 3. Horizontal stabilizers
    fill_triangle(tail_x, tail_y - 4, l_stab_x, l_stab_y, tail_x, tail_y + 6, col_wing_shade);
    fill_triangle(tail_x, tail_y - 4, r_stab_x, r_stab_y, tail_x, tail_y + 6, col_wing_shade);

    // 4. Sculpted fuselage spine & cockpit canopy
    fill_triangle(nose_x, nose_y, lw_root_x, lw_root_y + 6, rw_root_x, rw_root_y + 6, col_fuselage);
    fill_triangle(lw_root_x, lw_root_y + 6, rw_root_x, rw_root_y + 6, tail_x, tail_y + 4, col_wing_shade);

    i32 can_top_x, can_top_y, can_l_x, can_l_y, can_r_x, can_r_y;
    xform(0.0f, -15.0f + pitch_lift * 0.7f, can_top_x, can_top_y);
    xform(-7.0f, -3.0f, can_l_x, can_l_y);
    xform( 7.0f, -3.0f, can_r_x, can_r_y);
    fill_triangle(can_top_x, can_top_y, can_l_x, can_l_y, can_r_x, can_r_y, col_canopy);
    draw_line(can_top_x, can_top_y + 2, can_l_x + 2, can_l_y - 1, col_canopy_hi);

    // 5. Vertical tail fin
    fill_triangle(tail_x - 3, tail_y + 2, tail_x + 3, tail_y + 2, fin_top_x, fin_top_y, col_stripe);
    draw_line(tail_x, tail_y + 2, fin_top_x, fin_top_y, col_fuselage);

    // 6. Twin jet exhaust nozzles & throttle-reactive afterburner glow
    i32 eng_l_x, eng_l_y, eng_r_x, eng_r_y;
    xform(-6.0f, 15.0f, eng_l_x, eng_l_y);
    xform( 6.0f, 15.0f, eng_r_x, eng_r_y);
    fill_circle(eng_l_x, eng_l_y, 5, col_nozzle);
    fill_circle(eng_r_x, eng_r_y, 5, col_nozzle);

    if (throttle > 0.05f) {
        i32 flame_r = static_cast<i32>(3.0f + throttle * 6.0f);
        u32 outer_flame = (throttle > 0.85f) ? pack_argb(255, 85, 185, 255)
                                             : pack_argb(255, 255, 145, 35);
        fill_circle(eng_l_x, eng_l_y + 2, flame_r, outer_flame, 210);
        fill_circle(eng_r_x, eng_r_y + 2, flame_r, outer_flame, 210);
        fill_circle(eng_l_x, eng_l_y + 1, std::max(2, flame_r / 2), pack_argb(255, 255, 250, 215));
        fill_circle(eng_r_x, eng_r_y + 1, std::max(2, flame_r / 2), pack_argb(255, 255, 250, 215));
    }
}

void SwBackend::fill_rect(i32 x0, i32 y0, i32 x1, i32 y1, u32 color, u8 alpha) {
    x0 = std::max(0, x0);
    y0 = std::max(0, y0);
    x1 = std::min(width_, x1);
    y1 = std::min(height_, y1);
    for (i32 y = y0; y < y1; ++y) {
        u32* row = front_buffer_.data() + static_cast<size_t>(y) * static_cast<size_t>(width_);
        for (i32 x = x0; x < x1; ++x) {
            row[x] = (alpha == 255) ? color : blend_argb(row[x], color, alpha);
        }
    }
}

void SwBackend::draw_rect_outline(i32 x0, i32 y0, i32 x1, i32 y1, u32 color) {
    draw_line(x0, y0, x1, y0, color);
    draw_line(x0, y1, x1, y1, color);
    draw_line(x0, y0, x0, y1, color);
    draw_line(x1, y0, x1, y1, color);
}

void SwBackend::fill_circle(i32 cx, i32 cy, i32 radius, u32 color, u8 alpha) {
    if (radius <= 0) return;
    i32 r2 = radius * radius;
    i32 y0 = std::max(0, cy - radius);
    i32 y1 = std::min(height_ - 1, cy + radius);
    for (i32 y = y0; y <= y1; ++y) {
        i32 dy = y - cy;
        i32 dx_max = static_cast<i32>(std::sqrt(static_cast<f32>(r2 - dy * dy)));
        i32 x0 = std::max(0, cx - dx_max);
        i32 x1 = std::min(width_ - 1, cx + dx_max);
        u32* row = front_buffer_.data() + static_cast<size_t>(y) * static_cast<size_t>(width_);
        for (i32 x = x0; x <= x1; ++x) {
            row[x] = (alpha == 255) ? color : blend_argb(row[x], color, alpha);
        }
    }
}

void SwBackend::draw_ellipse_ring(i32 cx, i32 cy, i32 rx, i32 ry, u32 color) {
    constexpr i32 SEGMENTS = 32;
    i32 prev_x = cx + rx;
    i32 prev_y = cy;
    for (i32 s = 1; s <= SEGMENTS; ++s) {
        f32 a = (2.0f * PI_F * static_cast<f32>(s)) / static_cast<f32>(SEGMENTS);
        i32 nx = cx + static_cast<i32>(std::cos(a) * static_cast<f32>(rx));
        i32 ny = cy + static_cast<i32>(std::sin(a) * static_cast<f32>(ry));
        draw_line(prev_x, prev_y, nx, ny, color);
        prev_x = nx;
        prev_y = ny;
    }
}

void SwBackend::draw_line(i32 x0, i32 y0, i32 x1, i32 y1, u32 color) {
    i32 dx = std::abs(x1 - x0), sx = (x0 < x1) ? 1 : -1;
    i32 dy = -std::abs(y1 - y0), sy = (y0 < y1) ? 1 : -1;
    i32 err = dx + dy;
    while (true) {
        if (x0 >= 0 && x0 < width_ && y0 >= 0 && y0 < height_) {
            front_buffer_[static_cast<size_t>(y0) * static_cast<size_t>(width_) + static_cast<size_t>(x0)] = color;
        }
        if (x0 == x1 && y0 == y1) break;
        i32 e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void SwBackend::fill_triangle(i32 x0, i32 y0, i32 x1, i32 y1, i32 x2, i32 y2, u32 color) {
    if (y0 > y1) { std::swap(x0, x1); std::swap(y0, y1); }
    if (y0 > y2) { std::swap(x0, x2); std::swap(y0, y2); }
    if (y1 > y2) { std::swap(x1, x2); std::swap(y1, y2); }

    i32 total_h = y2 - y0;
    if (total_h == 0) return;

    for (i32 i = 0; i < total_h; ++i) {
        bool second_half = (i > y1 - y0) || (y1 == y0);
        i32 seg_h = second_half ? (y2 - y1) : (y1 - y0);
        if (seg_h == 0) continue;

        f32 alpha = static_cast<f32>(i) / static_cast<f32>(total_h);
        f32 beta  = static_cast<f32>(i - (second_half ? (y1 - y0) : 0)) / static_cast<f32>(seg_h);

        i32 ax = x0 + static_cast<i32>((x2 - x0) * alpha);
        i32 bx = second_half
               ? (x1 + static_cast<i32>((x2 - x1) * beta))
               : (x0 + static_cast<i32>((x1 - x0) * beta));
        if (ax > bx) std::swap(ax, bx);

        i32 y = y0 + i;
        if (y < 0 || y >= height_) continue;
        ax = std::max(0, ax);
        bx = std::min(width_ - 1, bx);
        u32* row = front_buffer_.data() + static_cast<size_t>(y) * static_cast<size_t>(width_);
        for (i32 x = ax; x <= bx; ++x) row[x] = color;
    }
}

void SwBackend::draw_text(i32 x, i32 y, const char* str, u32 color, i32 scale) {
    i32 cx = x;
    for (const char* p = str; *p != '\0'; ++p) {
        const u8* cols = lookup_glyph(*p);
        for (i32 col = 0; col < 5; ++col) {
            u8 bits = cols[col];
            for (i32 row = 0; row < 7; ++row) {
                if (bits & (1u << row)) {
                    fill_rect(cx + col * scale, y + row * scale,
                              cx + (col + 1) * scale, y + (row + 1) * scale, color);
                }
            }
        }
        cx += 6 * scale;
    }
}