#pragma once

#include "types.hpp"
#include <algorithm>
#include <cmath>

// Deterministic analytical terrain & ocean elevation query (in meters).
// Shared identically between the 60 Hz physics collision solver and the 3D mesh generator.
inline f32 terrain_height_at(f32 sx, f32 sy) {
    // Flat Runway 09/27, taxiway, hangar, and control tower apron
    f32 dx_box = std::max(0.0f, std::fabs(sx) - 280.0f);
    f32 dy_box = std::max(0.0f, std::fabs(sy) - 95.0f);
    f32 box_dist = std::sqrt(dx_box * dx_box + dy_box * dy_box);
    if (box_dist <= 0.0f) {
        return 0.0f;
    }

    // Smooth 45m apron perimeter blend so terrain rises seamlessly from the airfield
    f32 apron_blend = clampf(box_dist / 45.0f, 0.0f, 1.0f);

    // Clear east/west runway departure & approach valley corridor (|sy| < 110m)
    f32 corridor_y = clampf((std::fabs(sy) - 55.0f) / 85.0f, 0.0f, 1.0f);
    f32 corridor_x = 1.0f - clampf((std::fabs(sx) - 520.0f) / 180.0f, 0.0f, 1.0f);
    f32 corridor_mask = 1.0f - (1.0f - corridor_y) * corridor_x * 0.92f;

    f32 r = std::sqrt(sx * sx + sy * sy);
    f32 coast = 960.0f + std::sin(sx * 0.006f) * 75.0f + std::cos(sy * 0.007f) * 75.0f;

    if (r < coast) {
        f32 inland = clampf((coast - r) / 220.0f, 0.0f, 1.0f);
        f32 apron_clear = clampf((r - 250.0f) / 120.0f, 0.0f, 1.0f);

        f32 hills = std::sin(sx * 0.005f) * std::cos(sy * 0.005f)
                  + std::sin((sx - sy) * 0.011f) * 0.45f;
        f32 h = std::max(0.25f, (hills + 0.55f) * 65.0f) * inland * apron_clear;

        // Mount Titan (southwest peak)
        f32 dx1 = sx + 280.0f;
        f32 dy1 = sy + 440.0f;
        h += std::exp(-(dx1 * dx1 + dy1 * dy1) / (230.0f * 230.0f)) * 185.0f;

        // East Ridge Peak (north of departure corridor)
        f32 dx2 = sx - 460.0f;
        f32 dy2 = sy - 270.0f;
        h += std::exp(-(dx2 * dx2 + dy2 * dy2) / (190.0f * 190.0f)) * 145.0f;

        return h * apron_blend * corridor_mask;
    }

    // Distant outer archipelago islets in the surrounding ocean (r > 1750m)
    if (r > 1750.0f && r < 4600.0f) {
        f32 islet = std::sin(sx * 0.0018f) * std::cos(sy * 0.0019f)
                  + std::sin((sx + sy) * 0.0027f) * 0.35f;
        if (islet > 0.72f) {
            return (islet - 0.72f) * 240.0f - 1.5f;
        }
    }

    // Seabed / ocean level
    return -1.5f;
}

// Surface gradient magnitude (rise / run) for landing & slope-impact checks
inline f32 terrain_slope_at(f32 sx, f32 sy) {
    constexpr f32 eps = 2.0f;
    f32 hx0 = terrain_height_at(sx - eps, sy);
    f32 hx1 = terrain_height_at(sx + eps, sy);
    f32 hy0 = terrain_height_at(sx, sy - eps);
    f32 hy1 = terrain_height_at(sx, sy + eps);

    f32 dhdx = (hx1 - hx0) / (2.0f * eps);
    f32 dhdy = (hy1 - hy0) / (2.0f * eps);
    return std::sqrt(dhdx * dhdx + dhdy * dhdy);
}