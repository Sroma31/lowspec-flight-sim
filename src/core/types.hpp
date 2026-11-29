#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

using u8  = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using i32 = std::int32_t;
using i64 = std::int64_t;
using f32 = float;
using f64 = double;

#define SIMD_ALIGN alignas(32)

constexpr f32 PI_F = 3.14159265358979323846f;

inline f32 clampf(f32 v, f32 lo, f32 hi) {
    return std::max(lo, std::min(v, hi));
}

inline f32 lerpf(f32 a, f32 b, f32 t) {
    return a + (b - a) * t;
}

inline f32 wrap_angle(f32 a) {
    a = std::fmod(a + PI_F, 2.0f * PI_F);
    return (a < 0.0f ? a + 2.0f * PI_F : a) - PI_F;
}

inline f32 lerp_angle(f32 a, f32 b, f32 t) {
    return wrap_angle(a + wrap_angle(b - a) * t);
}

// Converts a sim yaw (math angle: 0 = +X East, counter-clockwise positive)
// into an aviation compass heading in degrees [0, 360): 0 = North, 90 = East.
inline f32 compass_heading_deg(f32 yaw_rad) {
    f32 deg = 90.0f - yaw_rad * (180.0f / PI_F);
    deg = std::fmod(deg, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    if (deg >= 359.5f) deg = 0.0f; // avoid printing "360"
    return deg;
}

// Frame-rate-independent exponential smoothing (lambda = responsiveness in 1/s)
inline f32 exp_smooth(f32 current, f32 target, f32 lambda, f32 dt) {
    f32 clamped_dt = clampf(dt, 0.0f, 0.25f);
    f32 k = 1.0f - std::exp(-lambda * clamped_dt);
    return current + (target - current) * k;
}

inline u32 pack_argb(u8 a, u8 r, u8 g, u8 b) {
    return (static_cast<u32>(a) << 24) |
           (static_cast<u32>(r) << 16) |
           (static_cast<u32>(g) << 8)  |
            static_cast<u32>(b);
}

inline u32 blend_argb(u32 dst, u32 src, u8 alpha) {
    if (alpha == 0) return dst;
    if (alpha == 255) return src;
    u32 inv = 255u - alpha;
    u32 r = (((src >> 16) & 0xFFu) * alpha + ((dst >> 16) & 0xFFu) * inv) >> 8;
    u32 g = (((src >> 8)  & 0xFFu) * alpha + ((dst >> 8)  & 0xFFu) * inv) >> 8;
    u32 b = (( src        & 0xFFu) * alpha + ( dst        & 0xFFu) * inv) >> 8;
    return 0xFF000000u | (r << 16) | (g << 8) | b;
}