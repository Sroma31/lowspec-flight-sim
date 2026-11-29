#ifndef NOMINMAX
#define NOMINMAX
#endif
#include "gl33_backend.hpp"
#include "../../core/terrain.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

namespace {

struct Mat4 {
    f32 m[16] = {};

    static Mat4 identity() {
        Mat4 out;
        out.m[0] = out.m[5] = out.m[10] = out.m[15] = 1.0f;
        return out;
    }

    static Mat4 mul(const Mat4& a, const Mat4& b) {
        Mat4 out;
        for (int c = 0; c < 4; ++c) {
            for (int r = 0; r < 4; ++r) {
                out.m[c * 4 + r] =
                    a.m[0 * 4 + r] * b.m[c * 4 + 0] +
                    a.m[1 * 4 + r] * b.m[c * 4 + 1] +
                    a.m[2 * 4 + r] * b.m[c * 4 + 2] +
                    a.m[3 * 4 + r] * b.m[c * 4 + 3];
            }
        }
        return out;
    }

    static Mat4 translate(f32 x, f32 y, f32 z) {
        Mat4 out = identity();
        out.m[12] = x; out.m[13] = y; out.m[14] = z;
        return out;
    }

    static Mat4 scale(f32 sx, f32 sy, f32 sz) {
        Mat4 out;
        out.m[0] = sx; out.m[5] = sy; out.m[10] = sz; out.m[15] = 1.0f;
        return out;
    }

    static Mat4 rotate_x(f32 a) {
        Mat4 out = identity();
        f32 c = std::cos(a), s = std::sin(a);
        out.m[5] = c; out.m[6] = s;
        out.m[9] = -s; out.m[10] = c;
        return out;
    }

    static Mat4 rotate_y(f32 a) {
        Mat4 out = identity();
        f32 c = std::cos(a), s = std::sin(a);
        out.m[0] = c; out.m[2] = -s;
        out.m[8] = s; out.m[10] = c;
        return out;
    }

    static Mat4 rotate_z(f32 a) {
        Mat4 out = identity();
        f32 c = std::cos(a), s = std::sin(a);
        out.m[0] = c; out.m[1] = s;
        out.m[4] = -s; out.m[5] = c;
        return out;
    }

    static Mat4 rotate_ypr(f32 yaw, f32 pitch, f32 roll_neg) {
        f32 cy = std::cos(yaw),   sy = std::sin(yaw);
        f32 cp = std::cos(pitch), sp = std::sin(pitch);
        f32 cr = std::cos(roll_neg), sr = std::sin(roll_neg);
        Mat4 out;
        out.m[ 0] =  cy * cp;
        out.m[ 1] =  sp;
        out.m[ 2] = -sy * cp;
        out.m[ 3] = 0.0f;
        out.m[ 4] = -cy * sp * cr + sy * sr;
        out.m[ 5] =  cp * cr;
        out.m[ 6] =  sy * sp * cr + cy * sr;
        out.m[ 7] = 0.0f;
        out.m[ 8] =  cy * sp * sr + sy * cr;
        out.m[ 9] = -cp * sr;
        out.m[10] = -sy * sp * sr + cy * cr;
        out.m[11] = 0.0f;
        out.m[12] = out.m[13] = out.m[14] = 0.0f;
        out.m[15] = 1.0f;
        return out;
    }

    static Mat4 ortho(f32 l, f32 r, f32 b, f32 t, f32 zn, f32 zf) {
        Mat4 out;
        out.m[0]  =  2.0f / (r - l);
        out.m[5]  =  2.0f / (t - b);
        out.m[10] = -2.0f / (zf - zn);
        out.m[12] = -(r + l) / (r - l);
        out.m[13] = -(t + b) / (t - b);
        out.m[14] = -(zf + zn) / (zf - zn);
        out.m[15] = 1.0f;
        return out;
    }

    static Mat4 perspective(f32 fov_rad, f32 aspect, f32 znear, f32 zfar) {
        Mat4 out;
        f32 f = 1.0f / std::tan(fov_rad * 0.5f);
        out.m[0] = f / aspect;
        out.m[5] = f;
        out.m[10] = (zfar + znear) / (znear - zfar);
        out.m[11] = -1.0f;
        out.m[14] = (2.0f * zfar * znear) / (znear - zfar);
        return out;
    }

    static Mat4 look_at(f32 ex, f32 ey, f32 ez,
                        f32 tx, f32 ty, f32 tz,
                        f32 ux, f32 uy, f32 uz) {
        f32 fx = tx - ex, fy = ty - ey, fz = tz - ez;
        f32 fl = std::sqrt(fx * fx + fy * fy + fz * fz);
        if (fl > 1e-5f) { fx /= fl; fy /= fl; fz /= fl; }

        f32 sx = fy * uz - fz * uy;
        f32 sy = fz * ux - fx * uz;
        f32 sz = fx * uy - fy * ux;
        f32 sl = std::sqrt(sx * sx + sy * sy + sz * sz);
        if (sl > 1e-5f) { sx /= sl; sy /= sl; sz /= sl; }

        f32 u2x = sy * fz - sz * fy;
        f32 u2y = sz * fx - sx * fz;
        f32 u2z = sx * fy - sy * fx;

        Mat4 out = identity();
        out.m[0] = sx;  out.m[4] = sy;  out.m[8]  = sz;
        out.m[1] = u2x; out.m[5] = u2y; out.m[9]  = u2z;
        out.m[2] = -fx; out.m[6] = -fy; out.m[10] = -fz;
        out.m[12] = -(sx * ex + sy * ey + sz * ez);
        out.m[13] = -(u2x * ex + u2y * ey + u2z * ez);
        out.m[14] =  (fx * ex + fy * ey + fz * ez);
        return out;
    }
};

inline void sim_to_gl(f32 sx, f32 sy, f32 sz, f32& gx, f32& gy, f32& gz) {
    gx = sx;
    gy = sz;
    gz = -sy;
}

void push_tri(std::vector<Vertex3D>& out,
              f32 x0, f32 y0, f32 z0,
              f32 x1, f32 y1, f32 z1,
              f32 x2, f32 y2, f32 z2,
              f32 r, f32 g, f32 b, f32 a = 1.0f) {
    f32 ux = x1 - x0, uy = y1 - y0, uz = z1 - z0;
    f32 vx = x2 - x0, vy = y2 - y0, vz = z2 - z0;
    f32 nx = uy * vz - uz * vy;
    f32 ny = uz * vx - ux * vz;
    f32 nz = ux * vy - uy * vx;
    f32 nl = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (nl > 1e-6f) { nx /= nl; ny /= nl; nz /= nl; }
    else { nx = 0.0f; ny = 1.0f; nz = 0.0f; }

    out.push_back({x0, y0, z0, nx, ny, nz, r, g, b, a});
    out.push_back({x1, y1, z1, nx, ny, nz, r, g, b, a});
    out.push_back({x2, y2, z2, nx, ny, nz, r, g, b, a});
}

void push_box(std::vector<Vertex3D>& out,
              f32 cx, f32 cy, f32 cz,
              f32 sx, f32 sy, f32 sz,
              f32 r, f32 g, f32 b, f32 a = 1.0f) {
    f32 hx = sx * 0.5f, hy = sy * 0.5f, hz = sz * 0.5f;
    f32 x0 = cx - hx, x1 = cx + hx;
    f32 y0 = cy - hy, y1 = cy + hy;
    f32 z0 = cz - hz, z1 = cz + hz;

    push_tri(out, x0, y1, z1, x1, y1, z1, x1, y1, z0, r, g, b, a);
    push_tri(out, x0, y1, z1, x1, y1, z0, x0, y1, z0, r, g, b, a);
    push_tri(out, x0, y0, z0, x1, y0, z0, x1, y0, z1, r * 0.72f, g * 0.72f, b * 0.72f, a);
    push_tri(out, x0, y0, z0, x1, y0, z1, x0, y0, z1, r * 0.72f, g * 0.72f, b * 0.72f, a);
    push_tri(out, x0, y0, z1, x1, y0, z1, x1, y1, z1, r, g, b, a);
    push_tri(out, x0, y0, z1, x1, y1, z1, x0, y1, z1, r, g, b, a);
    push_tri(out, x1, y0, z0, x0, y0, z0, x0, y1, z0, r, g, b, a);
    push_tri(out, x1, y0, z0, x0, y1, z0, x1, y1, z0, r, g, b, a);
    push_tri(out, x1, y0, z1, x1, y0, z0, x1, y1, z0, r, g, b, a);
    push_tri(out, x1, y0, z1, x1, y1, z0, x1, y1, z1, r, g, b, a);
    push_tri(out, x0, y0, z0, x0, y0, z1, x0, y1, z1, r, g, b, a);
    push_tri(out, x0, y0, z0, x0, y1, z1, x0, y1, z0, r, g, b, a);
}

void push_smooth_cylinder_y(std::vector<Vertex3D>& out,
                            f32 cx, f32 y0, f32 y1, f32 cz,
                            f32 r0, f32 r1, i32 segs,
                            f32 cr, f32 cg, f32 cb, f32 ca = 1.0f) {
    f32 dy = y1 - y0;
    f32 dr = r0 - r1;
    f32 slope_len = std::sqrt(dy * dy + dr * dr);
    f32 ny = (slope_len > 1e-5f) ? (dr / slope_len) : 0.0f;
    f32 nr = (slope_len > 1e-5f) ? (dy / slope_len) : 1.0f;

    for (i32 i = 0; i < segs; ++i) {
        f32 a0 = (2.0f * PI_F * i) / segs;
        f32 a1 = (2.0f * PI_F * (i + 1)) / segs;
        f32 c0 = std::cos(a0), s0 = std::sin(a0);
        f32 c1 = std::cos(a1), s1 = std::sin(a1);

        Vertex3D v00{cx + c0 * r0, y0, cz + s0 * r0, c0 * nr, ny, s0 * nr, cr, cg, cb, ca};
        Vertex3D v10{cx + c1 * r0, y0, cz + s1 * r0, c1 * nr, ny, s1 * nr, cr, cg, cb, ca};
        Vertex3D v11{cx + c1 * r1, y1, cz + s1 * r1, c1 * nr, ny, s1 * nr, cr, cg, cb, ca};
        Vertex3D v01{cx + c0 * r1, y1, cz + s0 * r1, c0 * nr, ny, s0 * nr, cr, cg, cb, ca};

        out.push_back(v00); out.push_back(v10); out.push_back(v11);
        out.push_back(v00); out.push_back(v11); out.push_back(v01);
    }
}

void push_smooth_ellipsoid(std::vector<Vertex3D>& out,
                           f32 cx, f32 cy, f32 cz,
                           f32 rx, f32 ry, f32 rz,
                           i32 rings, i32 segs,
                           f32 r_top, f32 g_top, f32 b_top,
                           f32 r_bot, f32 g_bot, f32 b_bot,
                           f32 alpha = 1.0f, f32 phi_max = PI_F) {
    f32 inv_rx = 1.0f / std::max(0.01f, rx);
    f32 inv_ry = 1.0f / std::max(0.01f, ry);
    f32 inv_rz = 1.0f / std::max(0.01f, rz);

    auto eval = [&](f32 phi, f32 theta) -> Vertex3D {
        f32 sp = std::sin(phi), cp = std::cos(phi);
        f32 ct = std::cos(theta), st = std::sin(theta);
        f32 ux = sp * ct;
        f32 uy = cp;
        f32 uz = sp * st;

        f32 nx = ux * inv_rx;
        f32 ny = uy * inv_ry;
        f32 nz = uz * inv_rz;
        f32 nl = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nl > 1e-6f) { nx /= nl; ny /= nl; nz /= nl; }

        f32 t = uy * 0.5f + 0.5f;
        return {
            cx + ux * rx, cy + uy * ry, cz + uz * rz,
            nx, ny, nz,
            lerpf(r_bot, r_top, t),
            lerpf(g_bot, g_top, t),
            lerpf(b_bot, b_top, t),
            alpha
        };
    };

    for (i32 i = 0; i < rings; ++i) {
        f32 p0 = (phi_max * i) / rings;
        f32 p1 = (phi_max * (i + 1)) / rings;
        for (i32 j = 0; j < segs; ++j) {
            f32 t0 = (2.0f * PI_F * j) / segs;
            f32 t1 = (2.0f * PI_F * (j + 1)) / segs;
            Vertex3D v00 = eval(p0, t0);
            Vertex3D v10 = eval(p0, t1);
            Vertex3D v11 = eval(p1, t1);
            Vertex3D v01 = eval(p1, t0);
            out.push_back(v00); out.push_back(v11); out.push_back(v10);
            out.push_back(v00); out.push_back(v01); out.push_back(v11);
        }
    }
}

void push_airfoil_wing(std::vector<Vertex3D>& out,
                       f32 root_x, f32 root_y, f32 root_z, f32 root_chord, f32 root_thick,
                       f32 tip_x,  f32 tip_y,  f32 tip_z,  f32 tip_chord,  f32 tip_thick,
                       f32 r_top, f32 g_top, f32 b_top,
                       f32 r_bot, f32 g_bot, f32 b_bot) {
    constexpr i32 N = 12;
    const f32 px[N] = { 0.50f,  0.35f,  0.12f, -0.15f, -0.38f, -0.50f, -0.38f, -0.15f,  0.12f,  0.35f,  0.47f,  0.50f};
    const f32 py[N] = { 0.00f,  0.42f,  0.55f,  0.40f,  0.18f,  0.00f, -0.12f, -0.24f, -0.32f, -0.26f, -0.10f,  0.00f};

    auto station_vert = [&](f32 sx, f32 sy, f32 sz, f32 chord, f32 thick, i32 idx) -> Vertex3D {
        f32 lx = px[idx];
        f32 ly = py[idx];
        f32 nx = (lx > 0.35f) ? (lx * 1.6f) : (lx * 0.25f);
        f32 ny = ly * 2.2f;
        f32 nl = std::sqrt(nx * nx + ny * ny);
        if (nl > 1e-5f) { nx /= nl; ny /= nl; } else { ny = 1.0f; }

        bool upper = (idx <= 5);
        return {
            sx + lx * chord, sy + ly * thick, sz,
            nx, ny, 0.0f,
            upper ? r_top : r_bot,
            upper ? g_top : g_bot,
            upper ? b_top : b_bot,
            1.0f
        };
    };

    for (i32 i = 0; i < N - 1; ++i) {
        Vertex3D r0 = station_vert(root_x, root_y, root_z, root_chord, root_thick, i);
        Vertex3D r1 = station_vert(root_x, root_y, root_z, root_chord, root_thick, i + 1);
        Vertex3D t1 = station_vert(tip_x,  tip_y,  tip_z,  tip_chord,  tip_thick,  i + 1);
        Vertex3D t0 = station_vert(tip_x,  tip_y,  tip_z,  tip_chord,  tip_thick,  i);

        if (tip_z >= root_z) {
            out.push_back(r0); out.push_back(t0); out.push_back(t1);
            out.push_back(r0); out.push_back(t1); out.push_back(r1);
        } else {
            out.push_back(r0); out.push_back(t1); out.push_back(t0);
            out.push_back(r0); out.push_back(r1); out.push_back(t1);
        }
    }
}

struct Glyph5x7 { char ch; u8 cols[5]; };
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

static const u8* s_glyph_table[128] = {};

static void init_glyph_table() {
    for (auto& e : s_glyph_table) e = FONT_5X7[0].cols;
    for (const auto& g : FONT_5X7) {
        u8 idx = static_cast<u8>(g.ch);
        if (idx < 128) {
            s_glyph_table[idx] = g.cols;
            if (g.ch >= 'A' && g.ch <= 'Z')
                s_glyph_table[static_cast<u8>(g.ch - 'A' + 'a')] = g.cols;
        }
    }
}

inline const u8* lookup_glyph(char c) {
    u8 idx = static_cast<u8>(c);
    return (idx < 128) ? s_glyph_table[idx] : s_glyph_table[0];
}

constexpr i32 HUD_CIRCLE_SEGS = 28;
static f32 s_circle_cos[HUD_CIRCLE_SEGS + 1];
static f32 s_circle_sin[HUD_CIRCLE_SEGS + 1];

static void init_circle_table() {
    for (i32 i = 0; i <= HUD_CIRCLE_SEGS; ++i) {
        f32 a = (2.0f * PI_F * i) / HUD_CIRCLE_SEGS;
        s_circle_cos[i] = std::cos(a);
        s_circle_sin[i] = std::sin(a);
    }
}

const char* VS_SHADOW_SRC = R"(
#version 330 core
layout(location = 0) in vec3 aPos;

uniform mat4 uLightVP;
uniform mat4 uModel;

void main() {
    gl_Position = uLightVP * uModel * vec4(aPos, 1.0);
}
)";

const char* FS_SHADOW_SRC = R"(
#version 330 core
void main() {
}
)";

const char* VS_3D_SRC = R"(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec4 aColor;

uniform mat4 uVP;
uniform mat4 uLightVP;
uniform mat4 uModel;

out vec3 vWorldPos;
out vec3 vNormal;
out vec4 vColor;
out vec4 vLightSpacePos;

void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = mat3(uModel) * aNormal;
    vColor = aColor;
    vLightSpacePos = uLightVP * wp;
    gl_Position = uVP * wp;
}
)";

// Fragment shader body; compiled twice with a header that defines DETAIL 1 (High) or
// DETAIL 0 (Low/Medium: no procedural noise, cheaper shadow filtering).
const char* FS_3D_BODY = R"(
in vec3 vWorldPos;
in vec3 vNormal;
in vec4 vColor;
in vec4 vLightSpacePos;

uniform vec3 uCamPos;
uniform vec3 uSunDir;
uniform vec3 uFogColor;
uniform vec4 uTint;
uniform float uTime;
uniform float uUnlit;
uniform sampler2D uShadowMap;
uniform float uShadowsOn;

out vec4 FragColor;

float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

float valueNoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

float calcShadow(vec4 lightSpacePos, vec3 N, vec3 L) {
    if (uShadowsOn < 0.5) return 0.0;
    vec3 proj = lightSpacePos.xyz / lightSpacePos.w;
    proj = proj * 0.5 + 0.5;
    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0) {
        return 0.0;
    }

    vec2 edgeDist = min(proj.xy, 1.0 - proj.xy);
    float borderFade = smoothstep(0.0, 0.08, min(edgeDist.x, edgeDist.y));

    float bias = max(0.0016 * (1.0 - dot(N, L)), 0.0004);
    vec2 texelSize = 1.0 / vec2(textureSize(uShadowMap, 0));
    float shadow = 0.0;
#if DETAIL
    for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
            float pcfDepth = texture(uShadowMap, proj.xy + vec2(x, y) * texelSize).r;
            shadow += (proj.z - bias > pcfDepth) ? 1.0 : 0.0;
        }
    }
    return (shadow / 9.0) * borderFade;
#else
    // 4-tap PCF: about half the texture fetches of the 3x3 kernel
    for (int i = 0; i < 4; ++i) {
        vec2 o = vec2((i & 1) == 0 ? -0.5 : 0.5, (i & 2) == 0 ? -0.5 : 0.5);
        float pcfDepth = texture(uShadowMap, proj.xy + o * texelSize).r;
        shadow += (proj.z - bias > pcfDepth) ? 1.0 : 0.0;
    }
    return (shadow * 0.25) * borderFade;
#endif
}

vec3 acesToneMap(vec3 x) {
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

void main() {
    vec3 L = normalize(uSunDir);
    vec3 srgbAlbedo = clamp(vColor.rgb * uTint.rgb, 0.0, 1.0);
    vec3 baseCol = pow(srgbAlbedo, vec3(2.2));
    vec3 linearFog = pow(clamp(uFogColor, 0.0, 1.0), vec3(2.2));

    if (uUnlit > 0.5) {
        vec3 viewDir = normalize(vWorldPos - uCamPos);
        float sunAmt = max(dot(viewDir, L), 0.0);
        vec3 sunGlow = vec3(1.25, 0.95, 0.55) * pow(sunAmt, 32.0) * 0.55
                     + vec3(1.80, 1.65, 1.35) * smoothstep(0.9985, 0.9996, sunAmt);
        vec3 col = baseCol * 1.15 + sunGlow;
        col = pow(acesToneMap(col), vec3(1.0 / 2.2));
        FragColor = vec4(col, vColor.a * uTint.a);
        return;
    }

    vec3 N = normalize(vNormal);
    vec3 V = normalize(uCamPos - vWorldPos);
    float dist = length(uCamPos - vWorldPos);
    float detailFade = 1.0 - smoothstep(180.0, 1400.0, dist);

    float spec = 0.0;
    float rim = 0.0;

    bool isOcean = (vWorldPos.y < -1.15 && N.y > 0.92);

    if (isOcean) {
        float w1 = sin(vWorldPos.x * 0.048 + uTime * 2.1) * cos(vWorldPos.z * 0.045 - uTime * 1.6);
        float w2 = cos((vWorldPos.x + vWorldPos.z) * 0.11 - uTime * 2.8);
#if DETAIL
        float w3 = (valueNoise(vWorldPos.xz * 0.18 + vec2(uTime * 0.6, -uTime * 0.4)) - 0.5) * 0.5;
#else
        float w3 = sin(vWorldPos.x * 0.21 - vWorldPos.z * 0.17 + uTime * 1.3) * 0.2;
#endif
        vec3 waveN = normalize(vec3((w1 + w3) * 0.18, 1.0, (w2 - w3) * 0.18));

        vec3 H = normalize(L + V);
        spec = pow(max(dot(waveN, H), 0.0), 96.0) * 1.45;
        float fresnel = pow(1.0 - max(dot(V, waveN), 0.0), 3.4);
        vec3 deepWater = vec3(0.004, 0.042, 0.145) + vec3(0.003, 0.015, 0.032) * w1;
        vec3 skyRefl   = vec3(0.18, 0.42, 0.78);
        baseCol = mix(deepWater, skyRefl, fresnel * 0.48);
    } else {
#if DETAIL
        if (detailFade > 0.01) {
            float nCoarse = valueNoise(vWorldPos.xz * 0.055);
            float nFine   = valueNoise(vWorldPos.xz * 0.45);
            float micro   = (nCoarse * 0.65 + nFine * 0.35) - 0.5;

            float slope = 1.0 - clamp(N.y, 0.0, 1.0);
            float strata = sin(vWorldPos.y * 0.65 + nCoarse * 3.0) * 0.10 * smoothstep(0.18, 0.48, slope);

            baseCol *= (1.0 + micro * 0.28 * detailFade + strata * detailFade);

            if (vWorldPos.y >= -1.48 && vWorldPos.y <= 0.35 && N.y > 0.75 && length(vWorldPos.xz) > 680.0) {
                float shoreT = 1.0 - smoothstep(-1.45, 0.35, vWorldPos.y);
                float surfWave = sin(vWorldPos.y * 9.0 - uTime * 3.2 + nCoarse * 4.5);
                float foamMask = smoothstep(0.45, 0.92, surfWave * shoreT + nFine * 0.35 * shoreT);
                baseCol = mix(baseCol, vec3(0.76, 0.86, 0.96), foamMask * 0.65 * detailFade);
            }
        }
#endif

        vec3 H = normalize(L + V);
        spec = pow(max(dot(N, H), 0.0), 40.0) * 0.24;
        rim  = pow(1.0 - max(dot(V, N), 0.0), 3.8) * 0.08;
    }

    float ndotl = max(dot(N, L), 0.0);
    float wrapDiff = max((dot(N, L) + 0.25) / 1.25, 0.0);
    float shadow = calcShadow(vLightSpacePos, N, L);
    float sunVis = 1.0 - shadow * 0.82;

    vec3 hemi = mix(vec3(0.055, 0.070, 0.095), vec3(0.18, 0.28, 0.44), N.y * 0.5 + 0.5);
    vec3 sunLight = vec3(1.55, 1.38, 1.12) * (ndotl * 0.82 + wrapDiff * 0.18) * sunVis;

    vec3 lit = baseCol * (hemi + sunLight)
             + vec3(1.15, 1.05, 0.90) * spec * sunVis
             + vec3(0.28, 0.45, 0.75) * rim;

    float heightAtten = exp(-max(vWorldPos.y, 0.0) * 0.0024);
    float fogFactor = clamp((dist - 1650.0) / 6800.0, 0.0, 1.0);
    fogFactor = fogFactor * fogFactor * mix(0.60, 1.0, heightAtten);

    vec3 finalCol = mix(lit, linearFog, fogFactor);
    finalCol = pow(acesToneMap(finalCol), vec3(1.0 / 2.2));

    FragColor = vec4(finalCol, vColor.a * uTint.a);
}
)";

const char* VS_2D_SRC = R"(
#version 330 core
layout(location = 0) in vec2 aPos;
layout(location = 1) in vec4 aColor;

uniform vec2 uScreen;
out vec4 vColor;

void main() {
    vec2 ndc = vec2((aPos.x / uScreen.x) * 2.0 - 1.0,
                    1.0 - (aPos.y / uScreen.y) * 2.0);
    gl_Position = vec4(ndc, 0.0, 1.0);
    vColor = aColor;
}
)";

const char* FS_2D_SRC = R"(
#version 330 core
in vec4 vColor;
out vec4 FragColor;
void main() {
    FragColor = vColor;
}
)";

GLuint compile_program(const GL33Procs& gl, const char* vs_src, const char* fs_src) {
    GLuint vs = gl.CreateShader(GL_VERTEX_SHADER);
    gl.ShaderSource(vs, 1, &vs_src, nullptr);
    gl.CompileShader(vs);
    GLint ok = 0;
    gl.GetShaderiv(vs, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512];
        gl.GetShaderInfoLog(vs, sizeof(log), nullptr, log);
        std::fprintf(stderr, "VS error: %s\n", log);
        return 0;
    }

    GLuint fs = gl.CreateShader(GL_FRAGMENT_SHADER);
    gl.ShaderSource(fs, 1, &fs_src, nullptr);
    gl.CompileShader(fs);
    gl.GetShaderiv(fs, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512];
        gl.GetShaderInfoLog(fs, sizeof(log), nullptr, log);
        std::fprintf(stderr, "FS error: %s\n", log);
        return 0;
    }

    GLuint prog = gl.CreateProgram();
    gl.AttachShader(prog, vs);
    gl.AttachShader(prog, fs);
    gl.LinkProgram(prog);
    gl.DeleteShader(vs);
    gl.DeleteShader(fs);
    gl.GetProgramiv(prog, GL_LINK_STATUS, &ok);
    return ok ? prog : 0;
}

} // namespace

GL33Backend::~GL33Backend() {
    if (!initialized_) return;
    destroy_scene_targets();
    destroy_shadow_map();
    if (timers_supported_) {
        for (i32 f = 0; f < QUERY_FRAMES; ++f) gl_.DeleteQueries(PASS_COUNT, gpu_queries_[f]);
    }
    destroy_mesh(mesh_sky_);
    destroy_mesh(mesh_world_);
    destroy_mesh(mesh_aircraft_);
    destroy_mesh(mesh_prop_disc_);
    destroy_mesh(mesh_wing_trail_);
    destroy_mesh(mesh_shadow_);
    destroy_mesh(mesh_cloud_);
    if (prog_shadow_) gl_.DeleteProgram(prog_shadow_);
    if (hud_vbo_) gl_.DeleteBuffers(1, &hud_vbo_);
    if (hud_vao_) gl_.DeleteVertexArrays(1, &hud_vao_);
    if (prog_3d_hi_) gl_.DeleteProgram(prog_3d_hi_);
    if (prog_3d_lo_) gl_.DeleteProgram(prog_3d_lo_);
    if (prog_2d_) gl_.DeleteProgram(prog_2d_);
}

MeshGL GL33Backend::upload_mesh(const std::vector<Vertex3D>& verts) {
    MeshGL m;
    m.vertex_count = static_cast<GLsizei>(verts.size());
    gl_.GenVertexArrays(1, &m.vao);
    gl_.GenBuffers(1, &m.vbo);
    gl_.BindVertexArray(m.vao);
    gl_.BindBuffer(GL_ARRAY_BUFFER, m.vbo);
    gl_.BufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(verts.size() * sizeof(Vertex3D)),
                   verts.data(), GL_STATIC_DRAW);

    gl_.EnableVertexAttribArray(0);
    gl_.VertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, px)));
    gl_.EnableVertexAttribArray(1);
    gl_.VertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, nx)));
    gl_.EnableVertexAttribArray(2);
    gl_.VertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, r)));
    gl_.BindVertexArray(0);
    return m;
}

void GL33Backend::destroy_mesh(MeshGL& m) {
    if (m.vbo) gl_.DeleteBuffers(1, &m.vbo);
    if (m.vao) gl_.DeleteVertexArrays(1, &m.vao);
    m = {};
}

void GL33Backend::destroy_shadow_map() {
    if (shadow_tex_) glDeleteTextures(1, &shadow_tex_);
    if (shadow_fbo_ && gl_.DeleteFramebuffers) gl_.DeleteFramebuffers(1, &shadow_fbo_);
    shadow_tex_ = 0;
    shadow_fbo_ = 0;
    shadow_res_ = 0;
    shadows_enabled_ = false;
}

bool GL33Backend::init_shadow_map(i32 res) {
    if (!gl_.GenFramebuffers || !gl_.BindFramebuffer || !gl_.FramebufferTexture2D ||
        !gl_.CheckFramebufferStatus || !gl_.ActiveTexture || !gl_.Uniform1i) {
        return false;
    }

    if (!prog_shadow_) {
        prog_shadow_ = compile_program(gl_, VS_SHADOW_SRC, FS_SHADOW_SRC);
        if (!prog_shadow_) return false;
        loc_shadow_light_vp_ = gl_.GetUniformLocation(prog_shadow_, "uLightVP");
        loc_shadow_model_    = gl_.GetUniformLocation(prog_shadow_, "uModel");
    }

    glGenTextures(1, &shadow_tex_);
    glBindTexture(GL_TEXTURE_2D, shadow_tex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, res, res, 0,
                 GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
    const f32 border[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, border);

    gl_.GenFramebuffers(1, &shadow_fbo_);
    gl_.BindFramebuffer(GL_FRAMEBUFFER, shadow_fbo_);
    gl_.FramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadow_tex_, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);

    GLenum status = gl_.CheckFramebufferStatus(GL_FRAMEBUFFER);
    gl_.BindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, 0);

    if (status != GL_FRAMEBUFFER_COMPLETE) {
        destroy_shadow_map();
        return false;
    }
    shadow_res_ = res;
    return true;
}

void GL33Backend::bind_program_3d(bool detail) {
    prog_3d_ = detail ? prog_3d_hi_ : prog_3d_lo_;
    loc_vp_         = gl_.GetUniformLocation(prog_3d_, "uVP");
    loc_light_vp_   = gl_.GetUniformLocation(prog_3d_, "uLightVP");
    loc_model_      = gl_.GetUniformLocation(prog_3d_, "uModel");
    loc_cam_pos_    = gl_.GetUniformLocation(prog_3d_, "uCamPos");
    loc_sun_dir_    = gl_.GetUniformLocation(prog_3d_, "uSunDir");
    loc_fog_color_  = gl_.GetUniformLocation(prog_3d_, "uFogColor");
    loc_tint_       = gl_.GetUniformLocation(prog_3d_, "uTint");
    loc_time_       = gl_.GetUniformLocation(prog_3d_, "uTime");
    loc_unlit_      = gl_.GetUniformLocation(prog_3d_, "uUnlit");
    loc_shadow_map_ = gl_.GetUniformLocation(prog_3d_, "uShadowMap");
    loc_shadows_on_ = gl_.GetUniformLocation(prog_3d_, "uShadowsOn");
}

void GL33Backend::destroy_scene_targets() {
    if (scene_fbo_) gl_.DeleteFramebuffers(1, &scene_fbo_);
    if (resolve_fbo_) gl_.DeleteFramebuffers(1, &resolve_fbo_);
    GLuint rbs[3] = {scene_color_rb_, scene_depth_rb_, resolve_color_rb_};
    for (GLuint rb : rbs) {
        if (rb) gl_.DeleteRenderbuffers(1, &rb);
    }
    scene_fbo_ = resolve_fbo_ = 0;
    scene_color_rb_ = scene_depth_rb_ = resolve_color_rb_ = 0;
    use_scene_target_ = false;
}

bool GL33Backend::create_scene_targets() {
    destroy_scene_targets();
    scene_w_ = std::max(1, static_cast<i32>(static_cast<f32>(width_) * settings_.render_scale + 0.5f));
    scene_h_ = std::max(1, static_cast<i32>(static_cast<f32>(height_) * settings_.render_scale + 0.5f));

    const bool wants_target = (settings_.render_scale < 0.999f) || (settings_.msaa_samples > 0);
    const bool have_procs = gl_.GenRenderbuffers && gl_.BindRenderbuffer && gl_.RenderbufferStorage &&
                            gl_.RenderbufferStorageMultisample && gl_.FramebufferRenderbuffer &&
                            gl_.BlitFramebuffer && gl_.GenFramebuffers && gl_.DeleteRenderbuffers;
    if (!wants_target || !have_procs) {
        scene_w_ = width_;
        scene_h_ = height_;
        return !wants_target;
    }

    const i32 samples = settings_.msaa_samples;
    auto make_rb = [&](GLenum fmt, i32 ms) {
        GLuint rb = 0;
        gl_.GenRenderbuffers(1, &rb);
        gl_.BindRenderbuffer(GL_RENDERBUFFER, rb);
        if (ms > 0) gl_.RenderbufferStorageMultisample(GL_RENDERBUFFER, ms, fmt, scene_w_, scene_h_);
        else        gl_.RenderbufferStorage(GL_RENDERBUFFER, fmt, scene_w_, scene_h_);
        return rb;
    };

    gl_.GenFramebuffers(1, &scene_fbo_);
    gl_.BindFramebuffer(GL_FRAMEBUFFER, scene_fbo_);
    scene_color_rb_ = make_rb(GL_RGBA8, samples);
    scene_depth_rb_ = make_rb(GL_DEPTH_COMPONENT24, samples);
    gl_.FramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, scene_color_rb_);
    gl_.FramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, scene_depth_rb_);
    bool ok = (gl_.CheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);

    if (ok && samples > 0) {
        // Multisampled buffers can't be scaled by a blit: resolve to a 1x buffer first
        gl_.GenFramebuffers(1, &resolve_fbo_);
        gl_.BindFramebuffer(GL_FRAMEBUFFER, resolve_fbo_);
        resolve_color_rb_ = make_rb(GL_RGBA8, 0);
        gl_.FramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, resolve_color_rb_);
        ok = (gl_.CheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
    }

    gl_.BindRenderbuffer(GL_RENDERBUFFER, 0);
    gl_.BindFramebuffer(GL_FRAMEBUFFER, 0);

    if (!ok) {
        std::fprintf(stderr, "Offscreen scene target unavailable (%dx%d, %dx MSAA); rendering at native resolution.\n",
                     scene_w_, scene_h_, samples);
        destroy_scene_targets();
        settings_.render_scale = 1.0f;
        settings_.msaa_samples = 0;
        scene_w_ = width_;
        scene_h_ = height_;
        return false;
    }
    use_scene_target_ = true;
    return true;
}

void GL33Backend::apply_settings(const GraphicsSettings& requested) {
    settings_ = requested;

    GLint max_samples = 0;
    glGetIntegerv(GL_MAX_SAMPLES, &max_samples);
    if (settings_.msaa_samples > max_samples) settings_.msaa_samples = (max_samples >= 2) ? max_samples : 0;

    if (settings_.shadow_res != shadow_res_) {
        destroy_shadow_map();
        if (settings_.shadow_res > 0) {
            shadows_enabled_ = init_shadow_map(settings_.shadow_res);
            if (!shadows_enabled_) settings_.shadow_res = 0;
        }
    }

    bind_program_3d(settings_.detail_shading);
    create_scene_targets();
    governor_.reset();
}

void GL33Backend::set_quality(QualityPreset preset) {
    requested_quality_ = preset;
    if (!initialized_) return;
    QualityPreset p = (preset == QualityPreset::Auto) ? preset_from_gpu_name(vendor_name_, device_name_) : preset;
    apply_settings(settings_for_preset(p));
}

void GL33Backend::cycle_quality() {
    // AUTO -> LOW -> MEDIUM -> HIGH -> AUTO
    QualityPreset next = QualityPreset::Auto;
    switch (requested_quality_) {
        case QualityPreset::Auto:   next = QualityPreset::Low; break;
        case QualityPreset::Low:    next = QualityPreset::Medium; break;
        case QualityPreset::Medium: next = QualityPreset::High; break;
        case QualityPreset::High:   next = QualityPreset::Auto; break;
    }
    set_quality(next);
}

void GL33Backend::begin_gpu_pass(GpuPass pass) {
    if (!timers_supported_ || query_active_) return;
    gl_.BeginQuery(GL_TIME_ELAPSED, gpu_queries_[query_frame_][pass]);
    gpu_query_issued_[query_frame_][pass] = true;
    query_active_ = true;
}

void GL33Backend::end_gpu_pass() {
    if (!timers_supported_ || !query_active_) return;
    gl_.EndQuery(GL_TIME_ELAPSED);
    query_active_ = false;
}

void GL33Backend::collect_gpu_timings(FrameTelemetry& telemetry) {
    if (!timers_supported_) return;
    // Advance the ring; the slot we are about to reuse holds results from
    // QUERY_FRAMES-1 frames ago, which are normally ready (no pipeline stall).
    query_frame_ = (query_frame_ + 1) % QUERY_FRAMES;
    bool any = false;
    for (i32 pass = 0; pass < PASS_COUNT; ++pass) {
        if (!gpu_query_issued_[query_frame_][pass]) {
            gpu_pass_ms_[pass] = 0.0; // pass skipped that frame (e.g. shadows off)
            continue;
        }
        GLint available = 0;
        gl_.GetQueryObjectiv(gpu_queries_[query_frame_][pass], GL_QUERY_RESULT_AVAILABLE, &available);
        if (available) {
            GLuint64_t ns = 0;
            gl_.GetQueryObjectui64v(gpu_queries_[query_frame_][pass], GL_QUERY_RESULT, &ns);
            gpu_pass_ms_[pass] = static_cast<f64>(ns) * 1e-6;
            any = true;
        }
        gpu_query_issued_[query_frame_][pass] = false;
    }
    if (!any) return;
    telemetry.gpu_shadow_ms = gpu_pass_ms_[PASS_SHADOW];
    telemetry.gpu_scene_ms  = gpu_pass_ms_[PASS_SCENE];
    telemetry.gpu_post_ms   = gpu_pass_ms_[PASS_POST];
    telemetry.gpu_hud_ms    = gpu_pass_ms_[PASS_HUD];
    telemetry.gpu_total_ms  = gpu_pass_ms_[PASS_SHADOW] + gpu_pass_ms_[PASS_SCENE] +
                              gpu_pass_ms_[PASS_POST] + gpu_pass_ms_[PASS_HUD];
}

bool GL33Backend::init(i32 width, i32 height) {
    if (initialized_) { // idempotent: never rebuild GPU resources twice
        resize(width, height);
        return true;
    }
    if (!load_gl33_procs(gl_)) {
        std::fprintf(stderr, "Failed to load OpenGL 3.3 procedures.\n");
        return false;
    }

    init_glyph_table();
    init_circle_table();

    const std::string fs_hi = std::string("#version 330 core\n#define DETAIL 1\n") + FS_3D_BODY;
    const std::string fs_lo = std::string("#version 330 core\n#define DETAIL 0\n") + FS_3D_BODY;
    prog_3d_hi_ = compile_program(gl_, VS_3D_SRC, fs_hi.c_str());
    prog_3d_lo_ = compile_program(gl_, VS_3D_SRC, fs_lo.c_str());
    prog_2d_ = compile_program(gl_, VS_2D_SRC, FS_2D_SRC);
    if (!prog_3d_hi_ || !prog_3d_lo_ || !prog_2d_) return false;
    bind_program_3d(true);

    const char* gl_vendor   = reinterpret_cast<const char*>(glGetString(GL_VENDOR));
    const char* gl_renderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
    std::snprintf(vendor_name_, sizeof(vendor_name_), "%s", gl_vendor ? gl_vendor : "unknown");
    std::snprintf(device_name_, sizeof(device_name_), "%s", gl_renderer ? gl_renderer : "OpenGL");

    timers_supported_ = gl_.GenQueries && gl_.DeleteQueries && gl_.BeginQuery && gl_.EndQuery &&
                        gl_.GetQueryObjectiv && gl_.GetQueryObjectui64v;
    if (timers_supported_) {
        for (i32 f = 0; f < QUERY_FRAMES; ++f) gl_.GenQueries(PASS_COUNT, gpu_queries_[f]);
    }

    loc_2d_screen_ = gl_.GetUniformLocation(prog_2d_, "uScreen");

    gl_.GenVertexArrays(1, &hud_vao_);
    gl_.GenBuffers(1, &hud_vbo_);
    gl_.BindVertexArray(hud_vao_);
    gl_.BindBuffer(GL_ARRAY_BUFFER, hud_vbo_);
    gl_.EnableVertexAttribArray(0);
    gl_.VertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex2D), reinterpret_cast<void*>(offsetof(Vertex2D, x)));
    gl_.EnableVertexAttribArray(1);
    gl_.VertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(Vertex2D), reinterpret_cast<void*>(offsetof(Vertex2D, r)));
    gl_.BindVertexArray(0);

    build_sky_dome();
    build_world_mesh();
    build_aircraft_mesh();
    build_prop_disc_mesh();
    build_wing_trail_mesh();
    build_shadow_mesh();
    build_cloud_mesh();

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_MULTISAMPLE);

    initialized_ = true;
    width_ = (width > 0) ? width : 960;
    height_ = (height > 0) ? height : 540;
    glViewport(0, 0, width_, height_);
    set_quality(requested_quality_); // resolves Auto from the GPU name, builds targets
    return true;
}

void GL33Backend::resize(i32 width, i32 height) {
    width = (width > 0) ? width : 960;
    height = (height > 0) ? height : 540;
    if (width == width_ && height == height_ && initialized_) return;
    width_ = width;
    height_ = height;
    glViewport(0, 0, width_, height_);
    if (initialized_) create_scene_targets();
}

void GL33Backend::build_sky_dome() {
    std::vector<Vertex3D> v;
    constexpr i32 RINGS = 20;
    constexpr i32 SEGS  = 40;
    constexpr f32 RAD   = 7500.0f;

    auto sky_vert = [&](f32 elev, f32 azim) -> Vertex3D {
        f32 y = std::sin(elev) * RAD;
        f32 r_horiz = std::cos(elev) * RAD;
        f32 x = std::cos(azim) * r_horiz;
        f32 z = std::sin(azim) * r_horiz;

        f32 t = clampf(std::sin(elev), 0.0f, 1.0f);
        f32 curve = std::pow(t, 0.52f);
        f32 r = lerpf(0.54f, 0.05f, curve);
        f32 g = lerpf(0.75f, 0.25f, curve);
        f32 b = lerpf(0.95f, 0.68f, curve);
        if (elev < 0.0f) {
            r = 0.42f; g = 0.66f; b = 0.88f;
        }
        return {x, y, z, 0.0f, 1.0f, 0.0f, r, g, b, 1.0f};
    };

    for (i32 i = 0; i < RINGS; ++i) {
        f32 e0 = lerpf(-0.15f, PI_F * 0.5f, static_cast<f32>(i) / RINGS);
        f32 e1 = lerpf(-0.15f, PI_F * 0.5f, static_cast<f32>(i + 1) / RINGS);
        for (i32 j = 0; j < SEGS; ++j) {
            f32 a0 = (2.0f * PI_F * j) / SEGS;
            f32 a1 = (2.0f * PI_F * (j + 1)) / SEGS;
            Vertex3D v00 = sky_vert(e0, a0);
            Vertex3D v10 = sky_vert(e0, a1);
            Vertex3D v11 = sky_vert(e1, a1);
            Vertex3D v01 = sky_vert(e1, a0);
            v.push_back(v00); v.push_back(v10); v.push_back(v11);
            v.push_back(v00); v.push_back(v11); v.push_back(v01);
        }
    }
    mesh_sky_ = upload_mesh(v);
}

void GL33Backend::build_world_mesh() {
    std::vector<Vertex3D> verts;
    verts.reserve(320000);

    auto append_terrain_grid = [&](i32 grid, f32 half, f32 y_bias) {
        const f32 step = (half * 2.0f) / static_cast<f32>(grid);
        const i32 gn = grid + 1;
        std::vector<f32> hgrid(gn * gn);

        for (i32 j = 0; j < gn; ++j) {
            f32 sy = -half + j * step;
            for (i32 i = 0; i < gn; ++i) {
                f32 sx = -half + i * step;
                hgrid[j * gn + i] = terrain_height_at(sx, sy);
            }
        }

        auto grid_normal_gl = [&](i32 gi, i32 gj, f32& nx, f32& ny, f32& nz) {
            i32 il = std::max(gi - 1, 0), ir = std::min(gi + 1, gn - 1);
            i32 jl = std::max(gj - 1, 0), jr = std::min(gj + 1, gn - 1);
            f32 dh_dgx = (hgrid[gj * gn + ir] - hgrid[gj * gn + il]) / ((ir - il) * step);
            f32 dh_dgz = -(hgrid[jr * gn + gi] - hgrid[jl * gn + gi]) / ((jr - jl) * step);
            nx = -dh_dgx;
            ny = 1.0f;
            nz = -dh_dgz;
            f32 nl = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (nl > 1e-6f) { nx /= nl; ny /= nl; nz /= nl; }
        };

        auto vert_at = [&](i32 gi, i32 gj) -> Vertex3D {
            f32 sx = -half + gi * step;
            f32 sy = -half + gj * step;
            f32 h  = hgrid[gj * gn + gi];
            f32 gx, gy, gz, nx, ny, nz;
            sim_to_gl(sx, sy, h, gx, gy, gz);
            grid_normal_gl(gi, gj, nx, ny, nz);

            f32 slope = 1.0f - clampf(ny, 0.0f, 1.0f);
            f32 r, g, b;
            if (h < -0.5f) {
                r = 0.03f; g = 0.22f; b = 0.48f;
                nx = 0.0f; ny = 1.0f; nz = 0.0f;
            } else {
                f32 rad = std::sqrt(sx * sx + sy * sy);
                f32 coast_zone = clampf((rad - 660.0f) / 140.0f, 0.0f, 1.0f);
                f32 beach_t = lerpf(1.0f, clampf((h + 0.15f) / 2.2f, 0.0f, 1.0f), coast_zone);

                f32 airfield_zone = 1.0f - clampf((rad - 300.0f) / 140.0f, 0.0f, 1.0f);
                f32 mow_stripe = std::sin(sy * 0.28f) * 0.022f * airfield_zone;
                f32 patch = std::sin(sx * 0.028f) * std::cos(sy * 0.028f) * 0.035f;

                f32 grass_r = 0.14f + patch + mow_stripe * 0.6f;
                f32 grass_g = 0.44f + patch + mow_stripe;
                f32 grass_b = 0.15f + mow_stripe * 0.4f;

                f32 elev_t = clampf(h / 72.0f, 0.0f, 1.0f);
                grass_r = lerpf(grass_r, 0.09f, elev_t);
                grass_g = lerpf(grass_g, 0.30f, elev_t);
                grass_b = lerpf(grass_b, 0.11f, elev_t);

                r = lerpf(0.84f, grass_r, beach_t);
                g = lerpf(0.75f, grass_g, beach_t);
                b = lerpf(0.50f, grass_b, beach_t);

                f32 rock_t = clampf(std::max((h - 52.0f) / 30.0f, (slope - 0.22f) / 0.18f), 0.0f, 1.0f);
                r = lerpf(r, 0.36f, rock_t);
                g = lerpf(g, 0.34f, rock_t);
                b = lerpf(b, 0.33f, rock_t);

                f32 snow_t = clampf((h - 122.0f) / 24.0f, 0.0f, 1.0f) * clampf(1.0f - slope * 1.4f, 0.0f, 1.0f);
                r = lerpf(r, 0.94f, snow_t);
                g = lerpf(g, 0.96f, snow_t);
                b = lerpf(b, 0.99f, snow_t);
            }
            return {gx, gy + y_bias, gz, nx, ny, nz, r, g, b, 1.0f};
        };

        for (i32 j = 0; j < grid; ++j) {
            for (i32 i = 0; i < grid; ++i) {
                Vertex3D v00 = vert_at(i,     j);
                Vertex3D v10 = vert_at(i + 1, j);
                Vertex3D v11 = vert_at(i + 1, j + 1);
                Vertex3D v01 = vert_at(i,     j + 1);

                verts.push_back(v00); verts.push_back(v10); verts.push_back(v11);
                verts.push_back(v00); verts.push_back(v11); verts.push_back(v01);
            }
        }
    };

    append_terrain_grid(170, 1100.0f, 0.0f);
    append_terrain_grid(104, 5200.0f, -0.06f);

    // Runway 09/27 with Concrete Shoulders & Taxiway Connectors
    push_box(verts, 0.0f, 0.08f, 0.0f, 492.0f, 0.16f, 54.0f, 0.34f, 0.36f, 0.39f);
    push_box(verts, 0.0f, 0.13f, 0.0f, 480.0f, 0.26f, 48.0f, 0.13f, 0.14f, 0.17f);

    push_box(verts,    0.0f, 0.11f, -56.0f, 400.0f, 0.22f, 14.0f, 0.16f, 0.17f, 0.20f);
    push_box(verts, -185.0f, 0.11f, -41.0f,  18.0f, 0.22f, 28.0f, 0.16f, 0.17f, 0.20f);
    push_box(verts,  185.0f, 0.11f, -41.0f,  18.0f, 0.22f, 28.0f, 0.16f, 0.17f, 0.20f);
    push_box(verts,    0.0f, 0.23f, -56.0f, 386.0f, 0.03f, 0.6f, 0.92f, 0.74f, 0.14f);
    push_box(verts, -185.0f, 0.23f, -41.0f,   0.6f, 0.03f, 28.0f, 0.92f, 0.74f, 0.14f);
    push_box(verts,  185.0f, 0.23f, -41.0f,   0.6f, 0.03f, 28.0f, 0.92f, 0.74f, 0.14f);

    push_box(verts, 0.0f, 0.27f, -22.2f, 476.0f, 0.04f, 1.3f, 0.94f, 0.95f, 0.97f);
    push_box(verts, 0.0f, 0.27f,  22.2f, 476.0f, 0.04f, 1.3f, 0.94f, 0.95f, 0.97f);
    for (f32 rx = -195.0f; rx <= 195.0f; rx += 32.0f) {
        push_box(verts, rx, 0.27f, 0.0f, 18.0f, 0.04f, 1.4f, 0.95f, 0.96f, 0.98f);
    }
    for (f32 rz = -17.0f; rz <= 17.0f; rz += 5.5f) {
        push_box(verts, -222.0f, 0.27f, rz, 18.0f, 0.04f, 2.4f, 0.95f, 0.96f, 0.98f);
        push_box(verts,  222.0f, 0.27f, rz, 18.0f, 0.04f, 2.4f, 0.95f, 0.96f, 0.98f);
    }
    for (f32 rx = -230.0f; rx <= 230.0f; rx += 46.0f) {
        push_smooth_cylinder_y(verts, rx, 0.0f, 1.0f, -25.5f, 0.32f, 0.32f, 8, 1.0f, 0.85f, 0.35f);
        push_smooth_cylinder_y(verts, rx, 0.0f, 1.0f,  25.5f, 0.32f, 0.32f, 8, 1.0f, 0.85f, 0.35f);
    }

    // Open Quonset Barnstormer Hangar
    constexpr i32 ARCH_SEGS = 18;
    constexpr f32 HX0 = -64.0f, HX1 = -20.0f, HCZ = -76.0f, HRAD = 15.0f;
    push_box(verts, -16.0f, 0.09f, -72.0f, 118.0f, 0.18f, 34.0f, 0.26f, 0.28f, 0.31f);
    for (i32 i = 0; i < ARCH_SEGS; ++i) {
        f32 a0 = (PI_F * i) / ARCH_SEGS;
        f32 a1 = (PI_F * (i + 1)) / ARCH_SEGS;
        f32 y0 = std::sin(a0) * HRAD, z0 = HCZ - std::cos(a0) * HRAD;
        f32 y1 = std::sin(a1) * HRAD, z1 = HCZ - std::cos(a1) * HRAD;
        f32 ny0 = std::sin(a0), nz0 = -std::cos(a0);
        f32 ny1 = std::sin(a1), nz1 = -std::cos(a1);

        f32 shade = (i % 2 == 0) ? 0.78f : 0.70f;
        Vertex3D v00{HX0, y0, z0, 0.0f, ny0, nz0, shade, shade + 0.03f, shade + 0.08f, 1.0f};
        Vertex3D v10{HX1, y0, z0, 0.0f, ny0, nz0, shade, shade + 0.03f, shade + 0.08f, 1.0f};
        Vertex3D v11{HX1, y1, z1, 0.0f, ny1, nz1, shade, shade + 0.03f, shade + 0.08f, 1.0f};
        Vertex3D v01{HX0, y1, z1, 0.0f, ny1, nz1, shade, shade + 0.03f, shade + 0.08f, 1.0f};
        verts.push_back(v00); verts.push_back(v10); verts.push_back(v11);
        verts.push_back(v00); verts.push_back(v11); verts.push_back(v01);

        Vertex3D iv00{HX0, y0, z0, 0.0f, -ny0, -nz0, shade * 0.72f, (shade + 0.03f) * 0.72f, (shade + 0.08f) * 0.72f, 1.0f};
        Vertex3D iv10{HX1, y0, z0, 0.0f, -ny0, -nz0, shade * 0.72f, (shade + 0.03f) * 0.72f, (shade + 0.08f) * 0.72f, 1.0f};
        Vertex3D iv11{HX1, y1, z1, 0.0f, -ny1, -nz1, shade * 0.72f, (shade + 0.03f) * 0.72f, (shade + 0.08f) * 0.72f, 1.0f};
        Vertex3D iv01{HX0, y1, z1, 0.0f, -ny1, -nz1, shade * 0.72f, (shade + 0.03f) * 0.72f, (shade + 0.08f) * 0.72f, 1.0f};
        verts.push_back(iv00); verts.push_back(iv11); verts.push_back(iv10);
        verts.push_back(iv00); verts.push_back(iv01); verts.push_back(iv11);
    }

    // Airfield Control Tower
    constexpr f32 TX = 26.0f, TZ = -72.0f;
    push_smooth_cylinder_y(verts, TX, -1.0f, 28.0f, TZ, 5.4f, 4.2f, 16, 0.86f, 0.88f, 0.90f);
    push_smooth_cylinder_y(verts, TX, 28.0f, 34.0f, TZ, 4.6f, 7.2f, 16, 0.14f, 0.52f, 0.86f);
    push_smooth_cylinder_y(verts, TX, 34.0f, 35.8f, TZ, 7.8f, 7.4f, 16, 0.88f, 0.22f, 0.20f);
    push_smooth_ellipsoid(verts, TX, 36.2f, TZ, 2.4f, 2.2f, 2.4f, 8, 14, 0.96f, 0.97f, 0.99f, 0.82f, 0.85f, 0.90f);
    push_smooth_cylinder_y(verts, TX + 3.5f, 35.8f, 44.0f, TZ, 0.25f, 0.12f, 8, 0.92f, 0.22f, 0.22f);

    // Pine Trees
    for (i32 k = 0; k < 420; ++k) {
        f32 a = static_cast<f32>(k) * 2.39996f;
        f32 rad = 285.0f + static_cast<f32>((k * 73) % 860);
        f32 sx = std::cos(a) * rad;
        f32 sy = std::sin(a) * rad;
        if (sx >= -310.0f && sx <= 310.0f && sy >= -115.0f && sy <= 115.0f) continue;

        f32 h = terrain_height_at(sx, sy);
        if (h < 1.2f || h > 72.0f) continue;

        f32 gx, gy, gz;
        sim_to_gl(sx, sy, h, gx, gy, gz);
        f32 th = 9.5f + static_cast<f32>(k % 6);
        f32 tw = th * 0.42f;

        push_smooth_cylinder_y(verts, gx, gy - 1.8f, gy + 3.2f, gz, 0.72f, 0.50f, 8, 0.30f, 0.19f, 0.11f);
        push_smooth_cylinder_y(verts, gx, gy + 2.6f, gy + 2.6f + th * 0.48f, gz, tw, tw * 0.45f, 12, 0.08f, 0.31f, 0.12f);
        push_smooth_cylinder_y(verts, gx, gy + 2.6f + th * 0.34f, gy + 2.6f + th * 0.76f, gz, tw * 0.78f, tw * 0.28f, 12, 0.10f, 0.36f, 0.14f);
        push_smooth_cylinder_y(verts, gx, gy + 2.6f + th * 0.62f, gy + 2.6f + th, gz, tw * 0.52f, 0.05f, 12, 0.12f, 0.41f, 0.16f);
    }

    mesh_world_ = upload_mesh(verts);
}

void GL33Backend::build_aircraft_mesh() {
    std::vector<Vertex3D> v;

    struct Station { f32 x, y_off, ry, rz, r, g, b; };
    const Station stations[] = {
        {  8.65f, -0.08f, 0.04f, 0.04f, 0.88f, 0.18f, 0.20f },
        {  8.15f, -0.08f, 0.34f, 0.36f, 0.90f, 0.20f, 0.22f },
        {  7.20f, -0.05f, 0.62f, 0.68f, 0.95f, 0.97f, 1.00f },
        {  5.40f, -0.02f, 0.78f, 0.86f, 0.96f, 0.98f, 1.00f },
        {  3.40f,  0.02f, 0.86f, 0.94f, 0.96f, 0.98f, 1.00f },
        {  1.20f,  0.04f, 0.88f, 0.96f, 0.95f, 0.97f, 1.00f },
        { -1.20f,  0.05f, 0.82f, 0.88f, 0.94f, 0.96f, 0.99f },
        { -3.40f,  0.08f, 0.68f, 0.72f, 0.93f, 0.95f, 0.98f },
        { -5.60f,  0.14f, 0.50f, 0.52f, 0.92f, 0.94f, 0.98f },
        { -7.50f,  0.20f, 0.32f, 0.34f, 0.12f, 0.42f, 0.86f },
        { -8.70f,  0.24f, 0.12f, 0.12f, 0.12f, 0.42f, 0.86f }
    };
    constexpr i32 NUM_ST = static_cast<i32>(sizeof(stations) / sizeof(stations[0]));
    constexpr i32 RAD_SEGS = 24;

    for (i32 s = 0; s < NUM_ST - 1; ++s) {
        const Station& a = stations[s];
        const Station& b = stations[s + 1];
        f32 dx = b.x - a.x;
        f32 dry = b.ry - a.ry;
        f32 slope_tilt = (std::fabs(dx) > 1e-4f) ? (-dry / dx) : 0.0f;

        for (i32 j = 0; j < RAD_SEGS; ++j) {
            f32 t0 = (2.0f * PI_F * j) / RAD_SEGS;
            f32 t1 = (2.0f * PI_F * (j + 1)) / RAD_SEGS;
            f32 c0 = std::cos(t0), s0 = std::sin(t0);
            f32 c1 = std::cos(t1), s1 = std::sin(t1);

            auto make_v = [&](const Station& st, f32 ct, f32 st_sin) -> Vertex3D {
                f32 nx = slope_tilt;
                f32 ny = st_sin;
                f32 nz = ct;
                f32 nl = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (nl > 1e-5f) { nx /= nl; ny /= nl; nz /= nl; }

                f32 cr = st.r, cg = st.g, cb = st.b;
                if (st_sin < -0.35f) {
                    cr *= 0.80f; cg *= 0.84f; cb *= 0.92f;
                } else if (std::fabs(st_sin) < 0.14f && st.x < 6.8f && st.x > -7.2f) {
                    cr = 0.12f; cg = 0.44f; cb = 0.88f;
                }
                return {st.x, st.y_off + st_sin * st.ry, ct * st.rz, nx, ny, nz, cr, cg, cb, 1.0f};
            };

            Vertex3D v00 = make_v(a, c0, s0);
            Vertex3D v10 = make_v(a, c1, s1);
            Vertex3D v11 = make_v(b, c1, s1);
            Vertex3D v01 = make_v(b, c0, s0);

            v.push_back(v00); v.push_back(v11); v.push_back(v10);
            v.push_back(v00); v.push_back(v01); v.push_back(v11);
        }
    }

    push_smooth_ellipsoid(v, 8.65f, -0.08f, 0.0f, 0.85f, 0.32f, 0.32f, 8, 16,
                          0.92f, 0.20f, 0.20f, 0.72f, 0.14f, 0.16f);

    push_smooth_ellipsoid(v, 1.45f, 0.76f, 0.0f, 2.35f, 0.62f, 0.66f, 10, 20,
                          0.18f, 0.64f, 0.94f, 0.06f, 0.28f, 0.56f, 0.95f, PI_F * 0.55f);

    // Swept Airfoil Wings
    push_airfoil_wing(v, 0.65f, 0.04f, 0.82f, 2.85f, 0.44f,
                         0.20f, 0.24f, 4.60f, 2.15f, 0.32f,
                         0.95f, 0.97f, 1.00f, 0.80f, 0.84f, 0.90f);
    push_airfoil_wing(v, 0.20f, 0.24f, 4.60f, 2.15f, 0.32f,
                        -0.35f, 0.46f, 8.60f, 1.25f, 0.18f,
                         0.92f, 0.95f, 0.99f, 0.78f, 0.82f, 0.88f);
    push_airfoil_wing(v, 0.65f, 0.04f, -0.82f, 2.85f, 0.44f,
                         0.20f, 0.24f, -4.60f, 2.15f, 0.32f,
                         0.95f, 0.97f, 1.00f, 0.80f, 0.84f, 0.90f);
    push_airfoil_wing(v, 0.20f, 0.24f, -4.60f, 2.15f, 0.32f,
                        -0.35f, 0.46f, -8.60f, 1.25f, 0.18f,
                         0.92f, 0.95f, 0.99f, 0.78f, 0.82f, 0.88f);

    // Wingtip Fairings & Nav Lights
    push_smooth_ellipsoid(v, -0.35f, 0.46f, -8.65f, 0.68f, 0.14f, 0.24f, 6, 12,
                          0.98f, 0.18f, 0.18f, 0.75f, 0.10f, 0.10f);
    push_smooth_ellipsoid(v, -0.35f, 0.46f,  8.65f, 0.68f, 0.14f, 0.24f, 6, 12,
                          0.18f, 0.94f, 0.32f, 0.10f, 0.70f, 0.22f);

    // Horizontal Stabilizers & Vertical Tail Fin
    push_airfoil_wing(v, -7.20f, 0.26f,  0.22f, 1.55f, 0.22f,
                         -7.65f, 0.32f,  3.10f, 0.85f, 0.12f,
                          0.92f, 0.95f, 0.99f, 0.78f, 0.82f, 0.88f);
    push_airfoil_wing(v, -7.20f, 0.26f, -0.22f, 1.55f, 0.22f,
                         -7.65f, 0.32f, -3.10f, 0.85f, 0.12f,
                          0.92f, 0.95f, 0.99f, 0.78f, 0.82f, 0.88f);

    push_tri(v, -5.80f, 0.35f,  0.10f, -8.10f, 0.35f,  0.08f, -8.35f, 2.85f, 0.0f, 0.12f, 0.44f, 0.88f);
    push_tri(v, -5.80f, 0.35f,  0.10f, -8.35f, 2.85f,  0.00f, -7.20f, 2.85f, 0.0f, 0.14f, 0.48f, 0.92f);
    push_tri(v, -8.10f, 0.35f, -0.08f, -5.80f, 0.35f, -0.10f, -8.35f, 2.85f, 0.0f, 0.12f, 0.44f, 0.88f);
    push_tri(v, -8.35f, 2.85f,  0.00f, -5.80f, 0.35f, -0.10f, -7.20f, 2.85f, 0.0f, 0.14f, 0.48f, 0.92f);
    push_tri(v, -5.80f, 0.35f,  0.10f, -7.20f, 2.85f,  0.00f, -5.80f, 0.35f, -0.10f, 0.94f, 0.96f, 0.99f);

    // Fixed Tricycle Landing Gear
    push_smooth_cylinder_y(v,  5.6f, -0.95f, -0.35f,  0.0f, 0.08f, 0.08f, 8, 0.32f, 0.35f, 0.39f);
    push_smooth_cylinder_y(v, -0.4f, -0.95f, -0.25f, -1.6f, 0.09f, 0.09f, 8, 0.32f, 0.35f, 0.39f);
    push_smooth_cylinder_y(v, -0.4f, -0.95f, -0.25f,  1.6f, 0.09f, 0.09f, 8, 0.32f, 0.35f, 0.39f);
    push_smooth_ellipsoid(v,  5.6f, -0.92f,  0.0f, 0.24f, 0.24f, 0.12f, 6, 10, 0.14f, 0.15f, 0.17f, 0.08f, 0.09f, 0.10f);
    push_smooth_ellipsoid(v, -0.4f, -0.90f, -1.6f, 0.28f, 0.28f, 0.14f, 6, 10, 0.14f, 0.15f, 0.17f, 0.08f, 0.09f, 0.10f);
    push_smooth_ellipsoid(v, -0.4f, -0.90f,  1.6f, 0.28f, 0.28f, 0.14f, 6, 10, 0.14f, 0.15f, 0.17f, 0.08f, 0.09f, 0.10f);

    mesh_aircraft_ = upload_mesh(v);
}

void GL33Backend::build_prop_disc_mesh() {
    std::vector<Vertex3D> v;
    constexpr i32 SEGS = 28;
    constexpr f32 RAD = 1.24f;
    constexpr f32 PX = 8.92f;
    constexpr f32 PY = -0.08f;

    for (i32 i = 0; i < SEGS; ++i) {
        f32 a0 = (2.0f * PI_F * i) / SEGS;
        f32 a1 = (2.0f * PI_F * (i + 1)) / SEGS;
        f32 alpha_edge = (i % 3 == 0) ? 0.42f : 0.14f;
        Vertex3D c {PX, PY, 0.0f, 1.0f, 0.0f, 0.0f, 0.85f, 0.88f, 0.92f, 0.50f};
        Vertex3D p0{PX, PY + std::sin(a0) * RAD, std::cos(a0) * RAD, 1.0f, 0.0f, 0.0f, 0.88f, 0.90f, 0.94f, alpha_edge};
        Vertex3D p1{PX, PY + std::sin(a1) * RAD, std::cos(a1) * RAD, 1.0f, 0.0f, 0.0f, 0.88f, 0.90f, 0.94f, alpha_edge};
        v.push_back(c); v.push_back(p0); v.push_back(p1);
        v.push_back(c); v.push_back(p1); v.push_back(p0);
    }
    mesh_prop_disc_ = upload_mesh(v);
}

void GL33Backend::build_wing_trail_mesh() {
    std::vector<Vertex3D> v;
    const f32 z_sides[2] = {-8.62f, 8.62f};
    for (int s = 0; s < 2; ++s) {
        f32 wz = z_sides[s];
        v.push_back({-0.6f, 0.46f, wz - 0.18f, 0.0f, 1.0f, 0.0f, 0.96f, 0.98f, 1.0f, 0.65f});
        v.push_back({-0.6f, 0.46f, wz + 0.18f, 0.0f, 1.0f, 0.0f, 0.96f, 0.98f, 1.0f, 0.65f});
        v.push_back({-22.0f, 0.52f, wz,        0.0f, 1.0f, 0.0f, 0.96f, 0.98f, 1.0f, 0.00f});

        v.push_back({-0.6f, 0.30f, wz, 0.0f, 0.0f, 1.0f, 0.96f, 0.98f, 1.0f, 0.65f});
        v.push_back({-0.6f, 0.62f, wz, 0.0f, 0.0f, 1.0f, 0.96f, 0.98f, 1.0f, 0.65f});
        v.push_back({-22.0f, 0.52f, wz, 0.0f, 0.0f, 1.0f, 0.96f, 0.98f, 1.0f, 0.00f});
    }
    mesh_wing_trail_ = upload_mesh(v);
}

void GL33Backend::build_shadow_mesh() {
    std::vector<Vertex3D> v;
    push_tri(v,  8.5f, 0.0f,  0.0f, -8.0f, 0.0f, -1.4f, -8.0f, 0.0f,  1.4f, 0.02f, 0.03f, 0.04f, 0.52f);
    push_tri(v,  1.6f, 0.0f,  0.0f, -1.6f, 0.0f, -8.6f, -1.6f, 0.0f,  8.6f, 0.02f, 0.03f, 0.04f, 0.52f);
    push_tri(v, -6.2f, 0.0f,  0.0f, -8.2f, 0.0f, -3.0f, -8.2f, 0.0f,  3.0f, 0.02f, 0.03f, 0.04f, 0.52f);
    mesh_shadow_ = upload_mesh(v);
}


void GL33Backend::build_cloud_mesh() {
    std::vector<Vertex3D> v;
    push_smooth_ellipsoid(v,  0.0f,  0.5f,  0.0f, 13.0f, 5.2f, 9.5f, 10, 16,
                          1.00f, 1.00f, 1.00f, 0.84f, 0.89f, 0.95f, 0.90f);
    push_smooth_ellipsoid(v, -8.5f, -0.8f,  3.5f,  9.2f, 4.0f, 7.5f, 9, 14,
                          0.98f, 0.99f, 1.00f, 0.82f, 0.88f, 0.94f, 0.88f);
    push_smooth_ellipsoid(v,  9.0f, -0.6f, -2.5f,  9.8f, 4.3f, 8.0f, 9, 14,
                          0.99f, 0.99f, 1.00f, 0.83f, 0.88f, 0.94f, 0.88f);
    push_smooth_ellipsoid(v,  1.2f,  3.2f,  0.8f,  7.5f, 3.8f, 6.2f, 8, 14,
                          1.00f, 1.00f, 1.00f, 0.88f, 0.92f, 0.97f, 0.92f);
    push_smooth_ellipsoid(v, -3.5f, -1.2f, -4.5f,  7.8f, 3.4f, 6.5f, 8, 12,
                          0.97f, 0.98f, 1.00f, 0.81f, 0.87f, 0.93f, 0.86f);
    mesh_cloud_ = upload_mesh(v);
}




void GL33Backend::draw_mesh(const MeshGL& m, const f32* model_mat4,
                            f32 tint_r, f32 tint_g, f32 tint_b, f32 alpha, f32 unlit) {
    gl_.UniformMatrix4fv(loc_model_, 1, GL_FALSE, model_mat4);
    gl_.Uniform4f(loc_tint_, tint_r, tint_g, tint_b, alpha);
    gl_.Uniform1f(loc_unlit_, unlit);
    gl_.BindVertexArray(m.vao);
    glDrawArrays(GL_TRIANGLES, 0, m.vertex_count);
}

void GL33Backend::draw_shadow_caster(const MeshGL& m, const f32* model_mat4) {
    gl_.UniformMatrix4fv(loc_shadow_model_, 1, GL_FALSE, model_mat4);
    gl_.BindVertexArray(m.vao);
    glDrawArrays(GL_TRIANGLES, 0, m.vertex_count);
}

void GL33Backend::render(const SimSnapshot& snap,
                         f32 alpha,
                         const RenderDebugFlags& flags,
                         FrameTelemetry& telemetry) {
    if (!initialized_ || width_ <= 0 || height_ <= 0) return;

    collect_gpu_timings(telemetry);

    hud_tris_.clear();
    hud_lines_.clear();
    hud_tris_.reserve(4096);
    hud_lines_.reserve(192);

    f32 sx = 0.0f, sy = 0.0f, sz = 0.0f;
    f32 yaw = 0.0f, pitch = 0.0f, roll = 0.0f;
    f32 airspeed = 0.0f, throttle = 0.0f;

    if (snap.plane_count > 0) {
        const RenderPlane& pl = snap.planes[0];
        sx = lerpf(pl.prev_x, pl.x, alpha);
        sy = lerpf(pl.prev_y, pl.y, alpha);
        sz = lerpf(pl.prev_z, pl.z, alpha);
        yaw = lerp_angle(pl.prev_yaw, pl.yaw, alpha);
        pitch = lerpf(pl.prev_pitch, pl.pitch, alpha);
        roll = lerp_angle(pl.prev_roll, pl.roll, alpha);
        airspeed = pl.airspeed;
        throttle = pl.throttle;
    }

    f32 px, py, pz;
    sim_to_gl(sx, sy, sz, px, py, pz);

    const f32 sun_dx = 0.58f, sun_dy = 0.62f, sun_dz = -0.52f;
    const f32 sun_len = std::sqrt(sun_dx * sun_dx + sun_dy * sun_dy + sun_dz * sun_dz);
    const f32 ldir_x = sun_dx / sun_len;
    const f32 ldir_y = sun_dy / sun_len;
    const f32 ldir_z = sun_dz / sun_len;

    Mat4 light_vp = Mat4::identity();
    if (shadows_enabled_) {
        constexpr f32 SHADOW_RADIUS = 850.0f;
        f32 lx = px + ldir_x * 950.0f;
        f32 ly = py + ldir_y * 950.0f;
        f32 lz = pz + ldir_z * 950.0f;
        Mat4 light_view = Mat4::look_at(lx, ly, lz, px, py, pz, 0.0f, 1.0f, 0.0f);
        Mat4 light_proj = Mat4::ortho(-SHADOW_RADIUS, SHADOW_RADIUS,
                                      -SHADOW_RADIUS, SHADOW_RADIUS,
                                      50.0f, 2200.0f);
        light_vp = Mat4::mul(light_proj, light_view);

        // --- PASS 1: Directional Shadow Map ---
        begin_gpu_pass(PASS_SHADOW);
        gl_.BindFramebuffer(GL_FRAMEBUFFER, shadow_fbo_);
        glViewport(0, 0, shadow_res_, shadow_res_);
        glClear(GL_DEPTH_BUFFER_BIT);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(2.5f, 4.0f);

        gl_.UseProgram(prog_shadow_);
        gl_.UniformMatrix4fv(loc_shadow_light_vp_, 1, GL_FALSE, light_vp.m);

        Mat4 id = Mat4::identity();
        draw_shadow_caster(mesh_world_, id.m);

        for (u32 i = 0; i < snap.plane_count; ++i) {
            const RenderPlane& pl = snap.planes[i];
            f32 asx = lerpf(pl.prev_x, pl.x, alpha);
            f32 asy = lerpf(pl.prev_y, pl.y, alpha);
            f32 asz = lerpf(pl.prev_z, pl.z, alpha);
            f32 ayaw = lerp_angle(pl.prev_yaw, pl.yaw, alpha);
            f32 apitch = lerpf(pl.prev_pitch, pl.pitch, alpha);
            f32 aroll = lerp_angle(pl.prev_roll, pl.roll, alpha);
            f32 apx, apy, apz;
            sim_to_gl(asx, asy, asz + 1.05f, apx, apy, apz);
            Mat4 model = Mat4::mul(Mat4::translate(apx, apy, apz),
                                   Mat4::rotate_ypr(ayaw, apitch, -aroll));
            draw_shadow_caster(mesh_aircraft_, model.m);
        }

        glDisable(GL_POLYGON_OFFSET_FILL);
        gl_.BindFramebuffer(GL_FRAMEBUFFER, 0);
        end_gpu_pass();
    }

    // --- PASS 2: Main 3D Scene ---
    f32 raw_dt = (snap.last_frame_dt > 0.0001f)
               ? snap.last_frame_dt
               : static_cast<f32>(telemetry.last_frame_ms * 0.001);
    f32 frame_dt = clampf(raw_dt, 0.001f, 0.05f);
    f32 cam_blend  = 1.0f - std::exp(-13.5f * frame_dt);
    f32 roll_blend = 1.0f - std::exp(-9.0f * frame_dt);

    f32 fwd_x = std::cos(yaw) * std::cos(pitch);
    f32 fwd_y = std::sin(pitch);
    f32 fwd_z = -std::sin(yaw) * std::cos(pitch);

    f32 cam_dist = 22.0f + (airspeed * 0.07f);
    f32 desired_cam_x = px - fwd_x * cam_dist;
    f32 desired_cam_y = py - fwd_y * cam_dist + 4.8f;
    f32 desired_cam_z = pz - fwd_z * cam_dist;

    f32 raw_cam_ground = std::max(-1.0f, snap.plane_count > 0 ? snap.planes[0].ground_h : 0.0f);
    smooth_cam_ground_ = cam_init_ ? lerpf(smooth_cam_ground_, raw_cam_ground, 0.08f) : raw_cam_ground;
    desired_cam_y = std::max(smooth_cam_ground_ + 2.4f, desired_cam_y);

    // sin(roll) is continuous across +-180 deg during inverted flight and loops
    f32 target_roll_hint = std::sin(roll) * 0.28f;

    if (!cam_init_) {
        smooth_cam_x_ = desired_cam_x;
        smooth_cam_y_ = desired_cam_y;
        smooth_cam_z_ = desired_cam_z;
        smooth_roll_  = target_roll_hint;
        cam_init_ = true;
    } else {
        smooth_cam_x_ = lerpf(smooth_cam_x_, desired_cam_x, cam_blend);
        smooth_cam_y_ = lerpf(smooth_cam_y_, desired_cam_y, cam_blend);
        smooth_cam_z_ = lerpf(smooth_cam_z_, desired_cam_z, cam_blend);
        smooth_roll_  = lerpf(smooth_roll_,  target_roll_hint, roll_blend);
    }

    f32 time_sec = (static_cast<f32>(snap.tick) + alpha) * 0.0166667f;
    f32 shake_amp = (snap.plane_count > 0 && snap.planes[0].stalled)
                  ? 0.14f
                  : clampf((airspeed - 52.0f) * 0.0022f, 0.0f, 0.05f);
    f32 shake_y = std::sin(time_sec * 47.0f) * shake_amp;
    f32 shake_x = std::cos(time_sec * 39.0f) * shake_amp * 0.7f;

    f32 target_x = px + fwd_x * 20.0f;
    f32 target_y = py + fwd_y * 20.0f + 1.0f;
    f32 target_z = pz + fwd_z * 20.0f;

    // Singularity-safe camera up vector even when flying straight up/down at +-90 deg
    f32 right_x = std::sin(yaw);
    f32 right_z = std::cos(yaw);
    f32 up_x = right_x * smooth_roll_ - fwd_x * 0.14f * fwd_y;
    f32 up_y = std::cos(smooth_roll_);
    f32 up_z = right_z * smooth_roll_ - fwd_z * 0.14f * fwd_y;

    f32 fov_deg = clampf(56.0f + airspeed * 0.22f, 56.0f, 72.0f);
    Mat4 proj = Mat4::perspective(fov_deg * (PI_F / 180.0f),
                                  static_cast<f32>(width_) / static_cast<f32>(height_),
                                  1.0f, 9500.0f);
    Mat4 view = Mat4::look_at(smooth_cam_x_ + shake_x, smooth_cam_y_ + shake_y, smooth_cam_z_,
                              target_x, target_y, target_z, up_x, up_y, up_z);
    Mat4 vp = Mat4::mul(proj, view);

    // 3D scene goes to the (scaled / multisampled) offscreen target when enabled
    begin_gpu_pass(PASS_SCENE);
    if (use_scene_target_) {
        gl_.BindFramebuffer(GL_FRAMEBUFFER, scene_fbo_);
        glViewport(0, 0, scene_w_, scene_h_);
    } else {
        glViewport(0, 0, width_, height_);
    }

    glClearColor(0.54f, 0.75f, 0.95f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    gl_.UseProgram(prog_3d_);
    gl_.UniformMatrix4fv(loc_vp_, 1, GL_FALSE, vp.m);
    gl_.UniformMatrix4fv(loc_light_vp_, 1, GL_FALSE, light_vp.m);
    gl_.Uniform3f(loc_cam_pos_, smooth_cam_x_, smooth_cam_y_, smooth_cam_z_);
    gl_.Uniform3f(loc_sun_dir_, ldir_x, ldir_y, ldir_z);
    gl_.Uniform3f(loc_fog_color_, 0.54f, 0.75f, 0.95f);
    gl_.Uniform1f(loc_time_, time_sec);
    gl_.Uniform1f(loc_shadows_on_, shadows_enabled_ ? 1.0f : 0.0f);

    if (shadows_enabled_) {
        gl_.ActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, shadow_tex_);
        gl_.Uniform1i(loc_shadow_map_, 0);
    }

    // 1. Atmospheric Sky Dome
    glDisable(GL_DEPTH_TEST);
    Mat4 sky_model = Mat4::translate(smooth_cam_x_, smooth_cam_y_, smooth_cam_z_);
    draw_mesh(mesh_sky_, sky_model.m, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f);
    glEnable(GL_DEPTH_TEST);

    // 2. Island Terrain, Runway, Quonset Hangar, Control Tower & Forest
    Mat4 id = Mat4::identity();
    draw_mesh(mesh_world_, id.m, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f);

    // 3. Soft Ground Contact Shadow beneath player aircraft
    if (snap.plane_count > 0) {
        f32 ground_h = std::max(-1.45f, snap.planes[0].ground_h);
        f32 alt_above = std::max(0.0f, sz - ground_h);
        f32 sh_scale = clampf(1.0f / (1.0f + alt_above * 0.015f), 0.25f, 1.0f);
        f32 sh_alpha = clampf(0.50f / (1.0f + alt_above * 0.014f), 0.06f, 0.50f);

        Mat4 sh_model = Mat4::mul(
            Mat4::translate(px, ground_h + 0.35f, pz),
            Mat4::mul(Mat4::rotate_y(yaw), Mat4::scale(sh_scale, 1.0f, sh_scale)));
        draw_mesh(mesh_shadow_, sh_model.m, 1.0f, 1.0f, 1.0f, sh_alpha, 1.0f);
    }

    // 4. Player & AI Airshow Aircraft + Spinning Prop Disc + Airshow Smoke Trails
    for (u32 i = 0; i < snap.plane_count; ++i) {
        const RenderPlane& pl = snap.planes[i];
        f32 asx = lerpf(pl.prev_x, pl.x, alpha);
        f32 asy = lerpf(pl.prev_y, pl.y, alpha);
        f32 asz = lerpf(pl.prev_z, pl.z, alpha);
        f32 ayaw = lerp_angle(pl.prev_yaw, pl.yaw, alpha);
        f32 apitch = lerpf(pl.prev_pitch, pl.pitch, alpha);
        f32 aroll = lerp_angle(pl.prev_roll, pl.roll, alpha);

        f32 apx, apy, apz;
        sim_to_gl(asx, asy, asz + 1.05f, apx, apy, apz);

        Mat4 m_t = Mat4::translate(apx, apy, apz);
        Mat4 model = Mat4::mul(m_t, Mat4::rotate_ypr(ayaw, apitch, -aroll));

        if (pl.is_player) {
            if (pl.stalled) draw_mesh(mesh_aircraft_, model.m, 1.0f, 0.42f, 0.42f, 1.0f, 0.0f);
            else            draw_mesh(mesh_aircraft_, model.m, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f);
        } else {
            draw_mesh(mesh_aircraft_, model.m, 1.0f, 0.68f, 0.35f, 1.0f, 0.0f);
        }

        // Spinning translucent propeller disc (windmills/stops when fuel reaches 0%)
        glDepthMask(GL_FALSE);
        bool engine_running = (!pl.is_player) || (pl.fuel > 0.001f);
        f32 prop_spin = engine_running ? (time_sec * (14.0f + pl.throttle * 42.0f)) : 0.35f;
        Mat4 prop_model = Mat4::mul(model, Mat4::rotate_x(prop_spin));
        f32 prop_alpha = engine_running
                       ? clampf(0.32f + pl.throttle * 0.45f, 0.25f, 0.78f)
                       : 0.14f;
        draw_mesh(mesh_prop_disc_, prop_model.m, 1.0f, 1.0f, 1.0f, prop_alpha, 1.0f);

        // Airshow wingtip smoke trails when airborne
        f32 trail_strength = pl.on_ground
                           ? 0.0f
                           : clampf(0.28f + pl.throttle * 0.35f + std::fabs(std::sin(aroll)) * 0.25f, 0.25f, 0.88f);
        if (trail_strength > 0.05f) {
            draw_mesh(mesh_wing_trail_, model.m, 1.0f, 1.0f, 1.0f, trail_strength, 1.0f);
        }
        glDepthMask(GL_TRUE);
    }

    // 5. Volumetric 3D Clouds
    for (u32 i = 0; i < snap.cloud_count; ++i) {
        const RenderCloud& cl = snap.clouds[i];
        f32 csx = lerpf(cl.prev_x, cl.x, alpha);
        f32 csy = lerpf(cl.prev_y, cl.y, alpha);
        f32 cgx, cgy, cgz;
        sim_to_gl(csx, csy, cl.z, cgx, cgy, cgz);

        f32 sc = cl.scale * 0.085f;
        Mat4 model = Mat4::mul(Mat4::translate(cgx, cgy, cgz), Mat4::scale(sc, sc, sc));
        draw_mesh(mesh_cloud_, model.m, 1.0f, 1.0f, 1.0f, 0.90f, 0.0f);
    }

    end_gpu_pass();

    // Resolve MSAA and upscale the 3D scene to the window
    begin_gpu_pass(PASS_POST);
    if (use_scene_target_) {
        GLuint src_fbo = scene_fbo_;
        if (resolve_fbo_) {
            gl_.BindFramebuffer(GL_READ_FRAMEBUFFER, scene_fbo_);
            gl_.BindFramebuffer(GL_DRAW_FRAMEBUFFER, resolve_fbo_);
            gl_.BlitFramebuffer(0, 0, scene_w_, scene_h_, 0, 0, scene_w_, scene_h_,
                                GL_COLOR_BUFFER_BIT, GL_NEAREST);
            src_fbo = resolve_fbo_;
        }
        const bool same_size = (scene_w_ == width_ && scene_h_ == height_);
        gl_.BindFramebuffer(GL_READ_FRAMEBUFFER, src_fbo);
        gl_.BindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
        gl_.BlitFramebuffer(0, 0, scene_w_, scene_h_, 0, 0, width_, height_,
                            GL_COLOR_BUFFER_BIT, same_size ? GL_NEAREST : GL_LINEAR);
        gl_.BindFramebuffer(GL_FRAMEBUFFER, 0);
    }
    glViewport(0, 0, width_, height_);
    end_gpu_pass();

    // 6. Aerobatic Airshow 2D HUD (always at native resolution)
    glDisable(GL_DEPTH_TEST);

    f32 hcx = width_ * 0.5f;
    f32 hcy = height_ * 0.5f;

    // Center Flight Path Reticle
    hud_line(hcx - 26.0f, hcy, hcx - 9.0f, hcy, 2.0f, 0.35f, 0.98f, 0.65f, 0.85f);
    hud_line(hcx + 9.0f, hcy, hcx + 26.0f, hcy, 2.0f, 0.35f, 0.98f, 0.65f, 0.85f);
    hud_line(hcx, hcy - 14.0f, hcx, hcy - 5.0f, 2.0f, 0.35f, 0.98f, 0.65f, 0.85f);

    // Bold Centered Stunt Trick Callout Banner
    if (snap.stunt_callout_timer > 0.0f && snap.stunt_callout[0] != '\0') {
        f32 text_len = static_cast<f32>(std::strlen(snap.stunt_callout)) * 6.0f * 2.4f;
        f32 bx0 = hcx - text_len * 0.5f - 18.0f;
        f32 bx1 = hcx + text_len * 0.5f + 18.0f;
        hud_rect(bx0, 102.0f, bx1, 134.0f, 0.04f, 0.09f, 0.16f, 0.84f);
        hud_rect_outline(bx0, 102.0f, bx1, 134.0f, 1.0f, 0.85f, 0.20f, 0.95f);
        hud_text(hcx - text_len * 0.5f, 110.0f, snap.stunt_callout, 1.0f, 0.90f, 0.22f, 2.4f);
    }

    // Top-Left Aerobatic Flight Telemetry Card (with Fuel Gauge & Mode Indicator)
    hud_rect(12.0f, 12.0f, 456.0f, 162.0f, 0.04f, 0.07f, 0.12f, 0.80f);
    hud_rect_outline(12.0f, 12.0f, 456.0f, 162.0f, 0.25f, 0.58f, 0.88f, 0.90f);

    if (snap.plane_count > 0) {
        const RenderPlane& pl = snap.planes[0];
        i32 hdg = static_cast<i32>(compass_heading_deg(yaw) + 0.5f) % 360;
        f32 fuel = clampf(pl.fuel, 0.0f, 1.0f);
        i32 fuel_pct = static_cast<i32>(fuel * 100.0f + 0.5f);
        bool low_fuel = (fuel <= 0.22f);
        bool crit_fuel = (fuel <= 0.12f);

        char l1[64], l2[64], l3[64], l4[64], fuel_lbl[48];
        std::snprintf(l1, sizeof(l1), "SPD:%3.0f KT  ALT:%4.0f M  HDG:%03d", pl.airspeed * 1.94f, sz, hdg);
        std::snprintf(l2, sizeof(l2), "THR:%3.0f%%   FLP:%s   TRICKS:%u  SCORE:%u",
                      throttle * 100.0f, pl.flaps > 0.5f ? "15" : "00",
                      snap.tricks_completed, snap.score);
        std::snprintf(l3, sizeof(l3), "%s", pl.stalled ? "!! LOW AIRSPEED - LOWER NOSE !!" : snap.status_msg);

        bool alert = pl.stalled || crit_fuel ||
                     (std::strncmp(snap.status_msg, "!!", 2) == 0) ||
                     (std::strstr(snap.status_msg, "NO FUEL") != nullptr) ||
                     (std::strstr(snap.status_msg, "ENGINE OUT") != nullptr) ||
                     (std::strstr(snap.status_msg, "OUT OF FUEL") != nullptr) ||
                     (std::strstr(snap.status_msg, "COLLISION") != nullptr) ||
                     (std::strstr(snap.status_msg, "IMPACT") != nullptr) ||
                     (std::strstr(snap.status_msg, "SPLASHDOWN") != nullptr);

        hud_text(22.0f, 22.0f, l1, 0.45f, 0.96f, 0.70f, 1.6f);
        hud_text(22.0f, 42.0f, l2, 0.88f, 0.93f, 0.99f, 1.6f);

        // Cockpit Fuel Gauge Bar + Percentage + Active Flight Mode
        f32 pulse = 0.65f + 0.35f * std::sin(time_sec * 10.0f);
        f32 fr = crit_fuel ? 1.0f : (low_fuel ? 1.0f : 0.22f);
        f32 fg = crit_fuel ? (0.22f * pulse) : (low_fuel ? 0.78f : 0.92f);
        f32 fb = crit_fuel ? (0.22f * pulse) : (low_fuel ? 0.18f : 0.56f);

        hud_text(22.0f, 64.0f, "FUEL:", 0.85f, 0.92f, 0.98f, 1.6f);
        const f32 gx0 = 74.0f, gy0 = 63.0f, gx1 = 218.0f, gy1 = 76.0f;
        hud_rect(gx0, gy0, gx1, gy1, 0.08f, 0.12f, 0.18f, 0.92f);
        if (fuel > 0.001f) {
            f32 fill_x1 = gx0 + 2.0f + fuel * (gx1 - gx0 - 4.0f);
            hud_rect(gx0 + 2.0f, gy0 + 2.0f, fill_x1, gy1 - 2.0f, fr, fg, fb, 0.95f);
        }
        // 25%, 50%, 75% gauge graduation ticks
        for (i32 q = 1; q <= 3; ++q) {
            f32 tx = gx0 + (gx1 - gx0) * (0.25f * static_cast<f32>(q));
            hud_line(tx, gy0 + 1.0f, tx, gy1 - 1.0f, 1.0f, 0.04f, 0.07f, 0.12f, 0.85f);
        }
        hud_rect_outline(gx0, gy0, gx1, gy1,
                         crit_fuel ? 1.0f : 0.35f,
                         crit_fuel ? 0.32f : 0.68f,
                         crit_fuel ? 0.32f : 0.92f, 0.95f);

        const char* mode_tag = (fuel <= 0.001f) ? "ENGINE OUT"
                             : (pl.gear > 0.5f) ? "LAND MODE "
                                                : "STUNT MODE";
        std::snprintf(fuel_lbl, sizeof(fuel_lbl), "%3d%% [%s]", fuel_pct, mode_tag);
        hud_text(226.0f, 64.0f, fuel_lbl, fr, fg, fb, 1.55f);

        hud_text(22.0f, 84.0f, l3, 1.0f, alert ? 0.30f : 0.85f, alert ? 0.30f : 0.35f, 1.5f);

        std::snprintf(l4, sizeof(l4), "COMBO: x%u", snap.combo_multiplier);
        hud_text(22.0f, 104.0f, l4, 1.0f, 0.85f, 0.20f, 1.5f);
        if (snap.combo_timer > 0.0f) {
            hud_rect(125.0f, 107.0f, 225.0f, 115.0f, 0.15f, 0.18f, 0.22f, 0.85f);
            f32 fill_w = clampf(snap.combo_timer / 6.5f, 0.0f, 1.0f) * 100.0f;
            hud_rect(125.0f, 107.0f, 125.0f + fill_w, 115.0f, 1.0f, 0.85f, 0.18f, 0.95f);
        }

        hud_text(22.0f, 124.0f, "STUNTS: ROLLS, LOOPS, INVERTED, KNIFE-EDGE, STALL TURN", 0.55f, 0.82f, 0.96f, 1.2f);
        hud_text(22.0f, 144.0f, "[W/S] THR [ARROWS] STICK [G] GEAR/MODE [F] FLAPS [R] RST", 0.60f, 0.72f, 0.85f, 1.25f);
    }

    // Top-Right Performance Telemetry Card
    f32 rx0 = static_cast<f32>(width_) - 380.0f;
    if (rx0 > 470.0f) {
        hud_rect(rx0, 12.0f, static_cast<f32>(width_) - 12.0f, 82.0f, 0.04f, 0.07f, 0.12f, 0.76f);
        hud_rect_outline(rx0, 12.0f, static_cast<f32>(width_) - 12.0f, 82.0f, 0.25f, 0.58f, 0.88f, 0.90f);
        char p1[64], p2[64], p3[64];
        std::snprintf(p1, sizeof(p1), "OPENGL %dX%d  FPS:%5.1f", width_, height_, telemetry.avg_fps());
        if (telemetry.gpu_total_ms >= 0.0) {
            std::snprintf(p2, sizeof(p2), "SIM %.2fMS  GPU %.2fMS", telemetry.last_sim_ms, telemetry.gpu_total_ms);
        } else {
            std::snprintf(p2, sizeof(p2), "SIM %.2fMS  CPU DRAW %.2fMS", telemetry.last_sim_ms, telemetry.last_render_ms);
        }
        char shadow_tag[16];
        if (shadows_enabled_) std::snprintf(shadow_tag, sizeof(shadow_tag), "SHD%d", shadow_res_);
        else                  std::snprintf(shadow_tag, sizeof(shadow_tag), "SHD OFF");
        std::snprintf(p3, sizeof(p3), "[F4] %s%s %d%% AA%d %s",
                      requested_quality_ == QualityPreset::Auto ? "AUTO:" : "",
                      quality_name(settings_.preset),
                      static_cast<i32>(settings_.render_scale * 100.0f + 0.5f),
                      settings_.msaa_samples, shadow_tag);
        hud_text(rx0 + 10.0f, 22.0f, p1, 0.42f, 0.90f, 1.0f, 1.5f);
        hud_text(rx0 + 10.0f, 42.0f, p2, 1.0f, 0.78f, 0.38f, 1.5f);
        hud_text(rx0 + 10.0f, 62.0f, p3, 0.72f, 0.82f, 0.92f, 1.5f);
    }

    // Bottom-Right Island Airspace Radar (with Refueling Ramp Pad Indicator)
    f32 rad_r = 58.0f;
    f32 rcx = static_cast<f32>(width_) - rad_r - 18.0f;
    f32 rcy = static_cast<f32>(height_) - rad_r - 18.0f;
    if (rcx > 140.0f && rcy > 160.0f) {
        hud_circle(rcx, rcy, rad_r, 0.04f, 0.08f, 0.13f, 0.78f);
        f32 rscale = rad_r / 2100.0f;
        hud_line(rcx - 240.0f * rscale, rcy, rcx + 240.0f * rscale, rcy, 2.0f, 0.65f, 0.70f, 0.76f, 0.9f);

        // North refueling ramp pad marker (pulses amber when fuel < 25%)
        bool need_refuel = (snap.plane_count > 0 && snap.planes[0].fuel < 0.25f);
        f32 rp_pulse = need_refuel ? (0.6f + 0.4f * std::sin(time_sec * 8.0f)) : 1.0f;
        hud_line(rcx - 140.0f * rscale, rcy - 56.0f * rscale,
                 rcx + 115.0f * rscale, rcy - 56.0f * rscale,
                 2.0f,
                 need_refuel ? 1.0f : 0.30f,
                 need_refuel ? (0.78f * rp_pulse) : 0.85f,
                 need_refuel ? 0.18f : 1.0f,
                 0.95f);

        // AI airshow wingmen blips
        for (u32 i = 1; i < snap.plane_count; ++i) {
            f32 ax = rcx + snap.planes[i].x * rscale;
            f32 ay = rcy - snap.planes[i].y * rscale; // screen Y down, sim +Y North
            hud_circle(ax, ay, 2.4f, 1.0f, 0.68f, 0.30f, 0.9f);
        }

        f32 pbx = rcx + sx * rscale;
        f32 pby = rcy - sy * rscale;
        hud_circle(pbx, pby, 3.5f, 0.35f, 1.0f, 0.50f, 1.0f);
        hud_line(pbx, pby, pbx + std::cos(yaw) * 12.0f, pby - std::sin(yaw) * 12.0f, 2.0f, 0.35f, 1.0f, 0.50f, 1.0f);
    }

    begin_gpu_pass(PASS_HUD);
    gl_.UseProgram(prog_2d_);
    gl_.Uniform2f(loc_2d_screen_, static_cast<f32>(width_), static_cast<f32>(height_));
    gl_.BindVertexArray(hud_vao_);
    gl_.BindBuffer(GL_ARRAY_BUFFER, hud_vbo_);

    if (!hud_tris_.empty()) {
        gl_.BufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(hud_tris_.size() * sizeof(Vertex2D)),
                       hud_tris_.data(), GL_DYNAMIC_DRAW);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(hud_tris_.size()));
    }
    if (!hud_lines_.empty()) {
        gl_.BufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(hud_lines_.size() * sizeof(Vertex2D)),
                       hud_lines_.data(), GL_DYNAMIC_DRAW);
        glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(hud_lines_.size()));
    }

    end_gpu_pass();

    glPolygonMode(GL_FRONT_AND_BACK, flags.show_dirty_rects ? GL_LINE : GL_FILL);

    // Auto quality: step down one preset if this GPU can't hold ~60 FPS
    if (requested_quality_ == QualityPreset::Auto && auto_adjust_ &&
        governor_.feed(telemetry.last_frame_ms, telemetry.gpu_total_ms, settings_.preset)) {
        QualityPreset lower = lower_preset(settings_.preset);
        std::fprintf(stderr, "Auto quality: GPU too slow, switching %s -> %s\n",
                     quality_name(settings_.preset), quality_name(lower));
        apply_settings(settings_for_preset(lower));
    }

    telemetry.dirty_rect_count = 1;
    telemetry.dirty_pixel_pct = 100.0f;
}

void GL33Backend::hud_rect(f32 x0, f32 y0, f32 x1, f32 y1, f32 r, f32 g, f32 b, f32 a) {
    hud_tris_.push_back({x0, y0, r, g, b, a});
    hud_tris_.push_back({x1, y0, r, g, b, a});
    hud_tris_.push_back({x1, y1, r, g, b, a});
    hud_tris_.push_back({x0, y0, r, g, b, a});
    hud_tris_.push_back({x1, y1, r, g, b, a});
    hud_tris_.push_back({x0, y1, r, g, b, a});
}

void GL33Backend::hud_rect_outline(f32 x0, f32 y0, f32 x1, f32 y1, f32 r, f32 g, f32 b, f32 a) {
    hud_lines_.push_back({x0, y0, r, g, b, a}); hud_lines_.push_back({x1, y0, r, g, b, a});
    hud_lines_.push_back({x1, y0, r, g, b, a}); hud_lines_.push_back({x1, y1, r, g, b, a});
    hud_lines_.push_back({x1, y1, r, g, b, a}); hud_lines_.push_back({x0, y1, r, g, b, a});
    hud_lines_.push_back({x0, y1, r, g, b, a}); hud_lines_.push_back({x0, y0, r, g, b, a});
}

void GL33Backend::hud_line(f32 x0, f32 y0, f32 x1, f32 y1, f32 thickness, f32 r, f32 g, f32 b, f32 a) {
    (void)thickness;
    hud_lines_.push_back({x0, y0, r, g, b, a});
    hud_lines_.push_back({x1, y1, r, g, b, a});
}

void GL33Backend::hud_circle(f32 cx, f32 cy, f32 rad, f32 r, f32 g, f32 b, f32 a) {
    for (i32 i = 0; i < HUD_CIRCLE_SEGS; ++i) {
        hud_tris_.push_back({cx, cy, r, g, b, a});
        hud_tris_.push_back({cx + s_circle_cos[i]     * rad, cy + s_circle_sin[i]     * rad, r, g, b, a});
        hud_tris_.push_back({cx + s_circle_cos[i + 1] * rad, cy + s_circle_sin[i + 1] * rad, r, g, b, a});
    }
}

void GL33Backend::hud_tri(f32 x0, f32 y0, f32 x1, f32 y1, f32 x2, f32 y2, f32 r, f32 g, f32 b, f32 a) {
    hud_tris_.push_back({x0, y0, r, g, b, a});
    hud_tris_.push_back({x1, y1, r, g, b, a});
    hud_tris_.push_back({x2, y2, r, g, b, a});
}

void GL33Backend::hud_text(f32 x, f32 y, const char* str, f32 r, f32 g, f32 b, f32 scale) {
    f32 cx = x;
    for (const char* p = str; *p != '\0'; ++p) {
        const u8* cols = lookup_glyph(*p);
        for (i32 col = 0; col < 5; ++col) {
            u8 bits = cols[col];
            for (i32 row = 0; row < 7; ++row) {
                if (bits & (1u << row)) {
                    hud_rect(cx + col * scale, y + row * scale,
                             cx + (col + 1) * scale, y + (row + 1) * scale, r, g, b, 1.0f);
                }
            }
        }
        cx += 6.0f * scale;
    }
}