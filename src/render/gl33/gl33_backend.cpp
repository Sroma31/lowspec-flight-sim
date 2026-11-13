#include "gl33_backend.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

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

f32 island_height(f32 sx, f32 sy) {
    if (sx >= -270.0f && sx <= 270.0f && sy >= -75.0f && sy <= 75.0f) return 0.0f;

    f32 r = std::sqrt(sx * sx + sy * sy);
    f32 coast = 710.0f + std::sin(sx * 0.008f) * 58.0f + std::cos(sy * 0.009f) * 58.0f;
    if (r >= coast) {
        f32 ring = std::fabs(r - 1900.0f);
        if (ring < 480.0f) {
            f32 ridge = std::sin(sx * 0.0045f) * std::cos(sy * 0.0045f) +
                        std::sin((sx + sy) * 0.009f) * 0.5f;
            if (ridge > 0.12f) {
                return (ridge - 0.12f) * 240.0f * (1.0f - ring / 480.0f);
            }
        }
        return -1.5f;
    }

    f32 inland = clampf((coast - r) / 190.0f, 0.0f, 1.0f);
    f32 apron_clear = clampf((r - 245.0f) / 120.0f, 0.0f, 1.0f);
    f32 hills = std::sin(sx * 0.007f) * std::cos(sy * 0.007f) +
                std::sin((sx - sy) * 0.015f) * 0.45f;
    f32 h = std::max(0.2f, (hills + 0.55f) * 48.0f) * inland * apron_clear;

    f32 dx = sx + 220.0f;
    f32 dy = sy + 350.0f;
    h += std::exp(-(dx * dx + dy * dy) / (195.0f * 195.0f)) * 140.0f;
    return h;
}

// Compute smooth terrain surface normal via central finite differences
void island_normal_gl(f32 sx, f32 sy, f32& nx, f32& ny, f32& nz) {
    constexpr f32 E = 6.0f;
    f32 hx0 = island_height(sx - E, sy);
    f32 hx1 = island_height(sx + E, sy);
    f32 hy0 = island_height(sx, sy - E);
    f32 hy1 = island_height(sx, sy + E);

    // GL coords: gx = sx, gy = h, gz = -sy
    f32 dh_dgx = (hx1 - hx0) / (2.0f * E);
    f32 dh_dgz = -(hy1 - hy0) / (2.0f * E);

    nx = -dh_dgx;
    ny = 1.0f;
    nz = -dh_dgz;
    f32 nl = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (nl > 1e-6f) { nx /= nl; ny /= nl; nz /= nl; }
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

const u8* lookup_glyph(char c) {
    if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    for (const auto& g : FONT_5X7) {
        if (g.ch == c) return g.cols;
    }
    return FONT_5X7[0].cols;
}

const char* VS_3D_SRC = R"(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec4 aColor;

uniform mat4 uVP;
uniform mat4 uModel;

out vec3 vWorldPos;
out vec3 vNormal;
out vec4 vColor;

void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = mat3(uModel) * aNormal;
    vColor = aColor;
    gl_Position = uVP * wp;
}
)";

const char* FS_3D_SRC = R"(
#version 330 core
in vec3 vWorldPos;
in vec3 vNormal;
in vec4 vColor;

uniform vec3 uCamPos;
uniform vec3 uSunDir;
uniform vec3 uFogColor;
uniform vec4 uTint;
uniform float uTime;
uniform float uUnlit;

out vec4 FragColor;

void main() {
    vec3 L = normalize(uSunDir);

    if (uUnlit > 0.5) {
        // Sky dome & glowing elements with sun disc scattering
        vec3 viewDir = normalize(vWorldPos - uCamPos);
        float sunAmt = max(dot(viewDir, L), 0.0);
        vec3 sunGlow = vec3(1.0, 0.92, 0.72) * pow(sunAmt, 32.0) * 0.55
                     + vec3(1.0, 0.98, 0.90) * smoothstep(0.9985, 0.9996, sunAmt) * 1.4;
        FragColor = vec4(vColor.rgb * uTint.rgb + sunGlow, vColor.a * uTint.a);
        return;
    }

    vec3 N = normalize(vNormal);
    vec3 V = normalize(uCamPos - vWorldPos);

    float ndotl = max(dot(N, L), 0.0);
    // Warm-cool hemisphere + wrap diffuse lighting for smooth Three.js-style shading
    float wrapDiff = max((dot(N, L) + 0.35) / 1.35, 0.0);
    vec3 hemi = mix(vec3(0.26, 0.30, 0.36), vec3(0.58, 0.72, 0.90), N.y * 0.5 + 0.5);
    vec3 baseCol = vColor.rgb * uTint.rgb;

    float spec = 0.0;
    if (vWorldPos.y < -0.5 && N.y > 0.9) {
        // Animated ocean wave sparkles & Fresnel sky reflection
        float w1 = sin(vWorldPos.x * 0.042 + uTime * 2.2) * cos(vWorldPos.z * 0.042 - uTime * 1.7);
        float w2 = cos((vWorldPos.x + vWorldPos.z) * 0.085 - uTime * 2.6);
        vec3 waveN = normalize(vec3(w1 * 0.16, 1.0, w2 * 0.16));
        vec3 H = normalize(L + V);
        spec = pow(max(dot(waveN, H), 0.0), 64.0) * 0.95;
        float fresnel = pow(1.0 - max(dot(V, waveN), 0.0), 3.0);
        baseCol = mix(baseCol + vec3(0.02, 0.07, 0.11) * w1, vec3(0.45, 0.72, 0.95), fresnel * 0.45);
    } else {
        vec3 H = normalize(L + V);
        spec = pow(max(dot(N, H), 0.0), 28.0) * 0.18;
    }

    vec3 lit = baseCol * (hemi + vec3(1.05, 0.97, 0.86) * (ndotl * 0.75 + wrapDiff * 0.25))
             + vec3(1.0, 0.96, 0.88) * spec;

    float dist = length(uCamPos - vWorldPos);
    float fogFactor = clamp((dist - 750.0) / 2900.0, 0.0, 1.0);
    fogFactor = fogFactor * fogFactor;
    vec3 finalCol = mix(lit, uFogColor, fogFactor);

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
    destroy_mesh(mesh_sky_);
    destroy_mesh(mesh_world_);
    destroy_mesh(mesh_aircraft_);
    destroy_mesh(mesh_shadow_);
    destroy_mesh(mesh_ring_);
    destroy_mesh(mesh_cloud_);
    if (hud_vbo_) gl_.DeleteBuffers(1, &hud_vbo_);
    if (hud_vao_) gl_.DeleteVertexArrays(1, &hud_vao_);
    if (prog_3d_) gl_.DeleteProgram(prog_3d_);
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

bool GL33Backend::init(i32 width, i32 height) {
    if (!load_gl33_procs(gl_)) {
        std::fprintf(stderr, "Failed to load OpenGL 3.3 procedures.\n");
        return false;
    }

    prog_3d_ = compile_program(gl_, VS_3D_SRC, FS_3D_SRC);
    prog_2d_ = compile_program(gl_, VS_2D_SRC, FS_2D_SRC);
    if (!prog_3d_ || !prog_2d_) return false;

    loc_vp_        = gl_.GetUniformLocation(prog_3d_, "uVP");
    loc_model_     = gl_.GetUniformLocation(prog_3d_, "uModel");
    loc_cam_pos_   = gl_.GetUniformLocation(prog_3d_, "uCamPos");
    loc_sun_dir_   = gl_.GetUniformLocation(prog_3d_, "uSunDir");
    loc_fog_color_ = gl_.GetUniformLocation(prog_3d_, "uFogColor");
    loc_tint_      = gl_.GetUniformLocation(prog_3d_, "uTint");
    loc_time_      = gl_.GetUniformLocation(prog_3d_, "uTime");
    loc_unlit_     = gl_.GetUniformLocation(prog_3d_, "uUnlit");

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
    build_shadow_mesh();
    build_ring_mesh();
    build_cloud_mesh();

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_MULTISAMPLE);

    initialized_ = true;
    resize(width, height);
    return true;
}

void GL33Backend::resize(i32 width, i32 height) {
    width_ = (width > 0) ? width : 960;
    height_ = (height > 0) ? height : 540;
    glViewport(0, 0, width_, height_);
}

void GL33Backend::build_sky_dome() {
    std::vector<Vertex3D> v;
    constexpr i32 RINGS = 16;
    constexpr i32 SEGS  = 32;
    constexpr f32 RAD   = 3400.0f;

    auto sky_vert = [&](f32 elev, f32 azim) -> Vertex3D {
        f32 y = std::sin(elev) * RAD;
        f32 r_horiz = std::cos(elev) * RAD;
        f32 x = std::cos(azim) * r_horiz;
        f32 z = std::sin(azim) * r_horiz;

        // Smooth atmospheric gradient from warm horizon haze to deep zenith blue
        f32 t = clampf(std::sin(elev), 0.0f, 1.0f);
        f32 curve = std::pow(t, 0.55f);
        f32 r = lerpf(0.76f, 0.14f, curve);
        f32 g = lerpf(0.86f, 0.42f, curve);
        f32 b = lerpf(0.96f, 0.84f, curve);
        if (elev < 0.0f) {
            r = 0.55f; g = 0.76f; b = 0.94f;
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
    verts.reserve(160000);

    // Higher-density smooth-normal terrain mesh (160x160 grid over 5200m)
    constexpr i32 GRID = 160;
    constexpr f32 HALF = 2600.0f;
    constexpr f32 STEP = (HALF * 2.0f) / static_cast<f32>(GRID);

    auto vert_at = [](f32 sx, f32 sy) -> Vertex3D {
        f32 h = island_height(sx, sy);
        f32 gx, gy, gz, nx, ny, nz;
        sim_to_gl(sx, sy, h, gx, gy, gz);
        island_normal_gl(sx, sy, nx, ny, nz);

        f32 r, g, b;
        if (h < -0.5f) {
            r = 0.05f; g = 0.27f; b = 0.54f;
            nx = 0.0f; ny = 1.0f; nz = 0.0f;
        } else if (h < 1.2f) {
            f32 rad = std::sqrt(sx * sx + sy * sy);
            f32 coast = 710.0f + std::sin(sx * 0.008f) * 58.0f + std::cos(sy * 0.009f) * 58.0f;
            if (rad > coast - 28.0f) {
                r = 0.88f; g = 0.80f; b = 0.58f; // Sandy beach
            } else {
                f32 patch = std::sin(sx * 0.03f) * std::cos(sy * 0.03f) * 0.04f;
                r = 0.21f + patch; g = 0.53f + patch; b = 0.23f;
            }
        } else if (h < 54.0f) {
            f32 t = h / 54.0f;
            r = lerpf(0.20f, 0.15f, t);
            g = lerpf(0.51f, 0.37f, t);
            b = lerpf(0.22f, 0.17f, t);
        } else if (h < 96.0f) {
            r = 0.46f; g = 0.44f; b = 0.42f;
        } else {
            r = 0.95f; g = 0.97f; b = 1.00f;
        }
        return {gx, gy, gz, nx, ny, nz, r, g, b, 1.0f};
    };

    for (i32 j = 0; j < GRID; ++j) {
        f32 sy0 = -HALF + j * STEP;
        f32 sy1 = sy0 + STEP;
        for (i32 i = 0; i < GRID; ++i) {
            f32 sx0 = -HALF + i * STEP;
            f32 sx1 = sx0 + STEP;

            Vertex3D v00 = vert_at(sx0, sy0);
            Vertex3D v10 = vert_at(sx1, sy0);
            Vertex3D v11 = vert_at(sx1, sy1);
            Vertex3D v01 = vert_at(sx0, sy1);

            verts.push_back(v00); verts.push_back(v10); verts.push_back(v11);
            verts.push_back(v00); verts.push_back(v11); verts.push_back(v01);
        }
    }

    // Runway 09 + taxiway + markings
    push_box(verts, 0.0f, 0.12f, 0.0f, 460.0f, 0.24f, 52.0f, 0.17f, 0.18f, 0.21f);
    push_box(verts, 0.0f, 0.10f, -38.0f, 240.0f, 0.20f, 14.0f, 0.20f, 0.21f, 0.24f);
    push_box(verts, 0.0f, 0.26f, -24.0f, 456.0f, 0.05f, 1.4f, 0.94f, 0.95f, 0.97f);
    push_box(verts, 0.0f, 0.26f,  24.0f, 456.0f, 0.05f, 1.4f, 0.94f, 0.95f, 0.97f);
    for (f32 rx = -185.0f; rx <= 185.0f; rx += 34.0f) {
        push_box(verts, rx, 0.26f, 0.0f, 18.0f, 0.05f, 1.6f, 0.95f, 0.96f, 0.98f);
    }
    for (f32 rz = -18.0f; rz <= 18.0f; rz += 6.0f) {
        push_box(verts, -212.0f, 0.26f, rz, 16.0f, 0.05f, 2.5f, 0.95f, 0.96f, 0.98f);
        push_box(verts,  212.0f, 0.26f, rz, 16.0f, 0.05f, 2.5f, 0.95f, 0.96f, 0.98f);
    }

    // Airport Hangar & Control Tower
    push_box(verts, -40.0f, 8.0f, -64.0f, 42.0f, 16.0f, 26.0f, 0.74f, 0.78f, 0.84f);
    push_box(verts, -40.0f, 16.6f, -64.0f, 44.0f, 1.4f, 28.0f, 0.16f, 0.44f, 0.78f);
    push_box(verts, 25.0f, 15.0f, -62.0f, 10.0f, 30.0f, 10.0f, 0.86f, 0.88f, 0.90f);
    push_box(verts, 25.0f, 32.5f, -62.0f, 15.0f, 5.5f, 15.0f, 0.18f, 0.58f, 0.86f);
    push_box(verts, 25.0f, 36.2f, -62.0f, 17.0f, 1.8f, 17.0f, 0.90f, 0.24f, 0.22f);
    push_box(verts, 25.0f, 42.0f, -62.0f, 0.8f, 10.0f, 0.8f, 0.94f, 0.26f, 0.26f);

    // 3D Pine Trees
    for (i32 k = 0; k < 240; ++k) {
        f32 a = static_cast<f32>(k) * 2.39996f;
        f32 rad = 265.0f + static_cast<f32>((k * 73) % 380);
        f32 sx = std::cos(a) * rad;
        f32 sy = std::sin(a) * rad;
        if (sx >= -285.0f && sx <= 285.0f && sy >= -95.0f && sy <= 95.0f) continue;

        f32 h = island_height(sx, sy);
        if (h < 0.5f || h > 55.0f) continue;

        f32 gx, gy, gz;
        sim_to_gl(sx, sy, h, gx, gy, gz);
        f32 th = 9.0f + static_cast<f32>(k % 6);
        f32 tw = th * 0.42f;

        push_box(verts, gx, gy + 1.5f, gz, 1.1f, 3.0f, 1.1f, 0.36f, 0.24f, 0.14f);
        f32 y_base = gy + 2.6f;
        f32 y_top  = gy + 2.6f + th;
        push_tri(verts, gx - tw, y_base, gz + tw, gx + tw, y_base, gz + tw, gx, y_top, gz, 0.12f, 0.40f, 0.16f);
        push_tri(verts, gx + tw, y_base, gz + tw, gx + tw, y_base, gz - tw, gx, y_top, gz, 0.10f, 0.34f, 0.14f);
        push_tri(verts, gx + tw, y_base, gz - tw, gx - tw, y_base, gz - tw, gx, y_top, gz, 0.11f, 0.37f, 0.15f);
        push_tri(verts, gx - tw, y_base, gz - tw, gx - tw, y_base, gz + tw, gx, y_top, gz, 0.14f, 0.44f, 0.18f);
    }

    mesh_world_ = upload_mesh(verts);
}

void GL33Backend::build_aircraft_mesh() {
    std::vector<Vertex3D> v;
    // Sleek sculpted fuselage + nose cone + tail cone
    push_box(v, 0.0f, 0.0f, 0.0f, 9.5f, 1.45f, 1.65f, 0.95f, 0.97f, 1.0f);
    push_tri(v, 4.75f,  0.72f,  0.82f,  8.8f, -0.1f, 0.0f,  4.75f,  0.72f, -0.82f, 0.97f, 0.98f, 1.0f);
    push_tri(v, 4.75f, -0.72f, -0.82f,  8.8f, -0.1f, 0.0f,  4.75f, -0.72f,  0.82f, 0.78f, 0.82f, 0.88f);
    push_tri(v, 4.75f, -0.72f,  0.82f,  8.8f, -0.1f, 0.0f,  4.75f,  0.72f,  0.82f, 0.88f, 0.91f, 0.96f);
    push_tri(v, 4.75f,  0.72f, -0.82f,  8.8f, -0.1f, 0.0f,  4.75f, -0.72f, -0.82f, 0.88f, 0.91f, 0.96f);

    push_tri(v, -4.75f,  0.72f, -0.82f, -8.8f, 0.25f, 0.0f, -4.75f,  0.72f,  0.82f, 0.93f, 0.95f, 0.99f);
    push_tri(v, -4.75f, -0.72f,  0.82f, -8.8f, 0.25f, 0.0f, -4.75f, -0.72f, -0.82f, 0.72f, 0.76f, 0.82f);
    push_tri(v, -4.75f,  0.72f,  0.82f, -8.8f, 0.25f, 0.0f, -4.75f, -0.72f,  0.82f, 0.85f, 0.88f, 0.93f);
    push_tri(v, -4.75f, -0.72f, -0.82f, -8.8f, 0.25f, 0.0f, -4.75f,  0.72f, -0.82f, 0.85f, 0.88f, 0.93f);

    // Tinted glass canopy
    push_box(v, 1.4f, 1.02f, 0.0f, 3.6f, 0.82f, 1.12f, 0.14f, 0.56f, 0.88f);

    // Swept main wings + blue racing stripes + wingtip nav lights
    push_box(v, 0.3f, 0.05f, 0.0f, 3.1f, 0.22f, 16.8f, 0.93f, 0.96f, 0.99f);
    push_box(v, -0.2f, 0.18f, -5.6f, 2.3f, 0.06f, 2.4f, 0.12f, 0.46f, 0.88f);
    push_box(v, -0.2f, 0.18f,  5.6f, 2.3f, 0.06f, 2.4f, 0.12f, 0.46f, 0.88f);
    // Red (left/-Z) and Green (right/+Z) wingtip beacons
    push_box(v, 0.3f, 0.08f, -8.5f, 0.6f, 0.26f, 0.4f, 0.96f, 0.18f, 0.18f);
    push_box(v, 0.3f, 0.08f,  8.5f, 0.6f, 0.26f, 0.4f, 0.18f, 0.94f, 0.32f);

    // Horizontal & vertical tail stabilizers
    push_box(v, -7.2f, 0.3f, 0.0f, 1.8f, 0.18f, 5.8f, 0.88f, 0.91f, 0.95f);
    push_box(v, -7.0f, 1.8f, 0.0f, 2.1f, 2.8f, 0.22f, 0.12f, 0.46f, 0.88f);

    // Exhaust nozzles
    push_box(v, -5.2f, -0.1f, -0.45f, 1.2f, 0.55f, 0.55f, 0.16f, 0.18f, 0.22f);
    push_box(v, -5.2f, -0.1f,  0.45f, 1.2f, 0.55f, 0.55f, 0.16f, 0.18f, 0.22f);

    mesh_aircraft_ = upload_mesh(v);
}

void GL33Backend::build_shadow_mesh() {
    std::vector<Vertex3D> v;
    // Aircraft-shaped dark ground shadow
    push_tri(v,  8.5f, 0.0f,  0.0f, -8.0f, 0.0f, -1.4f, -8.0f, 0.0f,  1.4f, 0.04f, 0.06f, 0.08f, 0.48f);
    push_tri(v,  1.6f, 0.0f,  0.0f, -1.6f, 0.0f, -8.4f, -1.6f, 0.0f,  8.4f, 0.04f, 0.06f, 0.08f, 0.48f);
    push_tri(v, -6.2f, 0.0f,  0.0f, -8.2f, 0.0f, -2.9f, -8.2f, 0.0f,  2.9f, 0.04f, 0.06f, 0.08f, 0.48f);
    mesh_shadow_ = upload_mesh(v);
}

void GL33Backend::build_ring_mesh() {
    std::vector<Vertex3D> v;
    constexpr i32 SEGS = 36;
    constexpr f32 R_MAJ = 1.0f;
    constexpr f32 R_MIN = 0.08f;

    for (i32 i = 0; i < SEGS; ++i) {
        f32 a0 = (2.0f * PI_F * i) / SEGS;
        f32 a1 = (2.0f * PI_F * (i + 1)) / SEGS;
        f32 cy0 = std::cos(a0) * R_MAJ, cz0 = std::sin(a0) * R_MAJ;
        f32 cy1 = std::cos(a1) * R_MAJ, cz1 = std::sin(a1) * R_MAJ;

        for (i32 j = 0; j < 10; ++j) {
            f32 b0 = (2.0f * PI_F * j) / 10.0f;
            f32 b1 = (2.0f * PI_F * (j + 1)) / 10.0f;

            auto pt = [&](f32 a, f32 cy, f32 cz, f32 b, f32& ox, f32& oy, f32& oz) {
                f32 r = R_MAJ + std::cos(b) * R_MIN;
                ox = std::sin(b) * R_MIN;
                oy = std::cos(a) * r;
                oz = std::sin(a) * r;
            };

            f32 x00, y00, z00, x10, y10, z10, x11, y11, z11, x01, y01, z01;
            pt(a0, cy0, cz0, b0, x00, y00, z00);
            pt(a1, cy1, cz1, b0, x10, y10, z10);
            pt(a1, cy1, cz1, b1, x11, y11, z11);
            pt(a0, cy0, cz0, b1, x01, y01, z01);

            push_tri(v, x00, y00, z00, x10, y10, z10, x11, y11, z11, 1.0f, 1.0f, 1.0f, 0.92f);
            push_tri(v, x00, y00, z00, x11, y11, z11, x01, y01, z01, 1.0f, 1.0f, 1.0f, 0.92f);
        }
    }
    mesh_ring_ = upload_mesh(v);
}

void GL33Backend::build_cloud_mesh() {
    std::vector<Vertex3D> v;
    push_box(v,  0.0f,  0.0f,  0.0f, 26.0f, 7.5f, 18.0f, 0.96f, 0.98f, 1.0f, 0.86f);
    push_box(v, -9.0f, -1.2f,  4.0f, 16.0f, 5.5f, 14.0f, 0.92f, 0.95f, 0.99f, 0.82f);
    push_box(v, 10.0f, -1.0f, -3.0f, 17.0f, 6.0f, 15.0f, 0.94f, 0.97f, 1.0f, 0.82f);
    push_box(v,  1.0f,  3.2f,  1.0f, 14.0f, 5.0f, 11.0f, 0.99f, 0.99f, 1.0f, 0.88f);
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

void GL33Backend::render(const SimSnapshot& snap,
                         f32 alpha,
                         const RenderDebugFlags& flags,
                         FrameTelemetry& telemetry) {
    if (!initialized_ || width_ <= 0 || height_ <= 0) return;

    hud_tris_.clear();
    hud_lines_.clear();

    f32 sx = 0.0f, sy = 0.0f, sz = 0.0f;
    f32 yaw = 0.0f, pitch = 0.0f, roll = 0.0f;
    f32 airspeed = 0.0f, throttle = 0.0f;

    if (snap.plane_count > 0) {
        const RenderPlane& pl = snap.planes[0];
        sx = lerpf(pl.prev_x, pl.x, alpha);
        sy = lerpf(pl.prev_y, pl.y, alpha);
        sz = lerpf(pl.prev_z, pl.z, alpha);
        yaw = pl.yaw;
        pitch = pl.pitch;
        roll = pl.roll;
        airspeed = pl.airspeed;
        throttle = pl.throttle;
    }

    f32 px, py, pz;
    sim_to_gl(sx, sy, sz, px, py, pz);

    f32 fwd_x = std::cos(yaw) * std::cos(pitch);
    f32 fwd_y = std::sin(pitch);
    f32 fwd_z = -std::sin(yaw) * std::cos(pitch);

    // Spring-damped chase camera for fluid Three.js-like motion
    f32 cam_dist = 22.0f + (airspeed * 0.07f);
    f32 desired_cam_x = px - fwd_x * cam_dist;
    f32 desired_cam_y = std::max(2.5f, py - fwd_y * cam_dist + 5.2f);
    f32 desired_cam_z = pz - fwd_z * cam_dist;

    if (!cam_init_) {
        smooth_cam_x_ = desired_cam_x;
        smooth_cam_y_ = desired_cam_y;
        smooth_cam_z_ = desired_cam_z;
        smooth_roll_  = roll * 0.35f;
        cam_init_ = true;
    } else {
        smooth_cam_x_ = lerpf(smooth_cam_x_, desired_cam_x, 0.22f);
        smooth_cam_y_ = lerpf(smooth_cam_y_, desired_cam_y, 0.22f);
        smooth_cam_z_ = lerpf(smooth_cam_z_, desired_cam_z, 0.22f);
        smooth_roll_  = lerpf(smooth_roll_, roll * 0.35f, 0.14f);
    }

    f32 target_x = px + fwd_x * 20.0f;
    f32 target_y = py + fwd_y * 20.0f + 1.0f;
    f32 target_z = pz + fwd_z * 20.0f;

    f32 right_x = std::sin(yaw);
    f32 right_z = std::cos(yaw);
    f32 up_x = right_x * std::sin(smooth_roll_);
    f32 up_y = std::cos(smooth_roll_);
    f32 up_z = right_z * std::sin(smooth_roll_);

    // Dynamic FOV widens slightly with airspeed for strong sense of speed
    f32 fov_deg = clampf(56.0f + airspeed * 0.22f, 56.0f, 72.0f);
    Mat4 proj = Mat4::perspective(fov_deg * (PI_F / 180.0f),
                                  static_cast<f32>(width_) / static_cast<f32>(height_),
                                  1.0f, 4500.0f);
    Mat4 view = Mat4::look_at(smooth_cam_x_, smooth_cam_y_, smooth_cam_z_,
                              target_x, target_y, target_z, up_x, up_y, up_z);
    Mat4 vp = Mat4::mul(proj, view);

    glClearColor(0.76f, 0.86f, 0.96f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    gl_.UseProgram(prog_3d_);
    gl_.UniformMatrix4fv(loc_vp_, 1, GL_FALSE, vp.m);
    gl_.Uniform3f(loc_cam_pos_, smooth_cam_x_, smooth_cam_y_, smooth_cam_z_);
    gl_.Uniform3f(loc_sun_dir_, 0.58f, 0.62f, -0.52f);
    gl_.Uniform3f(loc_fog_color_, 0.76f, 0.86f, 0.96f);
    gl_.Uniform1f(loc_time_, static_cast<f32>(snap.tick) * 0.0166667f);

    // 1. Render Sky Dome centered on camera (unlit atmospheric gradient + sun)
    glDisable(GL_DEPTH_TEST);
    Mat4 sky_model = Mat4::translate(smooth_cam_x_, smooth_cam_y_, smooth_cam_z_);
    draw_mesh(mesh_sky_, sky_model.m, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f);
    glEnable(GL_DEPTH_TEST);

    // 2. Render World Terrain, Runway, Tower & Trees
    Mat4 id = Mat4::identity();
    draw_mesh(mesh_world_, id.m, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f);

    // 3. Render Dynamic Ground Shadow beneath Player Aircraft
    if (snap.plane_count > 0) {
        f32 ground_h = std::max(0.0f, island_height(sx, sy));
        f32 alt_above = std::max(0.0f, sz - ground_h);
        f32 sh_scale = clampf(1.0f / (1.0f + alt_above * 0.015f), 0.25f, 1.0f);
        f32 sh_alpha = clampf(0.55f / (1.0f + alt_above * 0.012f), 0.08f, 0.55f);

        Mat4 sh_model = Mat4::mul(
            Mat4::translate(px, ground_h + 0.35f, pz),
            Mat4::mul(Mat4::rotate_y(yaw), Mat4::scale(sh_scale, 1.0f, sh_scale)));
        draw_mesh(mesh_shadow_, sh_model.m, 1.0f, 1.0f, 1.0f, sh_alpha, 1.0f);
    }

    // 4. Render Player & AI Aircraft
    for (u32 i = 0; i < snap.plane_count; ++i) {
        const RenderPlane& pl = snap.planes[i];
        f32 asx = lerpf(pl.prev_x, pl.x, alpha);
        f32 asy = lerpf(pl.prev_y, pl.y, alpha);
        f32 asz = lerpf(pl.prev_z, pl.z, alpha);
        f32 apx, apy, apz;
        sim_to_gl(asx, asy, asz + 1.05f, apx, apy, apz);

        Mat4 m_t = Mat4::translate(apx, apy, apz);
        Mat4 m_y = Mat4::rotate_y(pl.yaw);
        Mat4 m_p = Mat4::rotate_z(pl.pitch);
        Mat4 m_r = Mat4::rotate_x(-pl.roll);
        Mat4 model = Mat4::mul(m_t, Mat4::mul(m_y, Mat4::mul(m_p, m_r)));

        if (pl.is_player) {
            if (pl.stalled) draw_mesh(mesh_aircraft_, model.m, 1.0f, 0.42f, 0.42f, 1.0f, 0.0f);
            else            draw_mesh(mesh_aircraft_, model.m, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f);
        } else {
            draw_mesh(mesh_aircraft_, model.m, 1.0f, 0.68f, 0.35f, 1.0f, 0.0f);
        }
    }

    // 5. Render 3D Checkpoint Rings
    for (u32 i = 0; i < snap.ring_count; ++i) {
        const RenderRing& ring = snap.rings[i];
        f32 rgx, rgy, rgz;
        sim_to_gl(ring.x, ring.y, ring.z, rgx, rgy, rgz);

        f32 tangent_yaw = std::atan2(ring.y, ring.x) + PI_F * 0.5f;
        Mat4 model = Mat4::mul(
            Mat4::translate(rgx, rgy, rgz),
            Mat4::mul(Mat4::rotate_y(tangent_yaw),
                      Mat4::scale(ring.radius, ring.radius, ring.radius)));

        if (ring.is_next)      draw_mesh(mesh_ring_, model.m, 1.0f, 0.85f, 0.15f, 0.95f, 0.0f);
        else if (ring.passed)  draw_mesh(mesh_ring_, model.m, 0.25f, 0.92f, 0.45f, 0.75f, 0.0f);
        else                   draw_mesh(mesh_ring_, model.m, 0.28f, 0.78f, 1.0f, 0.75f, 0.0f);
    }

    // 6. Render Volumetric 3D Clouds
    for (u32 i = 0; i < snap.cloud_count; ++i) {
        const RenderCloud& cl = snap.clouds[i];
        f32 csx = lerpf(cl.prev_x, cl.x, alpha);
        f32 csy = lerpf(cl.prev_y, cl.y, alpha);
        f32 cgx, cgy, cgz;
        sim_to_gl(csx, csy, cl.z, cgx, cgy, cgz);

        f32 sc = cl.scale * 0.085f;
        Mat4 model = Mat4::mul(Mat4::translate(cgx, cgy, cgz), Mat4::scale(sc, sc, sc));
        draw_mesh(mesh_cloud_, model.m, 1.0f, 1.0f, 1.0f, 0.86f, 0.0f);
    }

    // 7. Crisp Vector Glass-Cockpit HUD
    glDisable(GL_DEPTH_TEST);

    f32 hcx = width_ * 0.5f;
    f32 hcy = height_ * 0.5f;
    hud_line(hcx - 26.0f, hcy, hcx - 9.0f, hcy, 2.0f, 0.35f, 0.98f, 0.65f, 0.85f);
    hud_line(hcx + 9.0f, hcy, hcx + 26.0f, hcy, 2.0f, 0.35f, 0.98f, 0.65f, 0.85f);
    hud_line(hcx, hcy - 14.0f, hcx, hcy - 5.0f, 2.0f, 0.35f, 0.98f, 0.65f, 0.85f);

    hud_rect(12.0f, 12.0f, 430.0f, 124.0f, 0.04f, 0.07f, 0.12f, 0.76f);
    hud_rect_outline(12.0f, 12.0f, 430.0f, 124.0f, 0.25f, 0.58f, 0.88f, 0.90f);

    if (snap.plane_count > 0) {
        const RenderPlane& pl = snap.planes[0];
        i32 hdg = static_cast<i32>((pl.yaw * 180.0f / PI_F) + 360.0f) % 360;
        char l1[64], l2[64], l3[64];
        std::snprintf(l1, sizeof(l1), "SPD:%3.0f KT  ALT:%4.0f M  HDG:%03d", pl.airspeed * 1.94f, pl.z, hdg);
        std::snprintf(l2, sizeof(l2), "THR:%3.0f%%   FLP:%s   SCORE:%u", throttle * 100.0f, pl.flaps > 0.5f ? "15" : "00", snap.score);
        std::snprintf(l3, sizeof(l3), "%s", pl.stalled ? "!! STALL WARNING - LOWER NOSE !!" : snap.status_msg);

        hud_text(22.0f, 22.0f, l1, 0.45f, 0.96f, 0.70f, 1.6f);
        hud_text(22.0f, 42.0f, l2, 0.88f, 0.93f, 0.99f, 1.6f);
        hud_text(22.0f, 64.0f, l3, pl.stalled ? 1.0f : 1.0f, pl.stalled ? 0.32f : 0.85f, pl.stalled ? 0.32f : 0.35f, 1.5f);
        hud_text(22.0f, 86.0f, "[W/S] THR  [ARROWS] PITCH/ROLL  [F] FLAPS", 0.60f, 0.72f, 0.85f, 1.4f);
        hud_text(22.0f, 104.0f, "[R] RESET  [F2] WIREFRAME  [ESC] EXIT", 0.60f, 0.72f, 0.85f, 1.4f);
    }

    f32 rx0 = static_cast<f32>(width_) - 340.0f;
    if (rx0 > 445.0f) {
        hud_rect(rx0, 12.0f, static_cast<f32>(width_) - 12.0f, 82.0f, 0.04f, 0.07f, 0.12f, 0.76f);
        hud_rect_outline(rx0, 12.0f, static_cast<f32>(width_) - 12.0f, 82.0f, 0.25f, 0.58f, 0.88f, 0.90f);
        char p1[64], p2[64], p3[64];
        std::snprintf(p1, sizeof(p1), "OPENGL 3.3 GPU | FPS:%5.1f", telemetry.avg_fps());
        std::snprintf(p2, sizeof(p2), "SIM:60HZ (%.2fMS)  GPU:%.2fMS", telemetry.last_sim_ms, telemetry.last_render_ms);
        std::snprintf(p3, sizeof(p3), "RES:%DX%D  SMOOTH SHADING", width_, height_);
        hud_text(rx0 + 10.0f, 22.0f, p1, 0.42f, 0.90f, 1.0f, 1.5f);
        hud_text(rx0 + 10.0f, 42.0f, p2, 1.0f, 0.78f, 0.38f, 1.5f);
        hud_text(rx0 + 10.0f, 62.0f, p3, 0.72f, 0.82f, 0.92f, 1.5f);
    }

    f32 rad_r = 58.0f;
    f32 rcx = static_cast<f32>(width_) - rad_r - 18.0f;
    f32 rcy = static_cast<f32>(height_) - rad_r - 18.0f;
    if (rcx > 140.0f && rcy > 160.0f) {
        hud_circle(rcx, rcy, rad_r, 0.04f, 0.08f, 0.13f, 0.78f);
        f32 rscale = rad_r / 850.0f;
        hud_line(rcx - 230.0f * rscale, rcy, rcx + 230.0f * rscale, rcy, 2.0f, 0.65f, 0.70f, 0.76f, 0.9f);

        for (u32 i = 0; i < snap.ring_count; ++i) {
            f32 bx = rcx + snap.rings[i].x * rscale;
            f32 by = rcy + snap.rings[i].y * rscale;
            if (snap.rings[i].is_next) hud_circle(bx, by, 3.5f, 1.0f, 0.86f, 0.18f, 1.0f);
            else hud_circle(bx, by, 2.2f, 0.28f, 0.76f, 1.0f, 0.9f);
        }

        f32 pbx = rcx + sx * rscale;
        f32 pby = rcy + sy * rscale;
        hud_circle(pbx, pby, 3.5f, 0.35f, 1.0f, 0.50f, 1.0f);
        hud_line(pbx, pby, pbx + std::cos(yaw) * 12.0f, pby + std::sin(yaw) * 12.0f, 2.0f, 0.35f, 1.0f, 0.50f, 1.0f);
    }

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

    glPolygonMode(GL_FRONT_AND_BACK, flags.show_dirty_rects ? GL_LINE : GL_FILL);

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
    constexpr i32 SEGS = 28;
    for (i32 i = 0; i < SEGS; ++i) {
        f32 a0 = (2.0f * PI_F * i) / SEGS;
        f32 a1 = (2.0f * PI_F * (i + 1)) / SEGS;
        hud_tris_.push_back({cx, cy, r, g, b, a});
        hud_tris_.push_back({cx + std::cos(a0) * rad, cy + std::sin(a0) * rad, r, g, b, a});
        hud_tris_.push_back({cx + std::cos(a1) * rad, cy + std::sin(a1) * rad, r, g, b, a});
    }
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