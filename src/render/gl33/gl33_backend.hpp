#pragma once

#include "../render_backend.hpp"
#include "gl_mini_loader.hpp"
#include <vector>

struct Vertex3D {
    f32 px, py, pz;
    f32 nx, ny, nz;
    f32 r, g, b, a;
};

struct Vertex2D {
    f32 x, y;
    f32 r, g, b, a;
};

struct MeshGL {
    GLuint vao = 0;
    GLuint vbo = 0;
    GLsizei vertex_count = 0;
};

class GL33Backend : public IRenderBackend {
public:
    ~GL33Backend() override;

    bool init(i32 width, i32 height) override;
    void resize(i32 width, i32 height) override;
    void render(const SimSnapshot& snap,
                f32 alpha,
                const RenderDebugFlags& flags,
                FrameTelemetry& telemetry) override;

    const u32* framebuffer_argb() const override { return nullptr; }
    i32 width() const override { return width_; }
    i32 height() const override { return height_; }

private:
    MeshGL upload_mesh(const std::vector<Vertex3D>& verts);
    void destroy_mesh(MeshGL& m);
    bool init_shadow_map();

    void build_sky_dome();
    void build_world_mesh();
    void build_aircraft_mesh();
    void build_prop_disc_mesh();
    void build_wing_trail_mesh();
    void build_shadow_mesh();
    void build_ring_mesh();
    void build_cloud_mesh();
    void build_arch_mesh();
    void build_pylon_mesh();
    void build_knife_gate_mesh();

    void draw_mesh(const MeshGL& m, const f32* model_mat4,
                   f32 tint_r = 1.0f, f32 tint_g = 1.0f, f32 tint_b = 1.0f,
                   f32 alpha = 1.0f, f32 unlit = 0.0f);

    void draw_shadow_caster(const MeshGL& m, const f32* model_mat4);

    void hud_rect(f32 x0, f32 y0, f32 x1, f32 y1, f32 r, f32 g, f32 b, f32 a);
    void hud_rect_outline(f32 x0, f32 y0, f32 x1, f32 y1, f32 r, f32 g, f32 b, f32 a);
    void hud_line(f32 x0, f32 y0, f32 x1, f32 y1, f32 thickness, f32 r, f32 g, f32 b, f32 a);
    void hud_circle(f32 cx, f32 cy, f32 rad, f32 r, f32 g, f32 b, f32 a);
    void hud_tri(f32 x0, f32 y0, f32 x1, f32 y1, f32 x2, f32 y2, f32 r, f32 g, f32 b, f32 a);
    void hud_text(f32 x, f32 y, const char* str, f32 r, f32 g, f32 b, f32 scale = 1.6f);

    GL33Procs gl_;
    i32 width_ = 0;
    i32 height_ = 0;
    bool initialized_ = false;

    // Smoothed camera state for fluid chase feel
    bool cam_init_ = false;
    f32 smooth_cam_x_ = 0.0f;
    f32 smooth_cam_y_ = 0.0f;
    f32 smooth_cam_z_ = 0.0f;
    f32 smooth_roll_  = 0.0f;
    f32 smooth_cam_ground_ = 0.0f;

    // Directional Shadow Map resources (1024x1024 PCF)
    static constexpr i32 SHADOW_RES = 1024;
    bool shadows_enabled_ = false;
    GLuint shadow_fbo_ = 0;
    GLuint shadow_tex_ = 0;
    GLuint prog_shadow_ = 0;
    GLint loc_shadow_light_vp_ = -1;
    GLint loc_shadow_model_ = -1;

    // Main 3D Shader
    GLuint prog_3d_ = 0;
    GLint loc_vp_ = -1;
    GLint loc_light_vp_ = -1;
    GLint loc_model_ = -1;
    GLint loc_cam_pos_ = -1;
    GLint loc_sun_dir_ = -1;
    GLint loc_fog_color_ = -1;
    GLint loc_tint_ = -1;
    GLint loc_time_ = -1;
    GLint loc_unlit_ = -1;
    GLint loc_shadow_map_ = -1;
    GLint loc_shadows_on_ = -1;

    // 2D HUD Shader
    GLuint prog_2d_ = 0;
    GLint loc_2d_screen_ = -1;
    GLuint hud_vao_ = 0;
    GLuint hud_vbo_ = 0;

    MeshGL mesh_sky_;
    MeshGL mesh_world_;
    MeshGL mesh_aircraft_;
    MeshGL mesh_prop_disc_;
    MeshGL mesh_wing_trail_;
    MeshGL mesh_shadow_;
    MeshGL mesh_ring_;
    MeshGL mesh_cloud_;
    MeshGL mesh_arch_;
    MeshGL mesh_pylon_;
    MeshGL mesh_knife_gate_;

    std::vector<Vertex2D> hud_tris_;
    std::vector<Vertex2D> hud_lines_;
};