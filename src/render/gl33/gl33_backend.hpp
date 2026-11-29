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

    void set_quality(QualityPreset preset) override;
    void cycle_quality() override;
    QualityPreset active_quality() const override { return settings_.preset; }
    const char* device_name() const override { return device_name_; }
    const GraphicsSettings& settings() const { return settings_; }
    QualityPreset requested_quality() const { return requested_quality_; }
    // Disable runtime auto step-down (used by --benchmark so results stay comparable)
    void set_auto_adjust(bool enabled) { auto_adjust_ = enabled; }

    const u32* framebuffer_argb() const override { return nullptr; }
    i32 width() const override { return width_; }
    i32 height() const override { return height_; }

private:
    MeshGL upload_mesh(const std::vector<Vertex3D>& verts);
    void destroy_mesh(MeshGL& m);
    bool init_shadow_map(i32 res);
    void destroy_shadow_map();
    void apply_settings(const GraphicsSettings& s);
    bool create_scene_targets();
    void destroy_scene_targets();
    void bind_program_3d(bool detail);

    // GPU timer queries (ring of in-flight frames, read back without stalling)
    enum GpuPass { PASS_SHADOW = 0, PASS_SCENE, PASS_POST, PASS_HUD, PASS_COUNT };
    void begin_gpu_pass(GpuPass pass);
    void end_gpu_pass();
    void collect_gpu_timings(FrameTelemetry& telemetry);

    void build_sky_dome();
    void build_world_mesh();
    void build_aircraft_mesh();
    void build_prop_disc_mesh();
    void build_wing_trail_mesh();
    void build_shadow_mesh();
    void build_cloud_mesh();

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

    // Quality settings (render scale, MSAA, shadows, shader detail)
    QualityPreset requested_quality_ = QualityPreset::Auto;
    GraphicsSettings settings_ = settings_for_preset(QualityPreset::High);
    AutoQualityGovernor governor_;
    char device_name_[96] = "OpenGL";
    char vendor_name_[64] = "";
    bool auto_adjust_ = true; // Auto mode may step down at runtime

    // Offscreen scene target: 3D is rendered at render_scale (optionally MSAA),
    // resolved and upscaled to the window; the HUD is then drawn at native resolution.
    bool use_scene_target_ = false;
    i32 scene_w_ = 0;
    i32 scene_h_ = 0;
    GLuint scene_fbo_ = 0;
    GLuint scene_color_rb_ = 0;
    GLuint scene_depth_rb_ = 0;
    GLuint resolve_fbo_ = 0;      // only used with MSAA
    GLuint resolve_color_rb_ = 0;

    // GPU timers
    static constexpr i32 QUERY_FRAMES = 4;
    bool timers_supported_ = false;
    GLuint gpu_queries_[QUERY_FRAMES][PASS_COUNT] = {};
    bool gpu_query_issued_[QUERY_FRAMES][PASS_COUNT] = {};
    i32 query_frame_ = 0;
    bool query_active_ = false;
    f64 gpu_pass_ms_[PASS_COUNT] = {-1.0, -1.0, -1.0, -1.0};

    // Directional Shadow Map resources (PCF)
    i32 shadow_res_ = 0;
    bool shadows_enabled_ = false;
    GLuint shadow_fbo_ = 0;
    GLuint shadow_tex_ = 0;
    GLuint prog_shadow_ = 0;
    GLint loc_shadow_light_vp_ = -1;
    GLint loc_shadow_model_ = -1;

    // Main 3D Shader (two variants: full detail / low-spec), prog_3d_ is the active one
    GLuint prog_3d_hi_ = 0;
    GLuint prog_3d_lo_ = 0;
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
    MeshGL mesh_cloud_;

    std::vector<Vertex2D> hud_tris_;
    std::vector<Vertex2D> hud_lines_;
};