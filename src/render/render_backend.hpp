#pragma once

#include "../core/frame_telemetry.hpp"
#include "../core/types.hpp"
#include "../sim/sim_buffer.hpp"
#include "quality.hpp"

struct RenderDebugFlags {
    bool show_dirty_rects = false;
    bool camera_follow = true;
};

// Swappable backend interface (OpenTTD Blitter / OpenRCT2 engine pattern)
class IRenderBackend {
public:
    virtual ~IRenderBackend() = default;

    virtual bool init(i32 width, i32 height) = 0;
    virtual void resize(i32 width, i32 height) = 0;
    virtual void render(const SimSnapshot& snap,
                        f32 alpha,
                        const RenderDebugFlags& flags,
                        FrameTelemetry& telemetry) = 0;

    // Graphics quality (GPU backend). Call set_quality() before init(); cycle_quality()
    // switches preset at runtime (Auto -> Low -> Medium -> High -> Auto).
    virtual void set_quality(QualityPreset) {}
    virtual void cycle_quality() {}
    virtual QualityPreset active_quality() const { return QualityPreset::High; }
    virtual const char* device_name() const { return "CPU"; }

    virtual const u32* framebuffer_argb() const = 0;
    virtual i32 width() const = 0;
    virtual i32 height() const = 0;
};