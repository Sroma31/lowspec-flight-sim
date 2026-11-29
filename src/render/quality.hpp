#pragma once

#include "../core/types.hpp"
#include <cctype>
#include <cstring>

// Graphics quality presets for the GPU renderer. Kept free of any OpenGL
// headers so the selection logic is unit-testable.
enum class QualityPreset : u8 {
    Auto = 0, // pick from the GPU name, then step down at runtime if the GPU can't keep up
    Low,
    Medium,
    High
};

struct GraphicsSettings {
    QualityPreset preset = QualityPreset::High;
    f32 render_scale = 1.0f;  // 3D scene resolution relative to the window (HUD stays native)
    i32 msaa_samples = 4;     // 0 = off
    i32 shadow_res   = 1024;  // shadow map size, 0 = blob shadow only
    bool detail_shading = true; // procedural ground detail, shoreline foam, 3x3 PCF
};

inline GraphicsSettings settings_for_preset(QualityPreset p) {
    GraphicsSettings s;
    switch (p) {
        case QualityPreset::Low:
            s = {QualityPreset::Low, 0.5f, 0, 0, false};
            break;
        case QualityPreset::Medium:
            s = {QualityPreset::Medium, 0.75f, 2, 1024, false};
            break;
        case QualityPreset::High:
        case QualityPreset::Auto:
        default:
            s = {QualityPreset::High, 1.0f, 4, 1024, true};
            break;
    }
    return s;
}

inline const char* quality_name(QualityPreset p) {
    switch (p) {
        case QualityPreset::Low:    return "LOW";
        case QualityPreset::Medium: return "MEDIUM";
        case QualityPreset::High:   return "HIGH";
        default:                    return "AUTO";
    }
}

// Parses "low" / "medium" / "high" / "auto" (case-insensitive). Returns false on unknown input.
inline bool parse_quality(const char* s, QualityPreset& out) {
    char buf[16] = {};
    for (size_t i = 0; s[i] && i + 1 < sizeof(buf); ++i) {
        buf[i] = static_cast<char>(std::tolower(static_cast<unsigned char>(s[i])));
    }
    if (std::strcmp(buf, "low") == 0)    { out = QualityPreset::Low;    return true; }
    if (std::strcmp(buf, "medium") == 0 || std::strcmp(buf, "med") == 0) { out = QualityPreset::Medium; return true; }
    if (std::strcmp(buf, "high") == 0)   { out = QualityPreset::High;   return true; }
    if (std::strcmp(buf, "auto") == 0)   { out = QualityPreset::Auto;   return true; }
    return false;
}

namespace quality_detail {
inline bool contains_ci(const char* haystack, const char* needle) {
    if (!haystack || !needle) return false;
    size_t n = std::strlen(needle);
    for (const char* h = haystack; *h; ++h) {
        size_t i = 0;
        while (i < n && h[i] &&
               std::tolower(static_cast<unsigned char>(h[i])) ==
               std::tolower(static_cast<unsigned char>(needle[i]))) {
            ++i;
        }
        if (i == n) return true;
    }
    return false;
}
} // namespace quality_detail

// Initial preset guess from GL_VENDOR / GL_RENDERER. Deliberately conservative:
// unknown GPUs start at Medium and the runtime monitor steps down if needed.
inline QualityPreset preset_from_gpu_name(const char* vendor, const char* renderer) {
    using quality_detail::contains_ci;

    // Software rasterizers and very small embedded GPUs
    const char* low_markers[] = {
        "llvmpipe", "softpipe", "swiftshader", "software", "gdi generic", "basic render",
        "mali", "adreno", "videocore", "v3d", "powervr", "vivante", "lima", "panfrost",
        "hd graphics 2000", "hd graphics 2500", "hd graphics 3000", "hd graphics 4000",
        "bay trail", "atom", "gma", "ironlake", "sandybridge", "ivybridge"
    };
    for (const char* m : low_markers) {
        if (contains_ci(renderer, m)) return QualityPreset::Low;
    }

    // Intel: modern Iris Xe / Arc can do High, the rest are integrated -> Medium
    if (contains_ci(vendor, "intel") || contains_ci(renderer, "intel")) {
        if (contains_ci(renderer, "arc") || contains_ci(renderer, "xe graphics")) return QualityPreset::High;
        return QualityPreset::Medium;
    }

    // AMD APUs (Radeon R2..R7 / Vega / "Radeon Graphics" integrated) -> Medium
    const char* apu_markers[] = {
        "r2 graphics", "r3 graphics", "r4 graphics", "r5 graphics", "r6 graphics", "r7 graphics",
        "vega 3", "vega 6", "vega 8", "radeon graphics", "radeon(tm) graphics"
    };
    for (const char* m : apu_markers) {
        if (contains_ci(renderer, m)) return QualityPreset::Medium;
    }

    // Discrete NVIDIA / AMD
    if (contains_ci(vendor, "nvidia") || contains_ci(renderer, "geforce") ||
        contains_ci(renderer, "quadro") || contains_ci(renderer, "rtx") ||
        contains_ci(renderer, "radeon")) {
        return QualityPreset::High;
    }

    return QualityPreset::Medium;
}

// Runtime monitor used in Auto mode: if the GPU (or the frame) is consistently too
// slow for 60 FPS, step down one preset. Never steps up, to avoid oscillation.
class AutoQualityGovernor {
public:
    // Feed one frame. gpu_ms < 0 means "no GPU timer available" (frame time is used).
    // Returns true when the caller should drop one preset.
    bool feed(f64 frame_ms, f64 gpu_ms, QualityPreset current) {
        if (current == QualityPreset::Low) return false;
        if (warmup_frames_ > 0) { --warmup_frames_; return false; }

        // GPU time is vsync-independent; frame time is the fallback
        f64 cost = (gpu_ms >= 0.0) ? gpu_ms : frame_ms;
        f64 budget = (gpu_ms >= 0.0) ? 14.0 : 20.0;
        sum_ms_ += cost;
        ++samples_;
        if (samples_ < WINDOW) return false;

        f64 avg = sum_ms_ / static_cast<f64>(samples_);
        sum_ms_ = 0.0;
        samples_ = 0;
        if (avg > budget) {
            warmup_frames_ = WARMUP; // let the new settings settle before judging again
            return true;
        }
        return false;
    }

    void reset() { sum_ms_ = 0.0; samples_ = 0; warmup_frames_ = WARMUP; }

private:
    static constexpr i32 WINDOW = 90;  // ~1.5 s at 60 FPS
    static constexpr i32 WARMUP = 60;  // skip shader compiles / first-frame spikes
    f64 sum_ms_ = 0.0;
    i32 samples_ = 0;
    i32 warmup_frames_ = WARMUP;
};

inline QualityPreset lower_preset(QualityPreset p) {
    switch (p) {
        case QualityPreset::High:   return QualityPreset::Medium;
        case QualityPreset::Medium: return QualityPreset::Low;
        default:                    return QualityPreset::Low;
    }
}
