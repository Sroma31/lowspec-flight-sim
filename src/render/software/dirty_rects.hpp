#pragma once

#include "../../core/types.hpp"

struct RectI {
    i32 x0, y0, x1, y1;
};

// Fixed-capacity dirty rectangle tracker (zero per-frame heap allocations)
class DirtyRectTracker {
public:
    static constexpr u32 MAX_RECTS = 96;

    void reset(i32 screen_w, i32 screen_h) {
        screen_w_ = screen_w;
        screen_h_ = screen_h;
        count_ = 0;
        full_screen_ = false;
    }

    void mark_full_screen() {
        full_screen_ = true;
        count_ = 1;
        rects_[0] = {0, 0, screen_w_, screen_h_};
    }

    void mark_dirty(i32 x0, i32 y0, i32 x1, i32 y1) {
        if (full_screen_ || screen_w_ <= 0 || screen_h_ <= 0) return;

        x0 = std::max(0, x0);
        y0 = std::max(0, y0);
        x1 = std::min(screen_w_, x1);
        y1 = std::min(screen_h_, y1);
        if (x0 >= x1 || y0 >= y1) return;

        // Merge with existing overlapping or adjacent rectangles (4px pad)
        for (u32 i = 0; i < count_; ++i) {
            RectI& r = rects_[i];
            if (x0 <= r.x1 + 4 && x1 >= r.x0 - 4 &&
                y0 <= r.y1 + 4 && y1 >= r.y0 - 4) {
                r.x0 = std::min(r.x0, x0);
                r.y0 = std::min(r.y0, y0);
                r.x1 = std::max(r.x1, x1);
                r.y1 = std::max(r.y1, y1);
                return;
            }
        }

        if (count_ < MAX_RECTS) {
            rects_[count_++] = {x0, y0, x1, y1};
        } else {
            mark_full_screen();
        }
    }

    u32 count() const { return count_; }
    const RectI* rects() const { return rects_; }
    bool is_full_screen() const { return full_screen_; }

    f32 coverage_percent() const {
        if (screen_w_ <= 0 || screen_h_ <= 0) return 0.0f;
        if (full_screen_) return 100.0f;
        i64 dirty_px = 0;
        for (u32 i = 0; i < count_; ++i) {
            dirty_px += static_cast<i64>(rects_[i].x1 - rects_[i].x0) *
                        static_cast<i64>(rects_[i].y1 - rects_[i].y0);
        }
        i64 total_px = static_cast<i64>(screen_w_) * static_cast<i64>(screen_h_);
        return clampf((static_cast<f32>(dirty_px) / static_cast<f32>(total_px)) * 100.0f, 0.0f, 100.0f);
    }

private:
    i32 screen_w_ = 0;
    i32 screen_h_ = 0;
    u32 count_ = 0;
    bool full_screen_ = false;
    RectI rects_[MAX_RECTS] = {};
};