#pragma once

#include "../core/fixed_clock.hpp"
#include "../core/frame_telemetry.hpp"
#include "../render/render_backend.hpp"
#include "../sim/sim_world.hpp"
#include <chrono>

class AppHost {
public:
    void init(IRenderBackend* backend, i32 width, i32 height) {
        // The backend must already be initialized by the caller (it may need a GL context
        // and may fall back to another backend); only sync its size here.
        backend_ = backend;
        world_.init();
        if (backend_) {
            backend_->resize(width, height);
        }
    }

    void resize(i32 width, i32 height) {
        if (backend_) backend_->resize(width, height);
    }

    void tick_frame(f64 frame_dt_sec) {
        using clock = std::chrono::steady_clock;

        auto t0 = clock::now();
        world_.set_frame_dt(static_cast<f32>(frame_dt_sec));
        world_.set_inputs(pending_inputs_);
        sim_clock_.feed(frame_dt_sec);
        while (sim_clock_.step_ready()) {
            world_.step(sim_clock_.fixed_dt_f32());
        }
        auto t1 = clock::now();

        if (backend_) {
            backend_->render(world_.latest_snapshot(),
                             sim_clock_.alpha(),
                             debug_flags_,
                             telemetry_);
        }
        auto t2 = clock::now();

        f64 sim_ms    = std::chrono::duration<f64, std::milli>(t1 - t0).count();
        f64 render_ms = std::chrono::duration<f64, std::milli>(t2 - t1).count();
        telemetry_.record_frame(frame_dt_sec * 1000.0, sim_ms, render_ms, sim_clock_.remainder_sec());
    }

    ControlInputs& mutable_inputs() { return pending_inputs_; }
    RenderDebugFlags& mutable_debug_flags() { return debug_flags_; }
    const FrameTelemetry& telemetry() const { return telemetry_; }
    SimWorld& world() { return world_; }

private:
    FixedClock sim_clock_{60.0};
    SimWorld world_;
    IRenderBackend* backend_ = nullptr;
    ControlInputs pending_inputs_;
    RenderDebugFlags debug_flags_;
    FrameTelemetry telemetry_;
};