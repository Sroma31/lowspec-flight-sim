#!/usr/bin/env bash
set -euo pipefail
echo "Building Portable 3D Flight Simulator (OpenGL 3.3 + CPU Fallback)..."
g++ -O3 -std=c++17 -Isrc \
    src/main.cpp \
    src/sim/physics_step.cpp \
    src/sim/subsystems_slow.cpp \
    src/render/software/sw_backend.cpp \
    src/render/gl33/gl33_backend.cpp \
    src/platform/win32_presenter.cpp \
    src/platform/x11_presenter.cpp \
    -o lowspec_sim -lGL -lX11 -lm

echo "Done! Run ./lowspec_sim (or ./lowspec_sim --backend=sw for CPU mode)"