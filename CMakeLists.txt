cmake_minimum_required(VERSION 3.16)
project(lowspec_flight_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(MSVC)
    add_compile_options(/O2 /W3 /arch:AVX2)
else()
    add_compile_options(-O3 -Wall -Wextra -march=native)
endif()

# 1. Pure simulation library (strictly isolated from OS/graphics headers)
add_library(sim_core STATIC
    src/sim/physics_step.cpp
    src/sim/subsystems_slow.cpp
)
target_include_directories(sim_core PUBLIC src)

# 2. Pure CPU software renderer (depends only on core + SimBuffer)
add_library(render_sw STATIC
    src/render/software/sw_backend.cpp
)
target_include_directories(render_sw PUBLIC src)
target_link_libraries(render_sw PUBLIC sim_core)

# 3. Native zero-dependency executable
add_executable(lowspec_sim
    src/main.cpp
    src/render/gl33/gl33_backend.cpp
    src/platform/win32_presenter.cpp
    src/platform/x11_presenter.cpp
)
target_link_libraries(lowspec_sim PRIVATE render_sw sim_core)

if(WIN32)
    target_link_libraries(lowspec_sim PRIVATE user32 gdi32 opengl32)
else()
    find_package(X11 REQUIRED)
    target_include_directories(lowspec_sim PRIVATE ${X11_INCLUDE_DIR})
    target_link_libraries(lowspec_sim PRIVATE ${X11_LIBRARIES})
endif()