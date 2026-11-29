cmake_minimum_required(VERSION 3.16)
project(lowspec_flight_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Low-spec target: the default build only assumes the x86-64 baseline (SSE2),
# so the executable also runs on old Celeron/Pentium/Atom CPUs without AVX/AVX2.
# Enable LOWSPEC_NATIVE_ARCH only for builds that will run on the build machine.
option(LOWSPEC_NATIVE_ARCH "Optimize for the build machine's CPU (non-portable binary)" OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(MSVC)
    add_compile_options(/W3)
    if(LOWSPEC_NATIVE_ARCH)
        add_compile_options(/arch:AVX2)
    endif()
else()
    add_compile_options(-Wall -Wextra)
    if(LOWSPEC_NATIVE_ARCH)
        add_compile_options(-march=native)
    endif()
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
    find_package(OpenGL REQUIRED)
    target_include_directories(lowspec_sim PRIVATE ${X11_INCLUDE_DIR})
    target_link_libraries(lowspec_sim PRIVATE ${X11_LIBRARIES} OpenGL::GL m)
endif()

# 4. Headless simulation regression tests (no window / GPU required)
enable_testing()
add_executable(sim_tests tests/sim_tests.cpp)
target_link_libraries(sim_tests PRIVATE render_sw sim_core)
add_test(NAME sim_tests COMMAND sim_tests)
