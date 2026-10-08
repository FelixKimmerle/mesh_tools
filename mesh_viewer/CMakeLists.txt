project(mesh_viewer)

find_package(Vulkan REQUIRED)

include(FetchContent)

# --- Fetch SDL3 ---
# We are building a mesh viewer, so disable audio to fix PipeWire compiler 
# errors on rolling-release distros and speed up the build times.
set(SDL_AUDIO OFF CACHE BOOL "Disable SDL Audio subsystem" FORCE)
set(SDL_PIPEWIRE OFF CACHE BOOL "Disable PipeWire" FORCE)

FetchContent_Declare(
    SDL3
    GIT_REPOSITORY https://github.com/libsdl-org/SDL.git
    GIT_TAG release-3.2.0 # Use the latest stable 3.x tag
)
FetchContent_MakeAvailable(SDL3)

# --- Fetch ImGui ---
FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG docking
)
FetchContent_MakeAvailable(imgui)

# --- Build ImGui with SDL3 Backend ---
add_library(imgui STATIC 
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_demo.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_sdl3.cpp    # Swapped GLFW for SDL3
    ${imgui_SOURCE_DIR}/backends/imgui_impl_vulkan.cpp
)

target_include_directories(imgui PUBLIC 
    ${imgui_SOURCE_DIR} 
    ${imgui_SOURCE_DIR}/backends
)
# Link SDL3 instead of glfw
target_link_libraries(imgui PUBLIC SDL3::SDL3 Vulkan::Vulkan) 

# ==============================================================================
# Force Release-level optimizations on Third-Party Libraries
# ==============================================================================

# 1. Optimize ImGui
# Generator expressions ($<...>) ensure we use the correct flags for GCC/Clang vs MSVC
target_compile_options(imgui PRIVATE 
    $<$<OR:$<CXX_COMPILER_ID:Clang>,$<CXX_COMPILER_ID:GNU>>:-O3>
    $<$<CXX_COMPILER_ID:MSVC>:/O2>
)
# NDEBUG disables standard library asserts and ImGui's internal IM_ASSERTs
target_compile_definitions(imgui PRIVATE NDEBUG)

# 2. Optimize SDL3
# SDL3 dynamically creates "SDL3-shared" or "SDL3-static" targets depending on your OS.
# We check which one exists and force optimizations on it.
if(TARGET SDL3-shared)
    target_compile_options(SDL3-shared PRIVATE 
        $<$<OR:$<CXX_COMPILER_ID:Clang>,$<CXX_COMPILER_ID:GNU>>:-O3>
        $<$<CXX_COMPILER_ID:MSVC>:/O2>
    )
    target_compile_definitions(SDL3-shared PRIVATE NDEBUG)
endif()

if(TARGET SDL3-static)
    target_compile_options(SDL3-static PRIVATE 
        $<$<OR:$<CXX_COMPILER_ID:Clang>,$<CXX_COMPILER_ID:GNU>>:-O3>
        $<$<CXX_COMPILER_ID:MSVC>:/O2>
    )
    target_compile_definitions(SDL3-static PRIVATE NDEBUG)
endif()

# --- Viewer Executable ---
file(GLOB_RECURSE VIEWER_SOURCES CONFIGURE_DEPENDS
    "src/*.cpp"
    "src/*.h"
    "src/*.hpp"
)

add_executable(mesh_viewer ${VIEWER_SOURCES})

target_include_directories(mesh_viewer PUBLIC 
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
#    "${CMAKE_CURRENT_SOURCE_DIR}/../mesh_proc/src"
#    "${CMAKE_CURRENT_SOURCE_DIR}/../mesh_io/src/core"
)

target_link_libraries(mesh_viewer PRIVATE 
    mesh_proc 
    imgui
)