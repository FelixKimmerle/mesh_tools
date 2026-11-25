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

FetchContent_Declare(
    imguifiledialog
    GIT_REPOSITORY https://github.com/aiekick/ImGuiFileDialog.git
    GIT_TAG v0.6.8 # Recommended to use a specific stable tag
    # Only fetch the sources: ImGuiFileDialog.cpp is compiled into our imgui target below.
    # Its own CMakeLists.txt would add a second target that lacks the ImGui include path
    # ("'imgui.h' file not found" with GCC / Clang).
    SOURCE_SUBDIR do-not-add-subdirectory
)

FetchContent_MakeAvailable(imguifiledialog)

# --- Fetch ImPlot (plots of field data) ---
FetchContent_Declare(
    implot
    GIT_REPOSITORY https://github.com/epezent/implot.git
    GIT_TAG master
    SOURCE_SUBDIR do-not-add-subdirectory # sources are compiled into our imgui target below
)
FetchContent_MakeAvailable(implot)

# --- Build ImGui with SDL3 Backend ---
add_library(imgui STATIC 
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_demo.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_sdl3.cpp    # Swapped GLFW for SDL3
    ${imgui_SOURCE_DIR}/backends/imgui_impl_vulkan.cpp
    ${imguifiledialog_SOURCE_DIR}/ImGuiFileDialog.cpp
    ${implot_SOURCE_DIR}/implot.cpp
    ${implot_SOURCE_DIR}/implot_items.cpp
    ${implot_SOURCE_DIR}/implot_demo.cpp
)

# ImPlot instantiates every plot function for 10 numeric types by default (implot_items.cpp
# then takes ~2 min at -O3); the viewer plots doubles only.
target_compile_definitions(imgui PUBLIC "IMPLOT_CUSTOM_NUMERIC_TYPES=(float)(double)")

target_include_directories(imgui PUBLIC 
    ${imgui_SOURCE_DIR} 
    ${imgui_SOURCE_DIR}/backends
    ${imguifiledialog_SOURCE_DIR}
    ${implot_SOURCE_DIR}
)

target_compile_definitions(imgui PUBLIC USE_STD_FILESYSTEM)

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
# Source layout (mirrors mesh_io / mesh_proc: one folder per logical unit):
#   app/       Application (main loop, wiring, logging setup)
#   platform/  Window (SDL), paths
#   vulkan/    VulkanContext, Swapchain, Buffer, Image, Shader, Pipeline, RenderTarget
#   render/    Camera, vertex formats, GpuMesh, ViewportRenderer
#   scene/     Scene, mesh loading (mesh_io) and geometry building (mesh_proc)
#   ui/        ImGui layer, theme, menu, dock layout, panels (scene, properties, settings, log, viewport)
#   shaders/   GLSL, compiled to SPIR-V below
file(GLOB_RECURSE VIEWER_SOURCES CONFIGURE_DEPENDS
    "src/*.cpp"
    "src/*.h"
    "src/*.hpp"
)

add_executable(mesh_viewer ${VIEWER_SOURCES})

# Includes are relative to src/, e.g. #include "vulkan/context.hpp"
target_include_directories(mesh_viewer PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(Threads REQUIRED) # background mesh import

target_link_libraries(mesh_viewer PRIVATE
    mesh_common # logging
    mesh_proc   # brings mesh_io_core and Eigen
    imgui
    zlibstatic  # render/png.cpp (screenshots) uses zlib directly; mesh_io_core links it only PRIVATE
    Threads::Threads
)


# ==============================================================================
# Auto-Compile Vulkan Shaders
# ==============================================================================
# Find the GLSL compiler bundled with your Vulkan SDK
find_program(GLSLC_EXE glslc REQUIRED)

# Glob all shaders in the src/ directory. 
# CONFIGURE_DEPENDS tells CMake to re-evaluate this if new files appear.
file(GLOB_RECURSE SHADER_SOURCES CONFIGURE_DEPENDS
    "src/*.vert"
    "src/*.frag"
    "src/*.comp"
)

# Files included by shaders (#include "cells.glsl"): every shader depends on them.
file(GLOB_RECURSE SHADER_INCLUDES CONFIGURE_DEPENDS "src/*.glsl")

set(SPV_FILES "")
foreach(SHADER IN LISTS SHADER_SOURCES)
    # Get just the filename (e.g., "triangle.vert")
    get_filename_component(SHADER_NAME ${SHADER} NAME)
    
    # We will output it as "triangle.vert.spv" in the build directory
    set(SPV_FILE "${CMAKE_CURRENT_BINARY_DIR}/${SHADER_NAME}.spv")
    
    add_custom_command(
        OUTPUT ${SPV_FILE}
        COMMAND ${GLSLC_EXE} ${SHADER} -o ${SPV_FILE}
        DEPENDS ${SHADER} ${SHADER_INCLUDES}
        COMMENT "Compiling Vulkan Shader: ${SHADER_NAME}"
    )
    list(APPEND SPV_FILES ${SPV_FILE})
endforeach()

# Only create the targets if shaders were actually found
if(SPV_FILES)
    # Create a custom target to execute the commands above
    add_custom_target(compile_shaders DEPENDS ${SPV_FILES})

    # Force the mesh_viewer to wait for shaders to compile before it builds
    add_dependencies(mesh_viewer compile_shaders)

    # Copy the compiled .spv files right next to the .exe so it finds them at runtime
    add_custom_command(TARGET mesh_viewer POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${SPV_FILES}
        $<TARGET_FILE_DIR:mesh_viewer>
    )
endif()