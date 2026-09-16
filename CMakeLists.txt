cmake_minimum_required(VERSION 3.20)
project(mesh_tools)

# Ensure clangd gets the paths it needs
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Nanobind strictly requires C++17
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ==============================================================================
# System Packages (Installed via pacman / SDKs)
# ==============================================================================
find_package(Python 3.8 COMPONENTS Interpreter Development.Module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Vulkan REQUIRED)
find_package(glfw3 REQUIRED)
find_package(ZLIB REQUIRED)

# ==============================================================================
# FetchContent: Nanobind
# ==============================================================================
include(FetchContent)
FetchContent_Declare(
    nanobind
    GIT_REPOSITORY https://github.com/wjakob/nanobind.git
    GIT_TAG v2.2.0
)
FetchContent_MakeAvailable(nanobind)

# ==============================================================================
# FetchContent: Dear ImGui (Docking Branch)
# ==============================================================================
FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG docking
)
FetchContent_MakeAvailable(imgui)

# ImGui doesn't provide a CMake target, so we define it manually for the monorepo
add_library(imgui STATIC 
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    # Vulkan and GLFW backends
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_vulkan.cpp
)
target_include_directories(imgui PUBLIC 
    ${imgui_SOURCE_DIR} 
    ${imgui_SOURCE_DIR}/backends
)
target_link_libraries(imgui PUBLIC glfw Vulkan::Vulkan)

# ==============================================================================
# Include Sub-Projects
# ==============================================================================
add_subdirectory(mesh_io)
# add_subdirectory(mesh_proc)
# add_subdirectory(mesh_viewer)
