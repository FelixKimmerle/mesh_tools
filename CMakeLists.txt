cmake_minimum_required(VERSION 3.20)
project(mesh_tools)

# ==============================================================================
# Global Compiler Settings
# ==============================================================================
# Ensure clangd gets the paths it needs for autocomplete
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Enforce C++23 globally
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF) # Standard practice: disable compiler-specific extensions (e.g., gnu++23)

# ==============================================================================
# Monorepo Sub-Projects
# ==============================================================================
# Order matters here if you aren't using FetchContent for internal deps. 
# They must be added in dependency order: io -> proc -> viewer
add_subdirectory(mesh_io)
add_subdirectory(mesh_proc)
add_subdirectory(mesh_viewer)