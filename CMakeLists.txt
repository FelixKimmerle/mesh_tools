cmake_minimum_required(VERSION 3.20)
project(mesh_tools)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(MSVC)
    # Strip /RTC1 so we can force /O2 on third-party dependencies in Debug mode
    string(REPLACE "/RTC1" "" CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG}")
    string(REPLACE "/RTC1" "" CMAKE_C_FLAGS_DEBUG "${CMAKE_C_FLAGS_DEBUG}")
endif()

# ==============================================================================
# Global Compiler Settings
# ==============================================================================
# Ensure clangd gets the paths it needs for autocomplete
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Enforce C++23 globally
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF) # Standard practice: disable compiler-specific extensions (e.g., gnu++23)

add_compile_definitions(_USE_MATH_DEFINES)

add_compile_definitions(PROJECT_ROOT_DIR="${CMAKE_SOURCE_DIR}")
# ==============================================================================
# Monorepo Sub-Projects
# ==============================================================================
# Order matters here if you aren't using FetchContent for internal deps. 
# They must be added in dependency order: common -> io -> proc -> viewer
add_subdirectory(mesh_common)
add_subdirectory(mesh_io)
add_subdirectory(mesh_proc)
add_subdirectory(mesh_viewer)
