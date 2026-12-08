project(mesh_io)

find_package(Python 3.8 COMPONENTS Interpreter Development.Module REQUIRED)

include(FetchContent)

FetchContent_Declare(
    ZLIB
    GIT_REPOSITORY https://github.com/madler/zlib.git
    GIT_TAG        v1.3.1
)
FetchContent_MakeAvailable(ZLIB)

# Sandia SEACAS Exodus II C library (built on top of system NetCDF)
set(Seacas_ENABLE_SEACASExodus ON CACHE BOOL "" FORCE)
set(Seacas_ENABLE_SEACASExodus_for OFF CACHE BOOL "" FORCE)
set(Seacas_ENABLE_SEACASExoIIv2for32 OFF CACHE BOOL "" FORCE)
set(Seacas_ENABLE_Fortran OFF CACHE BOOL "" FORCE)
set(Seacas_SKIP_FORTRANCINTERFACE_VERIFY_TEST ON CACHE BOOL "" FORCE)
set(Seacas_ENABLE_TESTS OFF CACHE BOOL "" FORCE)
set(SEACASExodus_ENABLE_SHARED OFF CACHE BOOL "" FORCE)
set(TPL_ENABLE_Netcdf ON CACHE BOOL "" FORCE)
set(TPL_ENABLE_MPI OFF CACHE BOOL "" FORCE)
set(TPL_ENABLE_X11 OFF CACHE BOOL "" FORCE)
set(TPL_ENABLE_Matio OFF CACHE BOOL "" FORCE)
set(TPL_ENABLE_CGNS OFF CACHE BOOL "" FORCE)
set(TPL_ENABLE_HDF5 OFF CACHE BOOL "" FORCE)
set(TPL_ENABLE_Pnetcdf OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    seacas
    GIT_REPOSITORY https://github.com/sandialabs/seacas.git
    GIT_TAG        v2026-08-11
)
FetchContent_MakeAvailable(seacas)

FetchContent_Declare(
    nanobind
    GIT_REPOSITORY https://github.com/wjakob/nanobind.git
    GIT_TAG v2.5.0
)
FetchContent_MakeAvailable(nanobind)

# ==============================================================================
# 1. The C++ Core Library
# ==============================================================================
file(GLOB_RECURSE CORE_SOURCES CONFIGURE_DEPENDS
    "src/core/*.cpp"
    "src/core/*.h"
    "src/core/*.hpp"
)

add_library(mesh_io_core STATIC ${CORE_SOURCES})
target_link_libraries(mesh_io_core PRIVATE zlibstatic SEACASExodus::all_libs)
target_link_libraries(mesh_io_core PUBLIC mesh_common) # logging
set_target_properties(mesh_io_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(mesh_io_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/src/core"
)

# ==============================================================================
# 2. The Python Extension Module
# ==============================================================================
file(GLOB_RECURSE PYTHON_SOURCES CONFIGURE_DEPENDS
    "src/python/*.cpp"
    "src/python/*.h"
    "src/python/*.hpp"
)

nanobind_add_module(mesh_io ${PYTHON_SOURCES})
target_link_libraries(mesh_io PRIVATE mesh_io_core)
if(UNIX AND NOT APPLE)
    # Keep statically linked zlib / exodus symbols hidden from the Python process
    # so they cannot collide with system zlib-ng or VTK's libvtkexodusII.
    target_link_options(mesh_io PRIVATE "-Wl,--exclude-libs,ALL")
endif()

# ==============================================================================
# 3. The Test Executable
# ==============================================================================
file(GLOB_RECURSE TEST_SOURCES CONFIGURE_DEPENDS
    "src/test/*.cpp"
    "src/test/*.h"
    "src/test/*.hpp"
)

add_executable(mesh_io_test ${TEST_SOURCES})

target_link_libraries(mesh_io_test PRIVATE mesh_io_core)
