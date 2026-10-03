# ==============================================================================
# mesh_proc: Computational Geometry & Topology
# ==============================================================================
project(mesh_proc)

file(GLOB_RECURSE PROC_SOURCES CONFIGURE_DEPENDS
    "src/*.cpp"
    "src/*.h"
    "src/*.hpp"
)

# CMake requires at least one source file to compile a library.
# If your src/ folder is empty for now, create a dummy file (e.g., src/dummy.cpp)
# so CMake doesn't throw an error when configuring.
add_library(mesh_proc STATIC ${PROC_SOURCES})

target_include_directories(mesh_proc PUBLIC 
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

# PUBLIC linking: Anything that links to mesh_proc will automatically 
# get the mesh_io_core dependency and its include directories.
target_link_libraries(mesh_proc PUBLIC mesh_io_core)

# (Optional) Since this is a numerics library, you will likely need Eigen here:
# find_package(Eigen3 REQUIRED)
# target_link_libraries(mesh_proc PUBLIC Eigen3::Eigen)