# ==============================================================================
# mesh_proc: Computational Geometry & Topology
# ==============================================================================
project(mesh_proc)



file(GLOB_RECURSE PROC_CORE_SOURCES CONFIGURE_DEPENDS
    "src/*.cpp"
    "src/*.h"
    "src/*.hpp"
)

add_library(mesh_proc STATIC ${PROC_CORE_SOURCES})

target_include_directories(mesh_proc PUBLIC 
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/../mesh_io/src/core"
)

target_link_libraries(mesh_proc PUBLIC mesh_io_core)


file(GLOB_RECURSE TEST_SOURCES CONFIGURE_DEPENDS
    "src/test/*.cpp"
    "src/test/*.h" 
    "src/test/*.hpp"
)

add_executable(mesh_proc_test ${TEST_SOURCES})
target_link_libraries(mesh_proc_test PRIVATE mesh_proc)

# (Optional) Since this is a numerics library, you will likely need Eigen here:
# find_package(Eigen3 REQUIRED)
# target_link_libraries(mesh_proc PUBLIC Eigen3::Eigen)