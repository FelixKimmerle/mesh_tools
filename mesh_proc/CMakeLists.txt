# ==============================================================================
# mesh_proc: Computational Geometry & Topology
# ==============================================================================
project(mesh_proc)



# Only the core goes into the library; src/test belongs to the test executable.
file(GLOB_RECURSE PROC_CORE_SOURCES CONFIGURE_DEPENDS
    "src/core/*.cpp"
    "src/core/*.h"
    "src/core/*.hpp"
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


set(EIGEN_BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    Eigen
    URL https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz 
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(Eigen)

target_link_libraries(mesh_proc PUBLIC Eigen3::Eigen)
