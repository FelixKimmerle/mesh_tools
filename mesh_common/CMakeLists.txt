# ==============================================================================
# mesh_common: infrastructure shared by all components (logging, ...)
# Depends on the standard library only, so mesh_io stays lean.
# ==============================================================================
project(mesh_common)

file(GLOB_RECURSE COMMON_CORE_SOURCES CONFIGURE_DEPENDS
    "src/core/*.cpp"
    "src/core/*.h"
    "src/core/*.hpp"
)

add_library(mesh_common STATIC ${COMMON_CORE_SOURCES})

# Includes are relative to src/core, e.g. #include "log/log.hpp"
target_include_directories(mesh_common PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src/core")

find_package(Threads REQUIRED)
target_link_libraries(mesh_common PUBLIC Threads::Threads)

# ==============================================================================
# Test executable
# ==============================================================================
file(GLOB_RECURSE COMMON_TEST_SOURCES CONFIGURE_DEPENDS
    "src/test/*.cpp"
    "src/test/*.h"
    "src/test/*.hpp"
)

add_executable(mesh_common_test ${COMMON_TEST_SOURCES})
target_link_libraries(mesh_common_test PRIVATE mesh_common)
