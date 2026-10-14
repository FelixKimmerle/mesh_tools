project(mesh_io)

find_package(Python 3.8 COMPONENTS Interpreter Development.Module REQUIRED)

include(FetchContent)

FetchContent_Declare(
    ZLIB
    GIT_REPOSITORY https://github.com/madler/zlib.git
    GIT_TAG        v1.3.1
)
FetchContent_MakeAvailable(ZLIB)

FetchContent_Declare(
    nanobind
    GIT_REPOSITORY https://github.com/wjakob/nanobind.git
    GIT_TAG v2.2.0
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
target_link_libraries(mesh_io_core PRIVATE zlibstatic)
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

# ==============================================================================
# 3. The Test Executable
# ==============================================================================
file(GLOB_RECURSE TEST_SOURCES CONFIGURE_DEPENDS
    "src/test/*.cpp"
    "src/test/*.h" 
    "src/test/*.hpp"
)

add_executable(mesh_io_test ${TEST_SOURCES})

# Link the test executable to your core C++ library and ZLIB
target_link_libraries(mesh_io_test PRIVATE mesh_io_core)
