# ==============================================================================
# 1. The C++ Core Library
# ==============================================================================
file(GLOB CORE_SOURCES CONFIGURE_DEPENDS
    "src/core/*.cpp" 
    "src/core/*.h" 
    "src/core/*.hpp"
)

add_library(mesh_io_core STATIC ${CORE_SOURCES})

# Absolute path required here so downstream targets and clangd always find the headers
target_include_directories(mesh_io_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src/core")


# ==============================================================================
# 2. The Python Extension Module
# ==============================================================================
file(GLOB PYTHON_SOURCES CONFIGURE_DEPENDS
    "src/python/*.cpp"
    "src/python/*.h"
    "src/python/*.hpp"
)

nanobind_add_module(mesh_io ${PYTHON_SOURCES})
target_link_libraries(mesh_io PRIVATE mesh_io_core)
