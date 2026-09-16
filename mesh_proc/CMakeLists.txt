add_library(mesh_proc STATIC src/comp_geom.cpp)
target_include_directories(mesh_proc PUBLIC include)

# Link the internal meshio core and the system Eigen
target_link_libraries(mesh_proc PUBLIC mesh_io Eigen3::Eigen)
