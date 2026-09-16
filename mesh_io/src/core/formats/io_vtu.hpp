#pragma once
#include "mesh_io.hpp"

namespace mesh_tools::io::vtu
{

// Declare the read and write functions
template <typename T_INDEX, typename T_COORDS, typename T_DATA = double>
Mesh<T_INDEX, T_COORDS, T_DATA> read(const std::filesystem::path& path);

template <typename T_INDEX, typename T_COORDS, typename T_DATA = double>
void write(const Mesh<T_INDEX, T_COORDS, T_DATA>& mesh, const std::filesystem::path& path);

// Helper function to register this format with the central registry
template <typename T_INDEX, typename T_COORDS, typename T_DATA = double> void register_format()
{
    Registry<T_INDEX, T_COORDS, T_DATA>::get().register_format(".vtu", read<T_INDEX, T_COORDS, T_DATA>,
                                                               write<T_INDEX, T_COORDS, T_DATA>);
}

} // namespace mesh_tools::io::vtu
