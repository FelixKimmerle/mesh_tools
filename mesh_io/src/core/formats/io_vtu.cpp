// VTU (VTK XML UnstructuredGrid) support. The code is split by topic:
//   io_vtu_read.cpp      read_vtu(): file, encoding, merging the pieces into one mesh
//   io_vtu_write.cpp     write_vtu(): cell arrays, DataArray encodings
//   vtu/vtk_cells.*      VTK cell types: mapping, node order, decomposition
//   vtu/vtu_binary.*     binary DataArrays: base64 / raw, headers, zlib blocks
//   vtu/vtu_arrays.hpp   DataArray types, decoding into the mesh's variants
#include <formats/io_vtu.hpp>

namespace mesh_tools::io::vtu
{

void register_format()
{
    FormatRegistry::readers()["vtu"] = read_vtu;
    FormatRegistry::writers()["vtu"] = write_vtu;
}

} // namespace mesh_tools::io::vtu
