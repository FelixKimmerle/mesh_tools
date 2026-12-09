#pragma once
// Mesh input / output through mesh_tools' mesh_io (VTU). mesh_bem works on its own small
// Mesh struct; these functions convert from / to mesh_io's DynamicMesh.
#include <mesh_bem/io/fields.hpp>
#include <mesh_bem/mesh/mesh.hpp>

#include <string>

namespace mesh_tools
{
template <typename, typename> class Mesh;
struct Dynamic;
} // namespace mesh_tools

namespace mesh_tools::bem
{

struct MeshReadOptions
{
    // integer cell data giving the domain on each side of a cell; if absent, `region`
    // (e.g. "gmsh:physical") is used as dom_minus with dom_plus = default_plus
    std::string dom_minus = "dom_minus";
    std::string dom_plus = "dom_plus";
    std::string region = "region";
    int default_minus = 1;
    int default_plus = 0;
    int dim = 0; // 0: 2 if all cells are lines in the z=0 plane, else 3
};

struct MeshWriteOptions
{
    std::string format = "binary"; // ascii | binary | appended
    bool compress = false;         // zlib
};

using IoMesh = mesh_tools::Mesh<mesh_tools::Dynamic, mesh_tools::Dynamic>;

Mesh from_mesh_io(const IoMesh& m, const MeshReadOptions& opt = {});
// mesh + fields -> mesh_io mesh (cells grouped by type; dom_minus/dom_plus written as cell data)
IoMesh to_mesh_io(const Mesh& m, const Fields& fields = {});

Mesh read_mesh(const std::string& path, const MeshReadOptions& opt = {});
// the mesh and all its data: node, cell (in the cell order of the returned mesh) and field
// data; '<name>_real' / '<name>_imag' pairs come back as complex fields
std::pair<Mesh, Fields> read_mesh_and_fields(const std::string& path, const MeshReadOptions& opt = {});
// the same for a mesh in memory
std::pair<Mesh, Fields> from_mesh_io_with_fields(IoMesh m, const MeshReadOptions& opt = {});
void write_mesh(const std::string& path, const Mesh& m, const Fields& fields = {}, const MeshWriteOptions& opt = {});

} // namespace mesh_tools::bem
