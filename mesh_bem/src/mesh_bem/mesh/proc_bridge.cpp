#include "proc_bridge.hpp"

#include <mesh_bem/io/vtu.hpp>

namespace mesh_tools::bem
{

mesh_tools::Mesh<int64_t, double> to_mesh64(const Mesh& m)
{
    return to_mesh_io(m).cast<int64_t, double>();
}

Mesh from_mesh64(const mesh_tools::Mesh<int64_t, double>& m)
{
    return from_mesh_io(m.to_dynamic());
}

std::vector<int> cell_elements(const Mesh& m)
{
    // to_mesh_io groups the cells by type: segments, triangles, quads
    std::vector<int> out(m.num_cells());
    int next = 0;
    for (CellType t : {CellType::Seg2, CellType::Tri3, CellType::Quad4})
    {
        for (size_t c = 0; c < m.num_cells(); ++c)
        {
            if (m.types[c] == t)
            {
                out[c] = next++;
            }
        }
    }
    return out;
}

} // namespace mesh_tools::bem
