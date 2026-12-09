#include "topology.hpp"

#include "proc_bridge.hpp"

#include "core/surface/surface_topology.hpp"

namespace mesh_tools::bem
{

namespace
{

struct ProcTopology
{
    proc::SurfaceTopology t;
    std::vector<int> elem;    // solver cell -> mesh_proc cell
    std::vector<int> cell_of; // mesh_proc cell -> solver cell
};

ProcTopology proc_topology(const Mesh& m)
{
    ProcTopology p;
    p.t = proc::build_surface_topology(to_mesh64(m));
    p.elem = cell_elements(m);
    p.cell_of.assign(p.elem.size(), -1);
    for (size_t c = 0; c < p.elem.size(); ++c)
    {
        p.cell_of[p.elem[c]] = int(c);
    }
    return p;
}

CSR to_cells(const proc::Csr& r, const std::vector<int>& cell_of)
{
    CSR out;
    out.offsets.assign(r.offsets.begin(), r.offsets.end());
    out.items.reserve(r.items.size());
    for (int64_t e : r.items)
    {
        out.items.push_back(cell_of[e]);
    }
    return out;
}

} // namespace

Topology build_topology(const Mesh& m)
{
    // the loops of mesh_proc start at the same node and run the same way (quads: the bridge
    // converts cyclic <-> prism order and back), so local edge k is the same edge
    const ProcTopology p = proc_topology(m);
    Topology t;
    for (const auto& e : p.t.edges)
    {
        t.edges.push_back({int(e[0]), int(e[1])});
    }
    t.cell_edges.resize(m.num_cells());
    t.cell_edge_sign.resize(m.num_cells());
    t.component.resize(m.num_cells());
    for (size_t c = 0; c < m.num_cells(); ++c)
    {
        const int e = p.elem[c];
        for (int k = 0; k < 4; ++k)
        {
            t.cell_edges[c][k] = int(p.t.cell_edges[e][k]);
            t.cell_edge_sign[c][k] = p.t.cell_edge_sign[e][k];
        }
        t.component[c] = int(p.t.component[e]);
    }
    t.edge_cells = to_cells(p.t.edge_cells, p.cell_of);
    t.node_cells = to_cells(p.t.node_cells, p.cell_of);
    t.num_components = p.t.num_components;
    t.boundary_edges.assign(p.t.boundary_edges.begin(), p.t.boundary_edges.end());
    t.nonmanifold_edges.assign(p.t.nonmanifold_edges.begin(), p.t.nonmanifold_edges.end());
    t.consistently_oriented = p.t.consistently_oriented;
    return t;
}

std::vector<ComponentInfo> component_info(const Mesh& m, const Topology&)
{
    std::vector<ComponentInfo> out;
    for (const auto& i : proc::component_info(proc_topology(m).t))
    {
        out.push_back({.cells = int(i.cells),
                       .nodes = int(i.nodes),
                       .edges = int(i.edges),
                       .boundary_edges = int(i.boundary_edges),
                       .euler = int(i.euler),
                       .genus = int(i.genus),
                       .closed = i.closed});
    }
    return out;
}

namespace
{
Incidence to_bem(const proc::Incidence& d, const std::vector<int>* row_cells)
{
    Incidence out;
    out.rows = int(d.rows);
    out.cols = int(d.cols);
    for (size_t k = 0; k < d.val.size(); ++k)
    {
        out.row.push_back(row_cells ? (*row_cells)[d.row[k]] : int(d.row[k]));
        out.col.push_back(int(d.col[k]));
        out.val.push_back(d.val[k]);
    }
    return out;
}
} // namespace

Incidence edge_node_incidence(const Mesh& m, const Topology&)
{
    return to_bem(proc::edge_node_incidence(proc_topology(m).t), nullptr);
}

Incidence cell_edge_incidence(const Mesh& m, const Topology&)
{
    const ProcTopology p = proc_topology(m);
    return to_bem(proc::cell_edge_incidence(p.t), &p.cell_of);
}

} // namespace mesh_tools::bem
