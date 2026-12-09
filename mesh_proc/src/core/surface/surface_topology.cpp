#include "surface_topology.hpp"

#include "core/topology/mesh_topology.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

namespace mesh_tools::proc
{

namespace
{

Csr invert(size_t n_targets, const std::vector<std::vector<int64_t>>& lists)
{
    Csr r;
    r.offsets.assign(n_targets + 1, 0);
    for (const auto& l : lists)
    {
        for (int64_t t : l)
        {
            ++r.offsets[t + 1];
        }
    }
    for (size_t i = 0; i < n_targets; ++i)
    {
        r.offsets[i + 1] += r.offsets[i];
    }
    r.items.resize(r.offsets.back());
    std::vector<int64_t> pos(r.offsets.begin(), r.offsets.end() - 1);
    for (size_t s = 0; s < lists.size(); ++s)
    {
        for (int64_t t : lists[s])
        {
            r.items[pos[t]++] = int64_t(s);
        }
    }
    return r;
}

} // namespace

SurfaceTopology build_surface_topology(const Mesh64& mesh)
{
    SurfaceTopology t;
    t.dim = surface_dim(mesh);
    t.num_nodes = num_points(mesh);
    for (auto& [ref, loop] : surface_cells(mesh))
    {
        t.cells.push_back(ref);
        t.loops.push_back(loop);
    }
    const size_t nc = t.cells.size();
    t.cell_edges.assign(nc, {-1, -1, -1, -1});
    t.cell_edge_sign.assign(nc, {0, 0, 0, 0});
    std::vector<std::vector<int64_t>> cell_nodes(nc), cell_edge_lists(nc);

    if (t.dim == 3)
    {
        // edge ids of MeshTopology (element ids are the global cell ids: no other cells)
        const MeshTopology topo = build_topology(mesh);
        t.edges.resize(topo.num_edges());
        for (uint32_t e = 0; e < topo.num_edges(); ++e)
        {
            const auto n = topo.edge_nodes(e);
            t.edges[e] = {std::min<int64_t>(n[0], n[1]), std::max<int64_t>(n[0], n[1])};
        }
        for (size_t c = 0; c < nc; ++c)
        {
            const uint32_t element = topo.element_id(t.cells[c]);
            const CellLoop& l = t.loops[c];
            for (int k = 0; k < l.num_nodes; ++k)
            {
                const int64_t a = l.nodes[k], b = l.nodes[(k + 1) % l.num_nodes];
                const auto e = topo.find_edge(element, a, b);
                if (!e)
                {
                    throw std::runtime_error("build_surface_topology: edge of cell " + std::to_string(c) +
                                             " not found (degenerate cell?)");
                }
                t.cell_edges[c][k] = int64_t(*e);
                t.cell_edge_sign[c][k] = a < b ? 1 : -1;
                cell_edge_lists[c].push_back(int64_t(*e));
            }
        }
    }
    else
    {
        // curves: the facets of a segment are its nodes, -1 at the start, +1 at the end
        for (size_t i = 0; i < t.num_nodes; ++i)
        {
            t.edges.push_back({int64_t(i), int64_t(i)});
        }
        for (size_t c = 0; c < nc; ++c)
        {
            const CellLoop& l = t.loops[c];
            t.cell_edges[c][0] = l.nodes[0];
            t.cell_edges[c][1] = l.nodes[1];
            t.cell_edge_sign[c][0] = -1;
            t.cell_edge_sign[c][1] = +1;
            cell_edge_lists[c] = {l.nodes[0], l.nodes[1]};
        }
    }
    for (size_t c = 0; c < nc; ++c)
    {
        const CellLoop& l = t.loops[c];
        cell_nodes[c].assign(l.nodes.begin(), l.nodes.begin() + l.num_nodes);
    }
    t.edge_cells = invert(t.edges.size(), cell_edge_lists);
    t.node_cells = invert(t.num_nodes, cell_nodes);

    for (size_t e = 0; e < t.edges.size(); ++e)
    {
        const auto cs = t.edge_cells[e];
        if (cs.size() == 1)
        {
            t.boundary_edges.push_back(int64_t(e));
        }
        else if (cs.size() > 2)
        {
            t.nonmanifold_edges.push_back(int64_t(e));
        }
        else if (cs.size() == 2)
        {
            auto sign_in = [&](int64_t c) {
                for (int k = 0; k < 4; ++k)
                {
                    if (t.cell_edges[c][k] == int64_t(e))
                    {
                        return int(t.cell_edge_sign[c][k]);
                    }
                }
                return 0;
            };
            if (sign_in(cs[0]) + sign_in(cs[1]) != 0)
            {
                t.consistently_oriented = false;
            }
        }
    }

    // components: breadth first over shared facets
    t.component.assign(nc, -1);
    for (size_t s = 0; s < nc; ++s)
    {
        if (t.component[s] >= 0)
        {
            continue;
        }
        std::vector<int64_t> stack{int64_t(s)};
        t.component[s] = t.num_components;
        while (!stack.empty())
        {
            const int64_t c = stack.back();
            stack.pop_back();
            for (int k = 0; k < t.loops[c].num_nodes; ++k)
            {
                const int64_t e = t.cell_edges[c][k];
                if (e < 0)
                {
                    continue;
                }
                for (int64_t d : t.edge_cells[e])
                {
                    if (t.component[d] < 0)
                    {
                        t.component[d] = t.num_components;
                        stack.push_back(d);
                    }
                }
            }
        }
        ++t.num_components;
    }
    return t;
}

std::vector<ComponentInfo> component_info(const SurfaceTopology& t)
{
    std::vector<ComponentInfo> info(t.num_components);
    std::vector<int64_t> node_comp(t.num_nodes, -1), edge_comp(t.edges.size(), -1);
    for (size_t c = 0; c < t.num_cells(); ++c)
    {
        const int64_t k = t.component[c];
        ++info[k].cells;
        for (int j = 0; j < t.loops[c].num_nodes; ++j)
        {
            node_comp[t.loops[c].nodes[j]] = k;
            if (t.cell_edges[c][j] >= 0)
            {
                edge_comp[t.cell_edges[c][j]] = k;
            }
        }
    }
    for (int64_t k : node_comp)
    {
        if (k >= 0)
        {
            ++info[k].nodes;
        }
    }
    if (t.dim == 3)
    {
        for (size_t e = 0; e < t.edges.size(); ++e)
        {
            if (edge_comp[e] >= 0)
            {
                ++info[edge_comp[e]].edges;
                if (t.edge_cells[e].size() == 1)
                {
                    ++info[edge_comp[e]].boundary_edges;
                    info[edge_comp[e]].closed = false;
                }
            }
        }
    }
    for (auto& i : info)
    {
        if (t.dim == 3)
        {
            i.euler = i.nodes - i.edges + i.cells;
            i.genus = i.closed ? 1 - i.euler / 2 : 0;
        }
        else
        {
            i.euler = i.nodes - i.cells; // 0 for closed curves
            i.closed = (i.euler == 0);
        }
    }
    return info;
}

Incidence edge_node_incidence(const SurfaceTopology& t)
{
    Incidence d;
    d.rows = int64_t(t.edges.size());
    d.cols = int64_t(t.num_nodes);
    if (t.dim != 3)
    {
        return d;
    }
    for (size_t e = 0; e < t.edges.size(); ++e)
    {
        d.row.push_back(int64_t(e)), d.col.push_back(t.edges[e][0]), d.val.push_back(-1);
        d.row.push_back(int64_t(e)), d.col.push_back(t.edges[e][1]), d.val.push_back(+1);
    }
    return d;
}

Incidence cell_edge_incidence(const SurfaceTopology& t)
{
    Incidence d;
    d.rows = int64_t(t.num_cells());
    d.cols = int64_t(t.edges.size());
    for (size_t c = 0; c < t.num_cells(); ++c)
    {
        for (int k = 0; k < t.loops[c].num_nodes; ++k)
        {
            if (t.cell_edges[c][k] >= 0)
            {
                d.row.push_back(int64_t(c)), d.col.push_back(t.cell_edges[c][k]),
                    d.val.push_back(t.cell_edge_sign[c][k]);
            }
        }
    }
    return d;
}

} // namespace mesh_tools::proc
