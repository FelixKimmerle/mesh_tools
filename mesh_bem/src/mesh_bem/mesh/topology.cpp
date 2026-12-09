#include "topology.hpp"

#include <algorithm>
#include <map>
#include <numeric>

namespace mesh_tools::bem
{

static CSR invert(size_t n_targets, const std::vector<std::vector<int>>& lists)
{
    CSR r;
    r.offsets.assign(n_targets + 1, 0);
    for (const auto& l : lists)
    {
        for (int t : l)
        {
            ++r.offsets[t + 1];
        }
    }
    for (size_t i = 0; i < n_targets; ++i)
    {
        r.offsets[i + 1] += r.offsets[i];
    }
    r.items.resize(r.offsets.back());
    std::vector<int> pos(r.offsets.begin(), r.offsets.end() - 1);
    for (size_t s = 0; s < lists.size(); ++s)
    {
        for (int t : lists[s])
        {
            r.items[pos[t]++] = int(s);
        }
    }
    return r;
}

Topology build_topology(const Mesh& m)
{
    Topology t;
    const size_t nc = m.num_cells();
    t.cell_edges.assign(nc, {-1, -1, -1, -1});
    t.cell_edge_sign.assign(nc, {0, 0, 0, 0});
    std::vector<std::vector<int>> cell_nodes(nc), cell_edge_lists(nc);
    if (m.dim == 3)
    {
        std::map<std::pair<int, int>, int> ids;
        for (size_t c = 0; c < nc; ++c)
        {
            const int n = m.nverts(c);
            for (int k = 0; k < n; ++k)
            {
                const int a = m.cells[c][k], b = m.cells[c][(k + 1) % n];
                auto key = std::minmax(a, b);
                auto [it, fresh] = ids.emplace(std::pair{key.first, key.second}, int(t.edges.size()));
                if (fresh)
                {
                    t.edges.push_back({key.first, key.second});
                }
                t.cell_edges[c][k] = it->second;
                t.cell_edge_sign[c][k] = a < b ? 1 : -1;
                cell_edge_lists[c].push_back(it->second);
            }
        }
    }
    else
    {
        // 2D: the facets of a segment are its nodes; "edge" k of a segment is node k with
        // sign -1 for the start, +1 for the end (boundary of the oriented segment).
        for (size_t i = 0; i < m.num_nodes(); ++i)
        {
            t.edges.push_back({int(i), int(i)});
        }
        for (size_t c = 0; c < nc; ++c)
        {
            t.cell_edges[c][0] = m.cells[c][0];
            t.cell_edges[c][1] = m.cells[c][1];
            t.cell_edge_sign[c][0] = -1;
            t.cell_edge_sign[c][1] = +1;
            cell_edge_lists[c] = {m.cells[c][0], m.cells[c][1]};
        }
    }
    for (size_t c = 0; c < nc; ++c)
    {
        for (int k = 0; k < m.nverts(c); ++k)
        {
            cell_nodes[c].push_back(m.cells[c][k]);
        }
    }
    t.edge_cells = invert(t.edges.size(), cell_edge_lists);
    t.node_cells = invert(m.num_nodes(), cell_nodes);

    for (size_t e = 0; e < t.edges.size(); ++e)
    {
        const auto cs = t.edge_cells[e];
        if (cs.size() == 1)
        {
            t.boundary_edges.push_back(int(e));
        }
        else if (cs.size() > 2)
        {
            t.nonmanifold_edges.push_back(int(e));
        }
        else if (cs.size() == 2)
        {
            auto sign_in = [&](int c) {
                for (int k = 0; k < 4; ++k)
                {
                    if (t.cell_edges[c][k] == int(e))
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

    // components by BFS over shared edges
    t.component.assign(nc, -1);
    for (size_t s = 0; s < nc; ++s)
    {
        if (t.component[s] >= 0)
        {
            continue;
        }
        std::vector<int> stack{int(s)};
        t.component[s] = t.num_components;
        while (!stack.empty())
        {
            const int c = stack.back();
            stack.pop_back();
            for (int k = 0; k < m.nverts(c); ++k)
            {
                const int e = t.cell_edges[c][k];
                if (e < 0)
                {
                    continue;
                }
                for (int d : t.edge_cells[e])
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

std::vector<ComponentInfo> component_info(const Mesh& m, const Topology& t)
{
    std::vector<ComponentInfo> info(t.num_components);
    std::vector<int> node_comp(m.num_nodes(), -1), edge_comp(t.edges.size(), -1);
    for (size_t c = 0; c < m.num_cells(); ++c)
    {
        const int k = t.component[c];
        ++info[k].cells;
        for (int j = 0; j < m.nverts(c); ++j)
        {
            node_comp[m.cells[c][j]] = k;
            if (t.cell_edges[c][j] >= 0)
            {
                edge_comp[t.cell_edges[c][j]] = k;
            }
        }
    }
    for (int k : node_comp)
    {
        if (k >= 0)
        {
            ++info[k].nodes;
        }
    }
    if (m.dim == 3)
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
        if (m.dim == 3)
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

Incidence edge_node_incidence(const Mesh& m, const Topology& t)
{
    Incidence d;
    d.rows = int(t.edges.size());
    d.cols = int(m.num_nodes());
    if (m.dim != 3)
    {
        return d;
    }
    for (size_t e = 0; e < t.edges.size(); ++e)
    {
        d.row.push_back(int(e)), d.col.push_back(t.edges[e][0]), d.val.push_back(-1);
        d.row.push_back(int(e)), d.col.push_back(t.edges[e][1]), d.val.push_back(+1);
    }
    return d;
}

Incidence cell_edge_incidence(const Mesh& m, const Topology& t)
{
    Incidence d;
    d.rows = int(m.num_cells());
    d.cols = int(t.edges.size());
    for (size_t c = 0; c < m.num_cells(); ++c)
    {
        for (int k = 0; k < m.nverts(c); ++k)
        {
            if (t.cell_edges[c][k] >= 0)
            {
                d.row.push_back(int(c)), d.col.push_back(t.cell_edges[c][k]), d.val.push_back(t.cell_edge_sign[c][k]);
            }
        }
    }
    return d;
}

} // namespace mesh_tools::bem
