#include "space.hpp"

#include <algorithm>

namespace mesh_tools::bem
{

std::string to_string(SpaceKind k)
{
    switch (k)
    {
    case SpaceKind::P0:
        return "P0";
    case SpaceKind::P1:
        return "P1";
    case SpaceKind::RWG:
        return "RWG";
    }
    return "?";
}

SpaceKind space_kind_from_string(const std::string& s)
{
    if (s == "P0" || s == "p0")
    {
        return SpaceKind::P0;
    }
    if (s == "P1" || s == "p1")
    {
        return SpaceKind::P1;
    }
    if (s == "RWG" || s == "rwg" || s == "RT0")
    {
        return SpaceKind::RWG;
    }
    throw Error("unknown space kind '" + s + "'");
}

int Space::nlocal(int slot) const
{
    if (kind == SpaceKind::P0)
    {
        return 1;
    }
    return mesh->nverts(cells[slot]);
}

SpacePtr make_space(MeshPtr mesh, SpaceKind kind, std::vector<int> cells, std::shared_ptr<const Topology> topo)
{
    auto s = std::make_shared<Space>();
    s->mesh = mesh;
    s->kind = kind;
    s->topo = topo ? topo : std::make_shared<Topology>(build_topology(*mesh));
    const Mesh& m = *mesh;
    if (cells.empty())
    {
        cells.resize(m.num_cells());
        for (size_t c = 0; c < cells.size(); ++c)
        {
            cells[c] = int(c);
        }
    }
    s->cells = cells;
    s->slot_of_cell.assign(m.num_cells(), -1);
    for (size_t k = 0; k < cells.size(); ++k)
    {
        s->slot_of_cell[cells[k]] = int(k);
    }
    MESH_BEM_CHECK(kind != SpaceKind::RWG || m.dim == 3, "RWG spaces need a 3D surface mesh");

    const size_t ns = cells.size();
    s->dofs.assign(ns, {-1, -1, -1, -1});
    s->signs.assign(ns, {0, 0, 0, 0});
    std::vector<int> local_id; // parent id -> dof
    auto dof_for = [&](int parent) {
        if (local_id[parent] < 0)
        {
            local_id[parent] = s->ndofs++;
            s->parent_id.push_back(parent);
        }
        return local_id[parent];
    };
    if (kind == SpaceKind::P0)
    {
        local_id.assign(m.num_cells(), -1);
        for (size_t k = 0; k < ns; ++k)
        {
            s->dofs[k][0] = dof_for(cells[k]);
            s->signs[k][0] = 1;
        }
    }
    else if (kind == SpaceKind::P1)
    {
        local_id.assign(m.num_nodes(), -1);
        for (size_t k = 0; k < ns; ++k)
        {
            for (int j = 0; j < m.nverts(cells[k]); ++j)
            {
                s->dofs[k][j] = dof_for(m.cells[cells[k]][j]);
                s->signs[k][j] = 1;
            }
        }
    }
    else
    {
        // edges shared by exactly two cells of the set carry a dof
        std::vector<int> count(s->topo->edges.size(), 0);
        for (int c : cells)
        {
            for (int j = 0; j < m.nverts(c); ++j)
            {
                ++count[s->topo->cell_edges[c][j]];
            }
        }
        local_id.assign(s->topo->edges.size(), -1);
        for (size_t k = 0; k < ns; ++k)
        {
            const int c = cells[k];
            for (int j = 0; j < m.nverts(c); ++j)
            {
                const int e = s->topo->cell_edges[c][j];
                if (count[e] != 2)
                {
                    continue;
                }
                s->dofs[k][j] = dof_for(e);
                s->signs[k][j] = s->topo->cell_edge_sign[c][j];
            }
        }
    }

    // dof -> slots, support points
    std::vector<std::vector<int>> lists(ns);
    for (size_t k = 0; k < ns; ++k)
    {
        for (int j = 0; j < 4; ++j)
        {
            if (s->dofs[k][j] >= 0)
            {
                lists[k].push_back(s->dofs[k][j]);
            }
        }
    }
    {
        CSR r;
        r.offsets.assign(s->ndofs + 1, 0);
        for (const auto& l : lists)
        {
            for (int d : l)
            {
                ++r.offsets[d + 1];
            }
        }
        for (int i = 0; i < s->ndofs; ++i)
        {
            r.offsets[i + 1] += r.offsets[i];
        }
        r.items.resize(r.offsets.back());
        std::vector<int> pos(r.offsets.begin(), r.offsets.end() - 1);
        for (size_t k = 0; k < ns; ++k)
        {
            for (int d : lists[k])
            {
                r.items[pos[d]++] = int(k);
            }
        }
        s->dof_slots = std::move(r);
    }
    s->dof_points.resize(s->ndofs);
    s->dof_radius.resize(s->ndofs);
    for (int d = 0; d < s->ndofs; ++d)
    {
        Vec3 c{};
        const auto sl = s->dof_slots[d];
        for (int k : sl)
        {
            c += cell_center(m, cells[k]);
        }
        c = (1.0 / sl.size()) * c;
        double r = 0;
        for (int k : sl)
        {
            const int cc = cells[k];
            for (int j = 0; j < m.nverts(cc); ++j)
            {
                r = std::max(r, norm(m.nodes[m.cells[cc][j]] - c));
            }
        }
        s->dof_points[d] = c;
        s->dof_radius[d] = r;
    }
    return s;
}

} // namespace mesh_tools::bem
