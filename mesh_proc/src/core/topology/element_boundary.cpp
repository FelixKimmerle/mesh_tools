#include "element_boundary.hpp"

#include <algorithm>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>

namespace mesh_tools::proc
{

ElementType cone_of(const ElementType& base)
{
    if (base.dim == 0)
    {
        return elements::Line;
    }
    return ElementType(base.topology_bits, base.dim + 1); // bit (dim - 1) stays 0: cone
}

ElementType prism_of(const ElementType& base)
{
    if (base.dim == 0)
    {
        return elements::Line;
    }
    return ElementType(static_cast<uint8_t>(base.topology_bits | (1u << (base.dim - 1))), base.dim + 1);
}

namespace
{

SubElement make(const ElementType& type, std::initializer_list<uint8_t> nodes)
{
    SubElement s{type, static_cast<uint8_t>(nodes.size()), {}};
    std::copy(nodes.begin(), nodes.end(), s.nodes.begin());
    return s;
}

// The element `type` without its last construction step, and whether that step was a prism.
std::pair<ElementType, bool> base_of(const ElementType& type)
{
    const bool prism = (type.topology_bits >> (type.dim - 2)) & 1;
    const uint8_t base_bits = static_cast<uint8_t>(type.topology_bits & ((1u << (type.dim - 2)) - 1));
    return {ElementType(base_bits, type.dim - 1), prism};
}

std::vector<SubElement> compute_facets(const ElementType& type)
{
    if (type.dim == 0)
    {
        return {};
    }
    if (type.dim == 1)
    {
        return {make(elements::Point, {0}), make(elements::Point, {1})};
    }

    const auto [base, prism] = base_of(type);
    const uint8_t n = base.num_linear_nodes;
    std::vector<SubElement> result;

    SubElement bottom{base, n, {}};
    for (uint8_t i = 0; i < n; ++i)
    {
        bottom.nodes[i] = i;
    }
    result.push_back(bottom);
    if (prism)
    {
        SubElement top = bottom;
        for (uint8_t i = 0; i < n; ++i)
        {
            top.nodes[i] = static_cast<uint8_t>(i + n);
        }
        result.push_back(top);
    }
    for (const SubElement& f : facets(base))
    {
        SubElement side;
        side.type = prism ? prism_of(f.type) : cone_of(f.type);
        side.num_nodes = side.type.num_linear_nodes;
        uint8_t k = 0;
        for (uint8_t i = 0; i < f.num_nodes; ++i)
        {
            side.nodes[k++] = f.nodes[i];
        }
        if (prism)
        {
            for (uint8_t i = 0; i < f.num_nodes; ++i)
            {
                side.nodes[k++] = static_cast<uint8_t>(f.nodes[i] + n);
            }
        }
        else
        {
            side.nodes[k++] = n; // apex
        }
        result.push_back(side);
    }
    return result;
}

// Sub-elements of dimension `dim`: the facets of the facets ..., de-duplicated by node set.
std::vector<SubElement> compute_sub_elements(const ElementType& type, uint8_t dim)
{
    if (dim > type.dim)
    {
        return {};
    }
    if (dim == type.dim)
    {
        SubElement self{type, type.num_linear_nodes, {}};
        for (uint8_t i = 0; i < type.num_linear_nodes; ++i)
        {
            self.nodes[i] = i;
        }
        return {self};
    }
    std::vector<SubElement> level(facets(type).begin(), facets(type).end());
    while (!level.empty() && level.front().type.dim > dim)
    {
        std::vector<SubElement> next;
        std::set<uint32_t> seen; // node sets as bit masks (at most 8 element nodes)
        for (const SubElement& s : level)
        {
            for (const SubElement& f : facets(s.type))
            {
                SubElement mapped{f.type, f.num_nodes, {}};
                for (uint8_t i = 0; i < f.num_nodes; ++i)
                {
                    mapped.nodes[i] = s.nodes[f.nodes[i]]; // facet-local -> element-local
                }
                uint32_t key = 0;
                for (uint8_t i = 0; i < mapped.num_nodes; ++i)
                {
                    key |= 1u << mapped.nodes[i];
                }
                if (seen.insert(key).second)
                {
                    next.push_back(mapped);
                }
            }
        }
        level = std::move(next);
    }
    return level;
}

struct Cache
{
    std::mutex mutex;
    std::map<std::pair<uint16_t, uint8_t>, std::vector<SubElement>> tables; // (type key, dim) -> list
};

Cache& cache()
{
    static Cache c;
    return c;
}

uint16_t key_of(const ElementType& t)
{
    return static_cast<uint16_t>(t.dim << 8 | t.topology_bits);
}

// dim 0xff: facets. The vectors never move once inserted (std::map nodes are stable).
std::span<const SubElement> cached(const ElementType& type, uint8_t dim)
{
    if (type.order != 1 || type.dim > 3)
    {
        return {};
    }
    Cache& c = cache();
    {
        std::lock_guard lock(c.mutex);
        if (auto it = c.tables.find({key_of(type), dim}); it != c.tables.end())
        {
            return it->second;
        }
    }
    // Computed outside the lock (it recurses into cached() for smaller types).
    std::vector<SubElement> table = dim == 0xff ? compute_facets(type) : compute_sub_elements(type, dim);
    std::lock_guard lock(c.mutex);
    auto [it, inserted] = c.tables.try_emplace({key_of(type), dim}, std::move(table));
    return it->second;
}

} // namespace

std::span<const SubElement> facets(const ElementType& type)
{
    return cached(type, 0xff);
}

std::span<const SubElement> sub_elements(const ElementType& type, uint8_t dim)
{
    return cached(type, dim);
}

std::vector<uint8_t> polygon_loop(const SubElement& face)
{
    if (face.type.dim != 2)
    {
        throw std::invalid_argument("polygon_loop: not a 2D element");
    }
    if (face.num_nodes == 4)
    {
        return {face.nodes[0], face.nodes[1], face.nodes[3], face.nodes[2]};
    }
    return {face.nodes.begin(), face.nodes.begin() + face.num_nodes};
}

namespace
{

struct LoopCache
{
    std::mutex mutex;
    std::map<uint16_t, std::vector<FaceLoop>> faces; // never moved once inserted (std::map)
    std::map<uint16_t, std::vector<std::array<uint8_t, 2>>> edges;
};

LoopCache& loop_cache()
{
    static LoopCache c;
    return c;
}

std::vector<FaceLoop> compute_face_loops(const ElementType& type)
{
    std::vector<FaceLoop> result;
    auto add = [&](const SubElement& face) {
        const std::vector<uint8_t> loop = polygon_loop(face);
        if (loop.size() > max_loop_nodes)
        {
            throw std::invalid_argument("face_loops: face with more than 4 nodes");
        }
        FaceLoop l;
        l.num_nodes = static_cast<uint8_t>(loop.size());
        std::copy(loop.begin(), loop.end(), l.nodes.begin());
        result.push_back(l);
    };
    if (type.dim == 3)
    {
        for (const SubElement& f : facets(type))
        {
            add(f);
        }
    }
    else if (type.dim == 2)
    {
        for (const SubElement& f : sub_elements(type, 2)) // the element itself
        {
            add(f);
        }
    }
    return result;
}

} // namespace

std::span<const FaceLoop> face_loops(const ElementType& type)
{
    if (type.order != 1 || type.dim > 3)
    {
        return {};
    }
    LoopCache& c = loop_cache();
    std::lock_guard lock(c.mutex); // facets() / sub_elements() use their own lock
    auto it = c.faces.find(key_of(type));
    if (it == c.faces.end())
    {
        it = c.faces.emplace(key_of(type), compute_face_loops(type)).first;
    }
    return it->second;
}

std::span<const std::array<uint8_t, 2>> edge_node_pairs(const ElementType& type)
{
    if (type.order != 1 || type.dim > 3 || type.dim == 0)
    {
        return {};
    }
    LoopCache& c = loop_cache();
    std::lock_guard lock(c.mutex);
    auto it = c.edges.find(key_of(type));
    if (it == c.edges.end())
    {
        std::vector<std::array<uint8_t, 2>> pairs;
        for (const SubElement& e : sub_elements(type, 1))
        {
            pairs.push_back({e.nodes[0], e.nodes[1]});
        }
        it = c.edges.emplace(key_of(type), std::move(pairs)).first;
    }
    return it->second;
}

} // namespace mesh_tools::proc
