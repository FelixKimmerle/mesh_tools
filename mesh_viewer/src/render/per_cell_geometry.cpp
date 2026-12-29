#include "per_cell_geometry.hpp"

#include "core/cell_geometry.hpp"
#include "core/spatial/element_ray.hpp"
#include "parallel/parallel.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace mesh_tools::viewer
{

PerCellGeometry::PerCellGeometry(const proc::Mesh64& mesh, const Eigen::Vector3d& origin,
                                 const proc::ProgressFn& progress)
{
    constexpr uint64_t limit = std::numeric_limits<uint32_t>::max();
    const size_t points = proc::num_points(mesh);
    if (points > limit)
    {
        throw std::runtime_error("Mesh too large for 32-bit node ids.");
    }

    // Blocks: numbering of cells, connectivity and faces.
    proc::report(progress, "Cell blocks", 0.0f);
    uint64_t cells = 0, connectivity = 0, faces = 0;
    for (const auto& block : mesh.cell_blocks)
    {
        PerCellBlock b;
        b.first_cell = static_cast<uint32_t>(cells);
        b.num_cells = static_cast<uint32_t>(proc::num_cells(block));
        b.nodes_per_cell = block.element_type.num_linear_nodes;
        b.dim = block.element_type.dim;
        b.drawn = block.element_type.order == 1 && b.dim <= 3 && b.nodes_per_cell > 0;
        if (b.drawn)
        {
            b.faces = proc::face_loops(block.element_type);
            b.edges = proc::edge_node_pairs(block.element_type);
            for (const proc::FaceLoop& f : b.faces)
            {
                b.triangles_per_cell += f.num_nodes - 2u;
            }
            b.first_connectivity = static_cast<uint32_t>(connectivity);
            b.first_face = static_cast<uint32_t>(faces);
            connectivity += uint64_t(b.num_cells) * b.nodes_per_cell;
            faces += uint64_t(b.num_cells) * b.faces.size();
        }
        cells += b.num_cells;
        // gl_VertexIndex is a signed int: every per-block draw must stay below 2^31 vertices.
        const uint64_t vertices =
            uint64_t(b.num_cells) * std::max<uint64_t>(3 * b.triangles_per_cell, 2 * b.edges.size());
        if (cells > limit || connectivity > limit || faces > limit || vertices >= (uint64_t(1) << 31))
        {
            throw std::runtime_error("Mesh too large for the exploded view (32-bit ids).");
        }
        m_blocks.push_back(b);
    }
    m_face_count = faces;

    // Node positions and connectivity in float / uint32 for the GPU (and the CPU tests, so both agree).
    proc::report(progress, "Positions", 0.1f);
    m_positions.resize(3 * points);
    parallel::for_each_index(points, [&](size_t i) {
        const Eigen::Vector3d p = proc::point(mesh, static_cast<int64_t>(i)) - origin;
        m_positions[3 * i] = float(p.x());
        m_positions[3 * i + 1] = float(p.y());
        m_positions[3 * i + 2] = float(p.z());
    });
    m_connectivity.resize(connectivity);
    for (size_t bi = 0; bi < m_blocks.size(); ++bi)
    {
        const PerCellBlock& b = m_blocks[bi];
        if (!b.drawn)
        {
            continue;
        }
        const auto& source = mesh.cell_blocks[bi].connectivity;
        const size_t n = size_t(b.num_cells) * b.nodes_per_cell;
        parallel::for_each_index(n, [&](size_t i) { m_connectivity[b.first_connectivity + i] = uint32_t(source[i]); });
    }

    proc::report(progress, "Cell centers", 0.25f);
    const auto centers = proc::compute_cell_centers(mesh);
    m_centers.resize(3 * cells);
    for (size_t bi = 0; bi < m_blocks.size(); ++bi)
    {
        parallel::for_each_index(centers[bi].size(), [&](size_t c) {
            const Eigen::Vector3d p = centers[bi][c] - origin;
            const size_t g = m_blocks[bi].first_cell + c;
            m_centers[3 * g] = float(p.x());
            m_centers[3 * g + 1] = float(p.y());
            m_centers[3 * g + 2] = float(p.z());
        });
    }

    proc::report(progress, "Element size", 0.4f);
    m_mean_edge_length = float(proc::mean_edge_length(mesh));

    proc::report(progress, "Preparing to draw", 0.6f);
    make_chunks();

    proc::report(progress, "Done", 1.0f);
}

void PerCellGeometry::make_chunks()
{
    m_draw_order.resize(num_cells());
    for (uint32_t bi = 0; bi < m_blocks.size(); ++bi)
    {
        const PerCellBlock& b = m_blocks[bi];
        if (!b.drawn || b.num_cells == 0)
        {
            continue;
        }
        std::vector<Eigen::Vector3f> centers(b.num_cells);
        parallel::for_each_index(centers.size(), [&](size_t c) { centers[c] = center(b.first_cell + uint32_t(c)); });
        const std::vector<uint32_t> order = spatial_order(centers);
        std::copy(order.begin(), order.end(), m_draw_order.begin() + b.first_cell);

        const uint32_t cells = std::max(chunk_size / std::max(b.triangles_per_cell, 1u), 1u);
        for (uint32_t first = 0; first < b.num_cells; first += cells)
        {
            DrawChunk& chunk = m_chunks.emplace_back();
            chunk.first = first;
            chunk.count = std::min(cells, b.num_cells - first);
            chunk.block = bi;
        }
    }
    parallel::for_each_index(
        m_chunks.size(),
        [&](size_t i) {
            DrawChunk& chunk = m_chunks[i];
            const PerCellBlock& b = m_blocks[chunk.block];
            for (uint32_t place = chunk.first; place < chunk.first + chunk.count; ++place)
            {
                const uint32_t cell = m_draw_order[b.first_cell + place];
                const uint32_t* ids = m_connectivity.data() + b.first_connectivity + size_t(cell) * b.nodes_per_cell;
                const Eigen::Vector3f c = center(b.first_cell + cell);
                chunk.extend({c.x(), c.y(), c.z()});
                for (uint32_t k = 0; k < b.nodes_per_cell; ++k)
                {
                    const Eigen::Vector3f p = node(ids[k]);
                    chunk.extend({p.x(), p.y(), p.z()});
                }
                for (const auto& e : b.edges)
                {
                    const Eigen::Vector3f p = node(ids[e[0]]);
                    chunk.max_area2 = std::max(chunk.max_area2, (node(ids[e[1]]) - p).cross(c - p).norm());
                }
            }
        },
        8);
}

const proc::spatial::Bvh& PerCellGeometry::bvh() const
{
    std::call_once(m_bvh_once, [&] {
        // Boxes of the cells' nodes: they contain every shrunk cell (shrinking moves the nodes
        // towards the center, inside their hull). Cells of blocks that are not drawn are never
        // hit (the tests skip them): a point at their center keeps the BVH well formed.
        std::vector<proc::spatial::Aabb> boxes(m_centers.size() / 3);
        for (const PerCellBlock& b : m_blocks)
        {
            parallel::for_each_index(
                b.num_cells,
                [&](size_t c) {
                    proc::spatial::Aabb& box = boxes[b.first_cell + c];
                    if (!b.drawn)
                    {
                        box.extend(center(b.first_cell + uint32_t(c)));
                        return;
                    }
                    const uint32_t* ids = m_connectivity.data() + b.first_connectivity + c * b.nodes_per_cell;
                    for (uint32_t k = 0; k < b.nodes_per_cell; ++k)
                    {
                        box.extend(node(ids[k]));
                    }
                },
                4096);
        }
        m_bvh = proc::spatial::Bvh(boxes);
    });
    return m_bvh;
}

uint32_t PerCellGeometry::block_of_cell(uint32_t global_cell) const
{
    const auto it = std::upper_bound(m_blocks.begin(), m_blocks.end(), global_cell,
                                     [](uint32_t c, const PerCellBlock& b) { return c < b.first_cell; });
    return static_cast<uint32_t>(it - m_blocks.begin()) - 1;
}

PerCellGeometry::FaceRef PerCellGeometry::locate(uint32_t face) const
{
    // The last drawn block starting at or before `face` (blocks without faces start where the next one does).
    uint32_t block = 0;
    for (uint32_t b = 0; b < m_blocks.size(); ++b)
    {
        if (m_blocks[b].drawn && !m_blocks[b].faces.empty() && m_blocks[b].first_face <= face)
        {
            block = b;
        }
    }
    const PerCellBlock& b = m_blocks[block];
    const uint32_t rel = face - b.first_face;
    const uint32_t per_cell = static_cast<uint32_t>(b.faces.size());
    return {block, rel / per_cell, rel % per_cell};
}

proc::CellRef PerCellGeometry::face_cell(uint32_t face) const
{
    const FaceRef r = locate(face);
    return {r.block, r.cell};
}

FaceGeometry::Loop PerCellGeometry::face_loop(uint32_t face, float shrink) const
{
    const FaceRef r = locate(face);
    const PerCellBlock& b = m_blocks[r.block];
    const proc::FaceLoop& f = b.faces[r.local];
    const uint32_t* nodes = m_connectivity.data() + b.first_connectivity + size_t(r.cell) * b.nodes_per_cell;
    const Eigen::Vector3f c = center(b.first_cell + r.cell);
    Loop loop;
    loop.size = f.num_nodes;
    for (uint8_t k = 0; k < f.num_nodes; ++k)
    {
        loop.nodes[k] = nodes[f.nodes[k]];
        loop.points[k] = c + (node(loop.nodes[k]) - c) * shrink;
    }
    return loop;
}

uint32_t PerCellGeometry::topology_face(uint32_t face, const proc::MeshTopology& topology,
                                        const std::vector<uint32_t>*) const
{
    // Local face k of a cell is MeshTopology::element_faces(element)[k] (proc::face_loops()).
    const FaceRef r = locate(face);
    const uint32_t element = topology.element_id({r.block, r.cell});
    if (element >= topology.num_elements())
    {
        return proc::no_id;
    }
    const auto faces = topology.element_faces(element);
    return r.local < faces.size() ? faces[r.local] : proc::no_id;
}

std::optional<FaceGeometry::Hit> PerCellGeometry::closest_hit(const proc::spatial::Ray& ray, float shrink,
                                                              std::span<const uint8_t> visible_blocks) const
{
    uint32_t best_face = 0;
    auto test = [&](uint32_t cell, const proc::spatial::Ray& r) -> std::optional<float> {
        const uint32_t bi = block_of_cell(cell);
        const PerCellBlock& b = m_blocks[bi];
        if (!b.drawn || b.faces.empty() || !block_shown(visible_blocks, bi))
        {
            return std::nullopt;
        }
        const uint32_t local = cell - b.first_cell;
        const uint32_t* ids = m_connectivity.data() + b.first_connectivity + size_t(local) * b.nodes_per_cell;
        const Eigen::Vector3f c = center(cell);
        std::array<Eigen::Vector3f, proc::max_element_nodes> nodes;
        for (uint32_t k = 0; k < b.nodes_per_cell; ++k)
        {
            nodes[k] = c + (node(ids[k]) - c) * shrink; // the exploded-view shrink, like the vertex shader
        }
        const auto hit = proc::spatial::intersect_element_faces(
            r, b.faces, std::span<const Eigen::Vector3f>(nodes.data(), b.nodes_per_cell));
        if (!hit)
        {
            return std::nullopt;
        }
        best_face = b.first_face + local * static_cast<uint32_t>(b.faces.size()) + hit->face;
        return hit->t; // the BVH only accepts closer hits, so the last one wins
    };
    const auto hit = bvh().closest_hit(ray, test);
    if (!hit)
    {
        return std::nullopt;
    }
    return Hit{best_face, hit->t};
}

bool PerCellGeometry::query_cells(const proc::spatial::Aabb& box,
                                  const std::function<bool(uint32_t, uint32_t)>& visit) const
{
    return bvh().query(box, [&](uint32_t cell) {
        const PerCellBlock& b = m_blocks[block_of_cell(cell)];
        if (!b.drawn || b.faces.empty())
        {
            return true;
        }
        const uint32_t per_cell = static_cast<uint32_t>(b.faces.size());
        const uint32_t first = b.first_face + (cell - b.first_cell) * per_cell;
        return visit(first, first + per_cell);
    });
}

size_t PerCellGeometry::triangle_count() const
{
    size_t n = 0;
    for (const PerCellBlock& b : m_blocks)
    {
        n += b.drawn ? size_t(b.num_cells) * b.triangles_per_cell : 0;
    }
    return n;
}

size_t PerCellGeometry::edge_count() const
{
    size_t n = 0;
    for (const PerCellBlock& b : m_blocks)
    {
        n += b.drawn ? size_t(b.num_cells) * b.edges.size() : 0;
    }
    return n;
}

size_t PerCellGeometry::node_count() const
{
    size_t n = 0;
    for (const PerCellBlock& b : m_blocks)
    {
        n += b.drawn ? size_t(b.num_cells) * b.nodes_per_cell : 0;
    }
    return n;
}

} // namespace mesh_tools::viewer
