#include "surface_order.hpp"

#include "key_sort.hpp"
#include "log/log.hpp"
#include "mesh_geometry.hpp"
#include "parallel/parallel.hpp"
#include "per_cell_geometry.hpp"
#include "viewport_renderer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <utility>

namespace mesh_tools::viewer
{

namespace
{

Eigen::Vector3f vec(const std::array<float, 3>& p)
{
    return {p[0], p[1], p[2]};
}

// Smaller jobs than this stay on one thread: a headset's software needs the others.
constexpr size_t units_per_thread = 250'000;

// Triangles whose distances differ by less than about an edge stay in the order of the mesh, from this number
// of triangles on: neighbors are drawn together then, which saves the GPU up to a third of the time. In such a
// fine mesh nobody sees which of two surfaces is in front if they are that close together.
constexpr size_t fine_mesh = 150'000;

// Calls fn(range, begin, end) in parallel for pieces of `ranges`, which cover [0, n) one after the other (`first`,
// `count`).
template <typename Range, typename Fn> void for_pieces(const std::vector<Range>& ranges, size_t n, Fn&& fn)
{
    parallel::for_chunks(
        n,
        [&](size_t begin, size_t end, size_t) {
            auto range = std::upper_bound(ranges.begin(), ranges.end(), begin,
                                          [](size_t i, const Range& r) { return i < size_t(r.first) + r.count; });
            for (; begin < end; ++range)
            {
                const size_t piece_end = std::min(end, size_t(range->first) + range->count);
                fn(*range, begin, piece_end);
                begin = piece_end;
            }
        },
        units_per_thread);
}

} // namespace

SurfaceSorter::SurfaceSorter(std::span<const TransparentSurface> surfaces)
    : m_surfaces(surfaces.begin(), surfaces.end())
{
    const auto part = [&](uint32_t object, uint32_t block) -> Part& {
        if (m_parts.empty() || m_parts.back().object != object || m_parts.back().block != block)
        {
            m_parts.push_back({.object = object, .block = block, .first = uint32_t(m_centers.size())});
        }
        return m_parts.back();
    };
    for (uint32_t object = 0; object < m_surfaces.size(); ++object)
    {
        const TransparentSurface& surface = m_surfaces[object];
        const std::span<const uint8_t> visible = surface.visible_blocks;
        if (const auto* cells = dynamic_cast<const PerCellGeometry*>(surface.faces.get()))
        {
            for (uint32_t b = 0; b < cells->blocks().size(); ++b)
            {
                const PerCellBlock& block = cells->blocks()[b];
                if (!block.drawn || block.triangles_per_cell == 0 || block.num_cells == 0 || !block_shown(visible, b))
                {
                    continue;
                }
                Part& p = part(object, b);
                p.count = block.num_cells;
                p.indices_per_unit = 3 * block.triangles_per_cell;
                p.cells = cells;
                for (uint32_t place = 0; place < block.num_cells; ++place)
                {
                    const size_t cell = block.first_cell + cells->draw_order()[block.first_cell + place];
                    const float* c = cells->centers().data() + 3 * cell;
                    m_centers.emplace_back(c[0], c[1], c[2]);
                }
            }
        }
        else if (const auto* mesh = dynamic_cast<const MeshGeometry*>(surface.faces.get()); mesh && surface.gap)
        {
            const std::vector<BlockRange> all{{.index_count = uint32_t(mesh->surface_indices.size())}};
            const std::vector<BlockRange>& blocks = mesh->blocks.empty() ? all : mesh->blocks;
            for (uint32_t b = 0; b < blocks.size(); ++b)
            {
                if (blocks[b].index_count == 0 || !block_shown(visible, b))
                {
                    continue;
                }
                part(object, 0).count += blocks[b].index_count / 3; // (the vertices know their block's color)
                m_corners.resize(3 * m_centers.size());
                m_towards.resize(m_centers.size());
                for (uint32_t i = blocks[b].first_index; i + 2 < blocks[b].first_index + blocks[b].index_count; i += 3)
                {
                    const uint32_t* corner = mesh->surface_indices.data() + i;
                    const std::vector<SurfaceVertex>& v = mesh->surface_vertices;
                    m_corners.insert(m_corners.end(), corner, corner + 3);
                    m_centers.push_back(
                        (vec(v[corner[0]].position) + vec(v[corner[1]].position) + vec(v[corner[2]].position)) / 3.0f);
                    m_towards.push_back(vec(v[corner[0]].center));
                }
            }
        }
        else if (mesh)
        {
            const DisplaySurface& display = mesh->display;
            for (const DrawChunk& chunk : display.chunks)
            {
                if (chunk.count == 0 || !block_shown(visible, chunk.block))
                {
                    continue;
                }
                part(object, surface.block_colors ? chunk.block : 0).count += chunk.count / 3;
                m_corners.resize(3 * m_centers.size());
                for (uint32_t i = chunk.first; i + 2 < chunk.first + chunk.count; i += 3)
                {
                    Eigen::Vector3f sum = Eigen::Vector3f::Zero();
                    for (uint32_t k = 0; k < 3; ++k)
                    {
                        const uint32_t v = uint32_t(chunk.vertex_offset) + display.indices[i + k];
                        m_corners.push_back(v); // (the first one stays the first: it has the face's normal)
                        sum += vec(display.vertices[v].position);
                    }
                    m_centers.push_back(sum / 3.0f);
                }
            }
        }
    }
    m_corners.resize(3 * m_centers.size());
    if (!m_towards.empty())
    {
        m_towards.resize(m_centers.size(), Eigen::Vector3f::Zero());
    }
    m_part_of.resize(m_centers.size());
    size_t indices = 0;
    for (uint32_t p = 0; p < m_parts.size(); ++p)
    {
        const Part& part = m_parts[p];
        std::fill_n(m_part_of.begin() + part.first, part.count, p);
        indices += size_t(part.count) * part.indices_per_unit;
        if (!m_towards.empty() && !(m_surfaces[part.object].gap && !part.cells)) // (nothing shrinks)
        {
            std::copy_n(m_centers.begin() + part.first, part.count, m_towards.begin() + part.first);
        }
    }
    m_indices.resize(indices);
}

uint32_t* SurfaceSorter::write_cell(const Part& part, uint32_t place, const Eigen::Vector3f& eye, float shrink,
                                    uint32_t* out) const
{
    const PerCellBlock& block = part.cells->blocks()[part.block];
    const uint32_t first = place * part.indices_per_unit;
    if (block.dim != 3) // flat: nothing of it is behind another part of it
    {
        std::iota(out, out + part.indices_per_unit, first);
        return out + part.indices_per_unit;
    }
    const uint32_t cell = part.cells->draw_order()[block.first_cell + place];
    const uint32_t* nodes =
        part.cells->connectivity().data() + block.first_connectivity + size_t(cell) * block.nodes_per_cell;
    const Eigen::Vector3f center = m_centers[part.first + place];
    uint32_t* back = out;                          // the far side, from the beginning
    uint32_t* front = out + part.indices_per_unit; // the side towards the eye, from the end
    uint32_t next = first;
    for (const proc::FaceLoop& face : block.faces)
    {
        const auto corner = [&](size_t k) {
            const float* p = part.cells->positions().data() + 3 * size_t(nodes[face.nodes[k]]);
            return Eigen::Vector3f(center + shrink * (Eigen::Vector3f(p[0], p[1], p[2]) - center));
        };
        const Eigen::Vector3f a = corner(0), b = corner(1), c = corner(2);
        const Eigen::Vector3f normal =
            face.num_nodes == 4 ? Eigen::Vector3f((c - a).cross(corner(3) - b)) : Eigen::Vector3f((b - a).cross(c - a));
        const uint32_t count = 3u * (face.num_nodes - 2u);
        const bool towards_eye = normal.dot(eye - a) * normal.dot(a - center) > 0.0f;
        front -= towards_eye ? count : 0u;
        std::iota(towards_eye ? front : back, (towards_eye ? front : back) + count, next);
        back += towards_eye ? 0u : count;
        next += count;
    }
    return out + part.indices_per_unit;
}

std::vector<SurfaceDraw> SurfaceSorter::sort(const SurfacePose& pose)
{
    const size_t n = m_centers.size();
    if (n == 0)
    {
        return {};
    }
    std::vector<float>& distance = m_distance;
    std::vector<KeyIndex>& order = m_order;
    distance.resize(n);
    order.resize(n);
    const bool shrinks = !m_towards.empty() && pose.shrink != 1.0f;
    for_pieces(m_parts, n, [&](const Part& part, size_t begin, size_t end) {
        const Eigen::Matrix3f linear = pose.models[part.object].topLeftCorner<3, 3>();
        const Eigen::Vector3f from_eye = pose.models[part.object].topRightCorner<3, 1>() - pose.eye;
        for (size_t u = begin; u < end; ++u)
        {
            const Eigen::Vector3f c =
                shrinks ? Eigen::Vector3f(m_towards[u] + pose.shrink * (m_centers[u] - m_towards[u])) : m_centers[u];
            distance[u] = (linear * c + from_eye).norm();
        }
    });
    float near = std::numeric_limits<float>::max(), far = 0.0f;
    for (const float d : distance)
    {
        near = std::min(near, d); // (NaN: ignored)
        far = d < std::numeric_limits<float>::infinity() ? std::max(far, d) : far;
    }
    constexpr int bits = 22;
    constexpr float last = float((1u << bits) - 1u);
    float steps = far > near ? last / (far - near) : 0.0f; // per unit of length
    if (n >= fine_mesh && std::none_of(m_parts.begin(), m_parts.end(), [](const Part& p) { return p.cells; }))
    {
        float edge = std::numeric_limits<float>::max();
        for (size_t o = 0; o < m_surfaces.size(); ++o)
        {
            const float scale = pose.models[o].topLeftCorner<3, 1>().norm();
            edge = std::min(edge, m_surfaces[o].faces->mean_edge_length() * scale);
        }
        steps = edge > 0.0f ? std::min(steps, 1.0f / edge) : steps;
    }
    for (size_t u = 0; u < n; ++u)
    {
        const float key = (far - distance[u]) * steps;
        order[u] = {key >= 0.0f ? uint32_t(std::min(key, last)) : 0u, uint32_t(u)};
    }
    sort_by_key<bits, 11>(order, m_scratch);

    // Triangles of different objects or blocks cannot be in one draw. If they take turns too often, only
    // slices of a certain depth are in order.
    if (m_parts.size() > 1)
    {
        size_t changes = 0;
        for (size_t i = 1; i < n; ++i)
        {
            changes += m_part_of[order[i].index] != m_part_of[order[i - 1].index];
        }
        if (changes >= max_draws)
        {
            const size_t slices = std::max<size_t>(max_draws / m_parts.size(), 1);
            const size_t size = (n + slices - 1) / slices;
            m_scratch.resize(n);
            std::vector<uint32_t> start(m_parts.size() + 1);
            for (size_t begin = 0; begin < n; begin += size)
            {
                const size_t end = std::min(begin + size, n);
                std::fill(start.begin(), start.end(), 0u);
                for (size_t i = begin; i < end; ++i)
                {
                    ++start[m_part_of[order[i].index] + 1];
                }
                std::partial_sum(start.begin(), start.end(), start.begin());
                for (size_t i = begin; i < end; ++i)
                {
                    m_scratch[begin + start[m_part_of[order[i].index]]++] = order[i];
                }
            }
            order.swap(m_scratch);
        }
    }

    struct Run
    {
        size_t first, count; // in `order`
        size_t first_index;
        uint32_t part;
    };
    std::vector<Run> runs;
    size_t written = 0;
    for (size_t i = 0; i < n;)
    {
        Run run{i, 1, written, m_part_of[order[i].index]};
        while (i + run.count < n && (m_parts.size() == 1 || m_part_of[order[i + run.count].index] == run.part))
        {
            ++run.count;
        }
        i += run.count;
        written += run.count * m_parts[run.part].indices_per_unit;
        runs.push_back(run);
    }
    std::vector<Eigen::Vector3f> eyes; // as the objects see it
    for (const Eigen::Matrix4f& model : pose.models)
    {
        eyes.push_back(Eigen::Affine3f(model).inverse() * pose.eye);
    }
    for_pieces(runs, n, [&](const Run& run, size_t begin, size_t end) {
        const Part& part = m_parts[run.part];
        uint32_t* out = m_indices.data() + run.first_index + (begin - run.first) * part.indices_per_unit;
        for (size_t i = begin; i < end; ++i)
        {
            const uint32_t unit = order[i].index;
            out = part.cells ? write_cell(part, unit - part.first, eyes[part.object], pose.shrink, out)
                             : std::copy_n(m_corners.data() + 3 * size_t(unit), 3, out);
        }
    });
    std::vector<SurfaceDraw> draws;
    for (const Run& run : runs)
    {
        const Part& part = m_parts[run.part];
        draws.push_back(
            {part.object, part.block, uint32_t(run.first_index), uint32_t(run.count * part.indices_per_unit)});
    }
    return draws;
}

SurfaceOrder::~SurfaceOrder()
{
    if (m_next.valid())
    {
        m_next.wait();
    }
}

void SurfaceOrder::start(const SurfacePose& pose)
{
    // A buffer that no picture needs: neither this one nor the one before, which the GPU may still be drawing.
    size_t size = 0;
    for (const TransparentSurface& s : m_surfaces)
    {
        size += 3 * sizeof(uint32_t) * s.faces->triangle_count();
    }
    size_t free = 0;
    while (free < m_buffers.size() &&
           ((free == m_now.buffer && !m_now.draws.empty()) || m_buffers[free].last_picture + 1 >= m_picture))
    {
        ++free;
    }
    if (free == m_buffers.size())
    {
        m_buffers.emplace_back();
    }
    if (m_buffers[free].buffer.size() < size)
    {
        m_buffers[free].buffer = {};
        m_buffers[free].buffer = Buffer::create_host_visible(m_ctx, size, VK_BUFFER_USAGE_INDEX_BUFFER_BIT);
    }
    m_next = std::async(std::launch::async, [sorter = m_sorter, surfaces = m_surfaces, pose, free,
                                             buffer = &m_buffers[free].buffer]() mutable {
        Order out{sorter ? std::move(sorter) : std::make_shared<SurfaceSorter>(surfaces), std::move(pose), {}, free};
        out.draws = out.sorter->sort(out.pose);
        if (const std::vector<uint32_t>& indices = out.sorter->indices(); !indices.empty())
        {
            buffer->write(indices.data(), indices.size() * sizeof(uint32_t));
        }
        return out;
    });
}

void SurfaceOrder::update(std::span<const DrawItem> items, float shrink, const Eigen::Vector3f& eye, double max_wait_ms,
                          float tolerance)
{
    ++m_picture;
    std::vector<TransparentSurface> surfaces;
    SurfacePose pose{{}, shrink, eye};
    for (const DrawItem& item : items)
    {
        surfaces.push_back({item.faces, !item.cells && shrink != 1.0f, item.color_map == DrawItem::block_colors,
                            std::vector<uint8_t>(item.visible_blocks.begin(), item.visible_blocks.end())});
        pose.models.push_back(item.model.cast<float>());
    }
    if (surfaces != m_surfaces)
    {
        if (m_next.valid())
        {
            m_next.wait();
            m_next = {};
        }
        m_surfaces = std::move(surfaces);
        m_sorter = nullptr;
        m_now = {};
        size_t triangles = 0;
        m_sortable = true;
        for (const TransparentSurface& s : m_surfaces)
        {
            m_sortable = m_sortable && s.faces;
            triangles += s.faces ? s.faces->triangle_count() : 0;
        }
        m_sortable = m_sortable && triangles > 0 && triangles <= max_triangles;
    }
    m_up_to_date = true;
    if (!m_sortable)
    {
        return;
    }

    const auto good_enough = [&](const SurfacePose& p) {
        return p.models == pose.models && p.shrink == pose.shrink && (p.eye - eye).norm() <= tolerance;
    };
    using Clock = std::chrono::steady_clock;
    const Clock::time_point begin = Clock::now();
    try
    {
        for (bool asked = false; !asked && !(m_sorter && good_enough(m_now.pose));)
        {
            if (!m_next.valid())
            {
                start(pose);
                asked = true;
            }
            if (m_sorter && max_wait_ms < wait)
            {
                const std::chrono::duration<double, std::milli> left =
                    std::chrono::duration<double, std::milli>(max_wait_ms) - (Clock::now() - begin);
                if (m_next.wait_for(left) != std::future_status::ready)
                {
                    m_up_to_date = false;
                    break;
                }
            }
            m_now = m_next.get();
            m_sorter = m_now.sorter;
        }
        m_buffers[m_now.buffer].last_picture = m_picture;
    }
    catch (const std::exception& e)
    {
        logging::warning("Transparent surfaces are not drawn from far to near: {}", e.what());
        m_now = {};
        m_sorter = nullptr;
        m_sortable = false;
    }
}

} // namespace mesh_tools::viewer
