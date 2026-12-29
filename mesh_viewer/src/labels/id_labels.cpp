#include "id_labels.hpp"

#include "parallel/parallel.hpp"
#include "picking/ray_picker.hpp"
#include "render/camera.hpp"
#include "render/render_settings.hpp"
#include "screen_geometry.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <format>
#include <limits>
#include <span>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace mesh_tools::viewer
{

namespace
{

using proc::EntityKind;
using proc::no_id;

constexpr float box_padding = 0.25f; // around text of boxes / circles, relative to font size
constexpr float tip_length = 0.45f;  // optional edge pointer tips beyond the box, relative to box height

Eigen::Vector3f transform_point(const Eigen::Matrix4f& m, const Eigen::Vector3f& p)
{
    return (m * p.homogeneous()).head<3>();
}

uint32_t num_digits(uint32_t v)
{
    uint32_t n = 1;
    while (v >= 10)
    {
        v /= 10;
        ++n;
    }
    return n;
}

std::array<char, 16> id_text(uint32_t id)
{
    std::array<char, 16> text{};
    const auto r = std::format_to_n(text.data(), text.size() - 1, "{}", id);
    *r.out = '\0';
    return text;
}

struct SurfaceHit
{
    float t = 0.0f;
    size_t source = 0;
    uint32_t face = 0;
};

struct ProjectedPoint
{
    Eigen::Vector2f screen;
    float depth = 0.0f; // positive distance in front of the camera
};

// Projects world points to screen space (request units, y down) + positive view depth.
struct Projector
{
    Projector(const Frustum& frustum, const Eigen::Vector2f& viewport)
        : eye(frustum.eye.cast<float>()), to_view(frustum.orientation.conjugate().toRotationMatrix()),
          center(frustum.center), half(frustum.half), viewport(viewport)
    {
    }

    Eigen::Vector3f eye;
    Eigen::Matrix3f to_view;
    Eigen::Vector2f center; // of the image at depth 1
    Eigen::Vector2f half;
    Eigen::Vector2f viewport;

    std::optional<ProjectedPoint> operator()(const Eigen::Vector3f& world) const
    {
        const Eigen::Vector3f v = to_view * (world - eye);
        const float depth = -v.z();
        if (depth <= 1e-5f)
        {
            return std::nullopt;
        }
        const float x = (v.x() / depth - center.x()) / half.x();
        const float y = (center.y() - v.y() / depth) / half.y();
        return ProjectedPoint{{(x + 1.0f) * 0.5f * viewport.x() - 0.5f, (y + 1.0f) * 0.5f * viewport.y() - 0.5f},
                              depth};
    }
};

// Fast O(1) 2D screen-space occupancy grid for non-overlapping label placement.
class OccupancyGrid
{
  public:
    OccupancyGrid(const Eigen::Vector2f& viewport, float cell_size)
        : m_cell(std::max(cell_size, 8.0f)), m_cols(std::max(1, int(std::ceil(viewport.x() / m_cell)))),
          m_rows(std::max(1, int(std::ceil(viewport.y() / m_cell)))),
          m_cells(static_cast<size_t>(m_cols) * static_cast<size_t>(m_rows))
    {
    }

    bool overlaps(const Obb& box) const
    {
        const auto [x0, y0, x1, y1] = cell_range(box);
        for (int y = y0; y <= y1; ++y)
        {
            const auto& row_offset = static_cast<size_t>(y) * static_cast<size_t>(m_cols);
            for (int x = x0; x <= x1; ++x)
            {
                for (uint32_t idx : m_cells[row_offset + static_cast<size_t>(x)])
                {
                    if (intersect(box, m_boxes[idx]))
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    void insert(const Obb& box)
    {
        const uint32_t idx = static_cast<uint32_t>(m_boxes.size());
        m_boxes.push_back(box);
        const auto [x0, y0, x1, y1] = cell_range(box);
        for (int y = y0; y <= y1; ++y)
        {
            const auto row_offset = static_cast<size_t>(y) * static_cast<size_t>(m_cols);
            for (int x = x0; x <= x1; ++x)
            {
                m_cells[row_offset + static_cast<size_t>(x)].push_back(idx);
            }
        }
    }

  private:
    std::array<int, 4> cell_range(const Obb& box) const
    {
        const Eigen::Vector2f v(-box.axis.y(), box.axis.x());
        const float ex = std::abs(box.axis.x()) * box.half.x() + std::abs(v.x()) * box.half.y();
        const float ey = std::abs(box.axis.y()) * box.half.x() + std::abs(v.y()) * box.half.y();
        const int x0 = std::clamp(int(std::floor((box.center.x() - ex) / m_cell)), 0, m_cols - 1);
        const int y0 = std::clamp(int(std::floor((box.center.y() - ey) / m_cell)), 0, m_rows - 1);
        const int x1 = std::clamp(int(std::floor((box.center.x() + ex) / m_cell)), 0, m_cols - 1);
        const int y1 = std::clamp(int(std::floor((box.center.y() + ey) / m_cell)), 0, m_rows - 1);
        return {x0, y0, x1, y1};
    }

    float m_cell;
    int m_cols;
    int m_rows;
    std::vector<Obb> m_boxes;
    std::vector<std::vector<uint32_t>> m_cells;
};

struct Candidate
{
    EntityKind kind = EntityKind::Node;
    bool original = true;
    bool surface = true;
    uint8_t tier = 2; // 0: selected, 1: hovered surface face, 2: hovered interior / everywhere
    uint32_t id = 0;
    size_t source = 0;
    Eigen::Vector2f center = Eigen::Vector2f::Zero();
    Eigen::Vector2f group_center = Eigen::Vector2f::Zero(); // owning face/element centroid (for outward nudging)
    Eigen::Vector2f direction{1.0f, 0.0f};
    float depth = std::numeric_limits<float>::infinity();
    float room = std::numeric_limits<float>::infinity();
    bool check_occlusion = false;
    uint32_t group = 0; // the selected / hovered element (or face) it labels (selection modes)
};

struct CandidateKey
{
    size_t source = 0;
    uint32_t block = 0;
    uint64_t cell = 0;
    uint32_t id = 0;
    EntityKind kind = EntityKind::Node;

    bool operator==(const CandidateKey&) const = default;
};

struct KeyHash
{
    size_t operator()(const CandidateKey& k) const
    {
        auto mix = [](uint64_t h, uint64_t v) { return h ^ (v + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2)); };
        uint64_t h = mix(0, k.source);
        h = mix(h, (uint64_t(k.block) << 8) | uint64_t(k.kind));
        h = mix(h, k.cell);
        h = mix(h, k.id);
        return static_cast<size_t>(h);
    }
};

std::string format_id_list(const std::vector<std::string>& items, size_t max_show = 12)
{
    std::string out;
    const size_t n = std::min(items.size(), max_show);
    for (size_t i = 0; i < n; ++i)
    {
        if (i > 0)
        {
            out += ", ";
        }
        out += items[i];
    }
    if (items.size() > max_show)
    {
        out += std::format(" (+{} more)", items.size() - max_show);
    }
    return out;
}

class LabelPass
{
  public:
    explicit LabelPass(const IdLabelRequest& req)
        : m_req(req), m_settings(*req.settings), m_camera(*req.camera),
          m_font(std::max(std::round(m_settings.font_size * req.ui_scale), 6.0f)),
          m_project(m_camera.frustum(req.viewport.x() / req.viewport.y()), req.viewport)
    {
        m_inv_models.reserve(req.sources.size());
        for (const LabelSource& src : req.sources)
        {
            m_inv_models.push_back(src.model.inverse());
        }
    }

    IdLabelResult run()
    {
        for (const LabelSource& src : m_req.sources)
        {
            if (m_settings.needs_topology() &&
                (!src.topology || (src.faces && src.faces->needs_face_ids() && !src.face_ids)))
            {
                m_result.waiting_for_topology = true;
            }
        }

        switch (m_settings.scope)
        {
        case IdLabelSettings::Scope::SelectionOnly:
            run_selection(/*include_hover=*/false);
            break;
        case IdLabelSettings::Scope::SelectionAndHover:
            run_selection(/*include_hover=*/true);
            break;
        case IdLabelSettings::Scope::Everywhere:
            run_everywhere();
            break;
        }
        return std::move(m_result);
    }

  private:
    std::optional<SurfaceHit> closest_surface_hit(const proc::spatial::Ray& world_ray) const
    {
        std::optional<SurfaceHit> best;
        float best_t = world_ray.t_max;
        for (size_t s = 0; s < m_req.sources.size(); ++s)
        {
            const LabelSource& src = m_req.sources[s];
            if (!src.faces)
            {
                continue;
            }
            proc::spatial::Ray ray = world_ray.transformed(m_inv_models[s]);
            ray.t_max = best_t;
            if (const auto hit = src.faces->closest_hit(ray, m_req.shrink, src.visible_blocks))
            {
                best_t = hit->t;
                best = SurfaceHit{hit->t, s, hit->face};
            }
        }
        return best;
    }

    size_t find_source(ObjectId obj) const
    {
        for (size_t s = 0; s < m_req.sources.size(); ++s)
        {
            if (m_req.sources[s].object == obj)
            {
                return s;
            }
        }
        return m_req.sources.size();
    }

    bool inside_view(const Eigen::Vector2f& p) const
    {
        // Top 32 px reserved for the viewport toolbar.
        constexpr float toolbar_clearance_px = 32.0f;
        return p.x() >= 0.0f && p.y() >= toolbar_clearance_px && p.x() <= m_req.viewport.x() &&
               p.y() <= m_req.viewport.y();
    }

    // Where magnified label layouts may go: inside the view, below the toolbar, above the
    // inspect card (draw_inspect_card(): its rows, padding and distance to the bottom).
    Eigen::AlignedBox2f layout_area() const
    {
        float bottom = 24.0f;
        if (m_result.inspect && m_req.inspect_line_height > 0.0f)
        {
            const InspectInfo& info = *m_result.inspect;
            const int rows = int(!info.title.empty()) + int(!info.surface_face.empty()) +
                             int(!info.faces_line.empty()) + int(!info.edges_line.empty()) +
                             int(!info.nodes_line.empty());
            const float line = m_req.inspect_line_height;
            bottom = std::max(bottom, 16.0f + float(rows) * (line + 2.0f) + line + 14.0f + 8.0f);
        }
        return {Eigen::Vector2f(24.0f, 48.0f), Eigen::Vector2f(m_req.viewport.x() - 24.0f, m_req.viewport.y() - bottom)};
    }

    bool project_loop(const LabelSource& src, const FaceGeometry::Loop& loop, std::vector<Eigen::Vector2f>& screen,
                      std::vector<float>& depths) const
    {
        screen.clear();
        depths.clear();
        screen.reserve(loop.size);
        depths.reserve(loop.size);
        for (uint32_t k = 0; k < loop.size; ++k)
        {
            const auto p = m_project(transform_point(src.model, loop.points[k]));
            if (!p)
            {
                return false;
            }
            screen.push_back(p->screen);
            depths.push_back(p->depth);
        }
        return true;
    }

    // Adds edge label candidates for all topology edges of `tf` whose endpoints appear in `loop`.
    void add_face_edge_candidates(size_t s, const proc::MeshTopology& topo, uint32_t tf, const FaceGeometry::Loop& loop,
                                  const std::vector<Eigen::Vector2f>& screen, const std::vector<float>& depths,
                                  uint8_t tier, proc::CellRef copy, const Eigen::Vector2f& group_center,
                                  bool check_occlusion, bool filter_short_edges)
    {
        for (uint32_t e : topo.face_edges(tf))
        {
            if (e == no_id)
            {
                continue;
            }
            const auto [a, b] = topo.edge_nodes(e);
            int ia = -1, ib = -1;
            for (uint32_t k = 0; k < loop.size; ++k)
            {
                if (loop.nodes[k] == a)
                {
                    ia = int(k);
                }
                if (loop.nodes[k] == b)
                {
                    ib = int(k);
                }
            }
            if (ia < 0 || ib < 0)
            {
                continue;
            }
            const Eigen::Vector2f diff = screen[ib] - screen[ia];
            const float len = diff.norm();
            if (filter_short_edges && len < 1.0f)
            {
                continue;
            }
            Candidate c;
            c.kind = EntityKind::Edge;
            c.original = topo.edge_is_original(e);
            c.surface = true;
            c.tier = tier;
            c.id = e;
            c.source = s;
            c.center = 0.5f * (screen[ia] + screen[ib]);
            c.group_center = group_center;
            c.direction = len > 1e-4f ? Eigen::Vector2f(diff / len) : Eigen::Vector2f(1.0f, 0.0f);
            c.depth = 0.5f * (depths[ia] + depths[ib]);
            if (filter_short_edges)
            {
                c.room = len;
            }
            c.check_occlusion = check_occlusion;
            add_candidate(c, copy);
        }
    }

    // Local-space (origin-shifted) centroid of `nodes`; optionally fills `local_pts` with each node's local position.
    static Eigen::Vector3f cell_centroid_local(const LabelSource& src, std::span<const int64_t> nodes,
                                               std::vector<Eigen::Vector3f>* local_pts = nullptr)
    {
        Eigen::Vector3f center = Eigen::Vector3f::Zero();
        if (local_pts)
        {
            local_pts->clear();
            local_pts->reserve(nodes.size());
        }
        for (int64_t nid : nodes)
        {
            const size_t base = static_cast<size_t>(nid) * 3;
            const Eigen::Vector3f p(float(src.mesh->points[base] - src.origin.x()),
                                    float(src.mesh->points[base + 1] - src.origin.y()),
                                    float(src.mesh->points[base + 2] - src.origin.z()));
            if (local_pts)
            {
                local_pts->push_back(p);
            }
            center += p;
        }
        return center / float(nodes.size());
    }

    // ---- Mode 1 & 2: Selection and Single-Element Hover ----

    void run_selection(bool include_hover)
    {
        const SelectionItem* primary_cell = nullptr;

        // 1. Selected cells: always label the whole 3D element (matching the X-ray outline).
        for (const SelectionItem& item : m_req.selection)
        {
            if (item.kind != SelectionItem::Kind::Cell)
            {
                continue;
            }
            const size_t s = find_source(item.object);
            if (s >= m_req.sources.size())
            {
                continue;
            }
            primary_cell = &item;
            add_whole_element(s, proc::CellRef{item.block, item.cell}, no_id, /*tier=*/0);
        }

        // 2. Single-ray hover under the mouse cursor.
        bool hovered = false;
        if (include_hover && m_req.mouse)
        {
            const proc::spatial::Ray ray = RayPicker::pixel_ray(m_camera, *m_req.mouse, m_req.viewport);
            if (const auto hit = closest_surface_hit(ray))
            {
                hovered = true;
                const LabelSource& src = m_req.sources[hit->source];
                const proc::CellRef cell = src.faces->face_cell(hit->face);
                const proc::MeshTopology* topo = src.topology.get();
                uint32_t hit_tf = no_id;
                if (topo && (!src.faces->needs_face_ids() || src.face_ids))
                {
                    hit_tf = src.faces->topology_face(hit->face, *topo, src.face_ids.get());
                }

                // Always populate the inspect card distinguishing hit surface face vs owning element.
                m_result.inspect = build_inspect_info("Hover", src, cell, hit->face, hit_tf);

                if (m_settings.hover_target == IdLabelSettings::Target::WholeElement)
                {
                    add_whole_element(hit->source, cell, hit_tf, /*tier=*/1);
                }
                else
                {
                    add_surface_face_only(hit->source, hit->face, cell, hit_tf, /*tier=*/1);
                }
            }
        }

        // If not hovering anything, show the inspect card for the primary selected cell.
        if (!hovered && primary_cell)
        {
            const size_t s = find_source(primary_cell->object);
            if (s < m_req.sources.size())
            {
                m_result.inspect = build_inspect_info(
                    "Selected", m_req.sources[s], proc::CellRef{primary_cell->block, primary_cell->cell}, no_id, no_id);
            }
        }

        place_candidates(/*enforce_fit=*/false);
    }

    // Adds labels for a single hit surface face (e.g. 1 triangle: 1 face, 3 edges, 3 nodes).
    void add_surface_face_only(size_t s, uint32_t render_face, proc::CellRef cell, uint32_t hit_tf, uint8_t tier)
    {
        const LabelSource& src = m_req.sources[s];
        const FaceGeometry::Loop loop = src.faces->face_loop(render_face, m_req.shrink);
        if (loop.size < 2)
        {
            return;
        }
        std::vector<Eigen::Vector2f> screen;
        std::vector<float> depths;
        if (!project_loop(src, loop, screen, depths))
        {
            return;
        }

        const proc::CellRef copy = m_req.shrink < 1.0f ? cell : proc::CellRef{0, 0};
        const Eigen::Vector2f face_center = polygon_centroid(screen);
        const uint32_t group = begin_group();

        // Highlight the hovered surface face edges directly in the 2D overlay.
        for (uint32_t k = 0; k < loop.size; ++k)
        {
            m_result.hover_wireframe.push_back({screen[k], screen[(k + 1) % loop.size], true});
            m_group_edges[group].push_back({screen[k], screen[(k + 1) % loop.size], true});
        }

        if (m_settings.nodes)
        {
            for (uint32_t k = 0; k < loop.size; ++k)
            {
                Candidate c;
                c.kind = EntityKind::Node;
                c.original = true;
                c.surface = true;
                c.tier = tier;
                c.id = loop.nodes[k];
                c.source = s;
                c.center = screen[k];
                c.group_center = face_center;
                c.depth = depths[k];
                add_candidate(c, copy);
            }
        }

        const proc::MeshTopology* topo = src.topology.get();
        if (!topo)
        {
            return;
        }

        if (m_settings.faces && hit_tf != no_id)
        {
            float avg_depth = 0.0f;
            for (uint32_t k = 0; k < loop.size; ++k)
            {
                avg_depth += depths[k];
            }
            Candidate c;
            c.kind = EntityKind::Face;
            c.original = topo->face_is_original(hit_tf);
            c.surface = true;
            c.tier = tier;
            c.id = hit_tf;
            c.source = s;
            c.center = face_center;
            c.group_center = face_center;
            c.depth = avg_depth / float(loop.size);
            add_candidate(c, copy);
        }

        if (m_settings.edges && hit_tf != no_id)
        {
            add_face_edge_candidates(s, *topo, hit_tf, loop, screen, depths, tier, copy, face_center,
                                     /*check_occlusion=*/false, /*filter_short_edges=*/false);
        }

        if (m_settings.elements && src.mesh)
        {
            add_element_centroid_label(s, cell, *topo, uint8_t(tier + 1), copy, face_center);
        }
    }

    // Adds labels for an entire 3D/2D element (e.g. all 4 nodes, 6 edges, 4 faces, and cell ID of a tet),
    // distinguishing outer surface faces/edges from interior ones.
    void add_whole_element(size_t s, proc::CellRef cell, uint32_t hit_tf, uint8_t base_tier)
    {
        const LabelSource& src = m_req.sources[s];
        if (!src.mesh || cell.block >= src.mesh->cell_blocks.size())
        {
            return;
        }
        const auto& block = src.mesh->cell_blocks[cell.block];
        if (cell.cell >= proc::num_cells(block))
        {
            return;
        }
        const std::span<const int64_t> nodes = proc::cell_nodes(block, cell.cell);
        if (nodes.empty())
        {
            return;
        }

        // Compute cell centroid in model space (relative to origin) to apply exact exploded shrink.
        std::vector<Eigen::Vector3f> local_pts;
        const Eigen::Vector3f cell_center = cell_centroid_local(src, nodes, &local_pts);

        std::unordered_map<uint32_t, ProjectedPoint> proj_node;
        for (size_t i = 0; i < nodes.size(); ++i)
        {
            const Eigen::Vector3f shrunk = cell_center + m_req.shrink * (local_pts[i] - cell_center);
            const Eigen::Vector3f w = transform_point(src.model, shrunk);
            const uint32_t u = static_cast<uint32_t>(nodes[i]);
            if (auto p = m_project(w))
            {
                proj_node[u] = *p;
            }
        }

        const proc::CellRef copy = m_req.shrink < 1.0f ? cell : proc::CellRef{0, 0};
        const uint32_t group = begin_group();
        const proc::MeshTopology* topo = src.topology.get();
        const auto elem_screen_opt = m_project(transform_point(src.model, cell_center));
        Eigen::Vector2f elem_screen = elem_screen_opt ? elem_screen_opt->screen : Eigen::Vector2f::Zero();
        if (!elem_screen_opt && !proj_node.empty())
        {
            for (const auto& [u, p] : proj_node)
            {
                elem_screen += p.screen;
            }
            elem_screen /= float(proj_node.size());
        }

        // Determine which nodes/edges belong to outer surface faces (or the hit face).
        std::unordered_set<uint32_t> surface_nodes;
        std::unordered_set<uint32_t> surface_edges;
        if (topo)
        {
            const uint32_t elem = topo->element_id(cell);
            for (uint32_t tf : topo->element_faces(elem))
            {
                const bool is_surf = (tf == hit_tf) || topo->face_volumes(tf).size() <= 1 || topo->face_is_original(tf);
                if (!is_surf)
                {
                    continue;
                }
                for (uint32_t n : topo->face_nodes(tf))
                {
                    surface_nodes.insert(n);
                }
                for (uint32_t e : topo->face_edges(tf))
                {
                    if (e != no_id)
                    {
                        surface_edges.insert(e);
                    }
                }
            }
            // Its edges on screen: the magnified copy (if its labels need one), and the 3D
            // wireframe overlay of a hovered whole element (base_tier == 1).
            for (uint32_t e : topo->element_edges(elem))
            {
                if (e == no_id)
                {
                    continue;
                }
                const auto [a, b] = topo->edge_nodes(e);
                auto ita = proj_node.find(a);
                auto itb = proj_node.find(b);
                if (ita != proj_node.end() && itb != proj_node.end())
                {
                    const bool is_surf =
                        surface_edges.empty() || surface_edges.contains(e) || topo->edge_is_original(e);
                    const OverlayEdge edge{ita->second.screen, itb->second.screen, is_surf};
                    m_group_edges[group].push_back(edge);
                    if (base_tier == 1)
                    {
                        m_result.hover_wireframe.push_back(edge);
                    }
                }
            }
        }

        if (m_settings.nodes)
        {
            for (int64_t nid : nodes)
            {
                const uint32_t u = static_cast<uint32_t>(nid);
                auto it = proj_node.find(u);
                if (it == proj_node.end())
                {
                    continue;
                }
                const bool on_surface = !topo || surface_nodes.empty() || surface_nodes.contains(u);
                Candidate c;
                c.kind = EntityKind::Node;
                c.original = true;
                c.surface = on_surface;
                c.tier = on_surface ? base_tier : uint8_t(base_tier + 1);
                c.id = u;
                c.source = s;
                c.center = it->second.screen;
                c.group_center = elem_screen;
                c.depth = it->second.depth;
                add_candidate(c, copy);
            }
        }

        if (!topo)
        {
            return;
        }
        const uint32_t elem = topo->element_id(cell);

        if (m_settings.elements)
        {
            if (elem_screen_opt)
            {
                Candidate c;
                c.kind = EntityKind::Element;
                c.original = true;
                c.surface = true;
                c.tier = base_tier;
                c.id = elem;
                c.source = s;
                c.center = elem_screen_opt->screen;
                c.group_center = elem_screen;
                c.depth = elem_screen_opt->depth;
                add_candidate(c, copy);
            }
        }

        if (m_settings.faces)
        {
            for (uint32_t tf : topo->element_faces(elem))
            {
                const std::span<const uint32_t> fn = topo->face_nodes(tf);
                Eigen::Vector2f avg_s = Eigen::Vector2f::Zero();
                float avg_d = 0.0f;
                int count = 0;
                for (uint32_t n : fn)
                {
                    auto it = proj_node.find(n);
                    if (it != proj_node.end())
                    {
                        avg_s += it->second.screen;
                        avg_d += it->second.depth;
                        ++count;
                    }
                }
                if (count < 3)
                {
                    continue;
                }
                const bool is_surf = (tf == hit_tf) || topo->face_volumes(tf).size() <= 1 || topo->face_is_original(tf);
                Candidate c;
                c.kind = EntityKind::Face;
                c.original = topo->face_is_original(tf);
                c.surface = is_surf;
                c.tier = (tf == hit_tf || is_surf) ? base_tier : uint8_t(base_tier + 1);
                c.id = tf;
                c.source = s;
                c.center = avg_s / float(count);
                c.group_center = elem_screen;
                c.depth = avg_d / float(count);
                add_candidate(c, copy);
            }
        }

        if (m_settings.edges)
        {
            for (uint32_t e : topo->element_edges(elem))
            {
                if (e == no_id)
                {
                    continue;
                }
                const auto [a, b] = topo->edge_nodes(e);
                auto ita = proj_node.find(a);
                auto itb = proj_node.find(b);
                if (ita == proj_node.end() || itb == proj_node.end())
                {
                    continue;
                }
                const Eigen::Vector2f diff = itb->second.screen - ita->second.screen;
                const float len = diff.norm();
                const bool is_surf = surface_edges.empty() || surface_edges.contains(e) || topo->edge_is_original(e);
                Candidate c;
                c.kind = EntityKind::Edge;
                c.original = topo->edge_is_original(e);
                c.surface = is_surf;
                c.tier = is_surf ? base_tier : uint8_t(base_tier + 1);
                c.id = e;
                c.source = s;
                c.center = 0.5f * (ita->second.screen + itb->second.screen);
                c.group_center = elem_screen;
                c.direction = len > 1e-4f ? Eigen::Vector2f(diff / len) : Eigen::Vector2f(1.0f, 0.0f);
                c.depth = 0.5f * (ita->second.depth + itb->second.depth);
                add_candidate(c, copy);
            }
        }
    }

    void add_element_centroid_label(size_t s, proc::CellRef cell, const proc::MeshTopology& topo, uint8_t tier,
                                    proc::CellRef copy, std::optional<Eigen::Vector2f> group_center = std::nullopt)
    {
        const LabelSource& src = m_req.sources[s];
        if (!src.mesh || cell.block >= src.mesh->cell_blocks.size())
        {
            return;
        }
        const auto& block = src.mesh->cell_blocks[cell.block];
        if (cell.cell >= proc::num_cells(block))
        {
            return;
        }
        const std::span<const int64_t> nodes = proc::cell_nodes(block, cell.cell);
        if (nodes.empty())
        {
            return;
        }
        const Eigen::Vector3f center = cell_centroid_local(src, nodes);
        const Eigen::Vector3f w = transform_point(src.model, center);
        if (auto p = m_project(w))
        {
            Candidate c;
            c.kind = EntityKind::Element;
            c.original = true;
            c.surface = true;
            c.tier = tier;
            c.id = topo.element_id(cell);
            c.source = s;
            c.center = p->screen;
            c.group_center = group_center.value_or(p->screen);
            c.depth = p->depth;
            add_candidate(c, copy);
        }
    }

    InspectInfo build_inspect_info(const char* prefix, const LabelSource& src, proc::CellRef cell, uint32_t render_face,
                                   uint32_t hit_tf) const
    {
        InspectInfo info;
        std::string type_name = "Cell";
        std::vector<std::string> node_strs;
        if (src.mesh && cell.block < src.mesh->cell_blocks.size())
        {
            const auto& blk = src.mesh->cell_blocks[cell.block];
            type_name = blk.element_type.get_friendly_name();
            if (cell.cell < proc::num_cells(blk))
            {
                for (int64_t nid : proc::cell_nodes(blk, cell.cell))
                {
                    node_strs.push_back(std::to_string(nid));
                }
            }
        }

        const proc::MeshTopology* topo = src.topology.get();
        if (topo)
        {
            const uint32_t elem = topo->element_id(cell);
            info.title = std::format("{}: {} #{}  (block {}, cell {})", prefix, type_name, elem, cell.block, cell.cell);

            if (hit_tf != no_id)
            {
                std::vector<std::string> fnodes;
                for (uint32_t n : topo->face_nodes(hit_tf))
                {
                    fnodes.push_back(std::to_string(n));
                }
                const char* fkind = topo->face_volumes(hit_tf).size() <= 1 ? "surface" : "interior";
                info.surface_face = std::format("Hit {} face #{} ({}): nodes [{}]", fkind, hit_tf,
                                                topo->face_type(hit_tf).get_friendly_name(), format_id_list(fnodes));
            }

            const auto efaces = topo->element_faces(elem);
            if (!efaces.empty())
            {
                std::vector<std::string> fstrs;
                fstrs.reserve(efaces.size());
                for (uint32_t f : efaces)
                {
                    const bool is_surf = topo->face_volumes(f).size() <= 1;
                    fstrs.push_back(is_surf ? std::format("{}*", f) : std::to_string(f));
                }
                info.faces_line =
                    std::format("Element faces ({}): {}  (* surface)", efaces.size(), format_id_list(fstrs, 8));
            }

            const auto eedges = topo->element_edges(elem);
            if (!eedges.empty())
            {
                std::vector<std::string> estrs;
                estrs.reserve(eedges.size());
                for (uint32_t e : eedges)
                {
                    estrs.push_back(std::to_string(e));
                }
                info.edges_line = std::format("Element edges ({}): {}", eedges.size(), format_id_list(estrs, 12));
            }
        }
        else
        {
            info.title = std::format("{}: {} (block {}, cell {})", prefix, type_name, cell.block, cell.cell);
            if (render_face != no_id && src.faces)
            {
                const auto loop = src.faces->face_loop(render_face, m_req.shrink);
                std::vector<std::string> fnodes;
                for (uint32_t k = 0; k < loop.size; ++k)
                {
                    fnodes.push_back(std::to_string(loop.nodes[k]));
                }
                info.surface_face = std::format("Hit face: nodes [{}]", format_id_list(fnodes));
            }
        }

        if (!node_strs.empty())
        {
            info.nodes_line = std::format("Element nodes ({}): {}", node_strs.size(), format_id_list(node_strs, 12));
        }
        return info;
    }

    // ---- Mode 3: Camera-Only Everywhere (zoomed-in, zero mouse dependence, no ray grid) ----

    void run_everywhere()
    {
        // Minimum projected face span needed to hold a readable label at fixed m_font.
        const float min_face_span =
            (m_settings.nodes && !m_settings.edges && !m_settings.faces) ? 1.4f * m_font : 2.0f * m_font;

        struct HitFace
        {
            size_t source;
            uint32_t face;
        };
        std::vector<HitFace> visible;

        for (size_t s = 0; s < m_req.sources.size(); ++s)
        {
            const LabelSource& src = m_req.sources[s];
            if (!src.faces)
            {
                continue;
            }
            const size_t nfaces = src.faces->face_count();
            const size_t max_chunks = std::max<size_t>(1, nfaces / 512);
            const size_t num_buckets = std::min<size_t>(parallel::thread_count(), max_chunks);
            std::vector<std::vector<HitFace>> buckets(num_buckets);

            parallel::for_chunks(
                nfaces,
                [&](size_t begin, size_t end, size_t chunk_idx) {
                    auto& local = buckets[chunk_idx];
                    for (size_t f_idx = begin; f_idx < end; ++f_idx)
                    {
                        const uint32_t f = static_cast<uint32_t>(f_idx);
                        const proc::CellRef cell = src.faces->face_cell(f);
                        if (!block_shown(src.visible_blocks, cell.block))
                        {
                            continue;
                        }
                        const FaceGeometry::Loop loop = src.faces->face_loop(f, m_req.shrink);
                        if (loop.size < 2)
                        {
                            continue;
                        }
                        Eigen::Vector2f lo(std::numeric_limits<float>::infinity(),
                                           std::numeric_limits<float>::infinity());
                        Eigen::Vector2f hi(-std::numeric_limits<float>::infinity(),
                                           -std::numeric_limits<float>::infinity());
                        bool ok = true;
                        for (uint32_t k = 0; k < loop.size; ++k)
                        {
                            const auto p = m_project(transform_point(src.model, loop.points[k]));
                            if (!p)
                            {
                                ok = false;
                                break;
                            }
                            lo = lo.cwiseMin(p->screen);
                            hi = hi.cwiseMax(p->screen);
                        }
                        if (!ok)
                        {
                            continue;
                        }
                        // Frustum + screen-size cull: skips 99%+ of faces when zoomed out.
                        if (hi.x() < 0.0f || hi.y() < 0.0f || lo.x() > m_req.viewport.x() ||
                            lo.y() > m_req.viewport.y())
                        {
                            continue;
                        }
                        const Eigen::Vector2f extent = hi - lo;
                        if (std::max(extent.x(), extent.y()) < min_face_span)
                        {
                            continue;
                        }
                        local.push_back({s, f});
                    }
                },
                512);

            // Buckets partition [0, nfaces) monotonically, so concatenation preserves deterministic order!
            for (auto& b : buckets)
            {
                visible.insert(visible.end(), b.begin(), b.end());
            }
        }

        // Cap candidate generation on huge zoomed-in meshes to stay strictly bounded.
        constexpr size_t max_faces_to_expand = 12000;
        const size_t step = visible.size() > max_faces_to_expand ? visible.size() / max_faces_to_expand : 1;

        const bool do_occlusion = m_settings.occlusion && !m_req.transparent;
        std::vector<Eigen::Vector2f> screen;
        std::vector<float> depths;
        std::unordered_set<uint64_t> seen_elements;

        for (size_t idx = 0; idx < visible.size(); idx += step)
        {
            const HitFace hf = visible[idx];
            const LabelSource& src = m_req.sources[hf.source];
            const FaceGeometry& g = *src.faces;
            const proc::CellRef cell = g.face_cell(hf.face);
            const FaceGeometry::Loop loop = g.face_loop(hf.face, m_req.shrink);

            if (!project_loop(src, loop, screen, depths))
            {
                continue;
            }

            const proc::CellRef copy = m_req.shrink < 1.0f ? cell : proc::CellRef{0, 0};

            if (m_settings.nodes)
            {
                for (uint32_t k = 0; k < loop.size; ++k)
                {
                    const float room = std::min((screen[(k + 1) % loop.size] - screen[k]).norm(),
                                                (screen[(k + loop.size - 1) % loop.size] - screen[k]).norm());
                    Candidate c;
                    c.kind = EntityKind::Node;
                    c.original = true;
                    c.surface = true;
                    c.tier = 2;
                    c.id = loop.nodes[k];
                    c.source = hf.source;
                    c.center = screen[k];
                    c.depth = depths[k];
                    c.room = room;
                    c.check_occlusion = do_occlusion;
                    add_candidate(c, copy);
                }
            }

            const proc::MeshTopology* topo = src.topology.get();
            if (!topo || (g.needs_face_ids() && !src.face_ids))
            {
                continue;
            }
            const uint32_t tf = g.topology_face(hf.face, *topo, src.face_ids.get());
            if (tf == no_id)
            {
                continue;
            }

            if (m_settings.faces)
            {
                const Eigen::Vector2f center = polygon_centroid(screen);
                float room = std::numeric_limits<float>::infinity();
                float avg_depth = 0.0f;
                for (uint32_t k = 0; k < loop.size; ++k)
                {
                    room = std::min(room, segment_distance(center, screen[k], screen[(k + 1) % loop.size]));
                    avg_depth += depths[k];
                }
                Candidate c;
                c.kind = EntityKind::Face;
                c.original = topo->face_is_original(tf);
                c.surface = true;
                c.tier = 2;
                c.id = tf;
                c.source = hf.source;
                c.center = center;
                c.depth = avg_depth / float(loop.size);
                c.room = room;
                c.check_occlusion = do_occlusion;
                add_candidate(c, copy);
            }

            if (m_settings.edges)
            {
                add_face_edge_candidates(hf.source, *topo, tf, loop, screen, depths, /*tier=*/2, copy,
                                         Eigen::Vector2f::Zero(), do_occlusion, /*filter_short_edges=*/true);
            }

            if (m_settings.elements && src.mesh)
            {
                const uint32_t elem = topo->element_id(cell);
                const uint64_t ekey = (uint64_t(hf.source) << 32) | elem;
                if (seen_elements.insert(ekey).second)
                {
                    add_element_centroid_label(hf.source, cell, *topo, /*tier=*/2, copy);
                    if (!m_candidates.empty() && m_candidates.back().kind == EntityKind::Element &&
                        m_candidates.back().id == elem)
                    {
                        m_candidates.back().check_occlusion = do_occlusion;
                    }
                }
            }
        }

        place_candidates(/*enforce_fit=*/true);
    }

    // ---- Groups (selection modes): the labels of one element, laid out together ----

    // Starts the group of the next candidates; returns its index.
    uint32_t begin_group()
    {
        m_group = static_cast<uint32_t>(m_group_edges.size());
        m_group_edges.emplace_back();
        m_group_parent.push_back(m_group);
        return m_group;
    }
    uint32_t group_root(uint32_t g)
    {
        while (m_group_parent[g] != g)
        {
            m_group_parent[g] = m_group_parent[m_group_parent[g]];
            g = m_group_parent[g];
        }
        return g;
    }
    void unite_groups(uint32_t a, uint32_t b)
    {
        a = group_root(a);
        b = group_root(b);
        if (a != b)
        {
            m_group_parent[std::max(a, b)] = std::min(a, b);
        }
    }

    // ---- Shared Candidate Merging & O(1) Grid Placement ----

    void add_candidate(const Candidate& c, proc::CellRef copy)
    {
        if (!inside_view(c.center))
        {
            return;
        }
        const CandidateKey k{c.source, copy.block, copy.cell, c.id, c.kind};
        const auto [it, inserted] = m_index.emplace(k, m_candidates.size());
        if (inserted)
        {
            m_candidates.push_back(c);
            m_candidates.back().group = m_group;
        }
        else
        {
            Candidate& prev = m_candidates[it->second];
            if (!m_group_parent.empty())
            {
                unite_groups(prev.group, m_group); // a shared node / edge / face: one layout
            }
            prev.room = std::min(prev.room, c.room);
            prev.surface = prev.surface || c.surface;
            prev.tier = std::min(prev.tier, c.tier);
            if (c.depth < prev.depth)
            {
                prev.depth = c.depth;
                prev.center = c.center;
            }
        }
    }

    bool fits_room(const Candidate& c) const
    {
        if (!std::isfinite(c.room))
        {
            return true;
        }
        const float text_w = float(num_digits(c.id)) * m_req.glyph_width * m_font;
        const float text_h = m_req.glyph_height * m_font;
        switch (c.kind)
        {
        case EntityKind::Node:
            return c.room >= 1.1f * (std::hypot(text_w, text_h) + 2.0f * box_padding * m_font);
        case EntityKind::Edge:
            return c.room >= 1.15f * (text_w + 2.0f * box_padding * m_font);
        case EntityKind::Face:
            return c.room >=
                   0.45f * std::hypot(text_w + 2.0f * box_padding * m_font, text_h + 2.0f * box_padding * m_font);
        case EntityKind::Element:
            return true;
        }
        return true;
    }

    bool is_occluded(const Candidate& c) const
    {
        const float bias = std::max(0.015f * c.depth, 1e-4f);
        if (c.depth <= bias)
        {
            return false;
        }
        proc::spatial::Ray ray = RayPicker::pixel_ray(m_camera, c.center, m_req.viewport);
        ray.t_max = c.depth - bias; // prune everything behind the candidate!
        return closest_surface_hit(ray).has_value();
    }

    void place_candidates(bool enforce_fit)
    {
        std::vector<size_t> order;
        order.reserve(m_candidates.size());
        for (size_t i = 0; i < m_candidates.size(); ++i)
        {
            if (enforce_fit && !fits_room(m_candidates[i]))
            {
                continue;
            }
            order.push_back(i);
        }

        // Strict weak ordering: tier -> (focused rank) -> quantized depth bucket -> kind -> id.
        auto depth_bucket = [](float d) { return static_cast<int64_t>(std::floor(d * 1e4f)); };
        std::sort(order.begin(), order.end(), [&](size_t ia, size_t ib) {
            const Candidate& a = m_candidates[ia];
            const Candidate& b = m_candidates[ib];
            if (a.tier != b.tier)
            {
                return a.tier < b.tier;
            }
            if (a.kind != b.kind && !enforce_fit)
            {
                constexpr int rank[] = {1, 2, 3, 0}; // Node=1, Edge=2, Face=3, Element=0
                if (rank[size_t(a.kind)] != rank[size_t(b.kind)])
                {
                    return rank[size_t(a.kind)] < rank[size_t(b.kind)];
                }
            }
            const int64_t da = depth_bucket(a.depth);
            const int64_t db = depth_bucket(b.depth);
            if (da != db)
            {
                return da < db;
            }
            if (a.kind != b.kind)
            {
                return a.kind < b.kind;
            }
            return a.id < b.id;
        });

        OccupancyGrid grid(m_req.viewport, std::max(m_font * 2.0f, 20.0f));
        // Selected / hovered elements (a few dozen labels): every id stays visible, on a magnified
        // copy of the element when it is too small on screen (place_magnified()). Everywhere mode and
        // large selections: labels that do not fit are left out.
        if (!enforce_fit && !m_group_edges.empty() && order.size() <= 64)
        {
            place_magnified(order, grid);
            return;
        }
        const bool allow_nudge = !enforce_fit && order.size() <= 64;
        size_t fallback_dir_idx = 0;
        const size_t max_labels = static_cast<size_t>(std::max(m_settings.max_labels, 1));
        for (size_t idx : order)
        {
            if (m_result.labels.size() >= max_labels)
            {
                break;
            }
            const Candidate& c = m_candidates[idx];
            Obb box{};
            IdLabel label = make_label(c, c.center, box);
            if (!grid.overlaps(box))
            {
                if (c.check_occlusion && is_occluded(c))
                {
                    continue;
                }
                grid.insert(box);
                m_result.labels.push_back(std::move(label));
                continue;
            }
            if (!allow_nudge)
            {
                continue;
            }
            if (c.check_occlusion && is_occluded(c))
            {
                continue;
            }
            nudge_label(c, c.center, c.group_center, grid, fallback_dir_idx);
        }
    }

    // Lays out the labels of each cluster of selected / hovered elements on a copy of the cluster
    // magnified about its center C: label i at C + s (anchor_i - C) + T. The shape stays the
    // element's (a triangle's node labels form a triangle, edge labels sit on its edges, the
    // element id on its centroid), with s the smallest scale at which none of its labels overlap:
    // exact per pair (their offset s (a_i - a_j) only grows with s, so overlap is an interval
    // [0, s_ij)), so the layout moves continuously while zooming. s = 1 (no copy) whenever the
    // labels fit on the element itself. T keeps the copy inside the view.
    // Clusters: elements sharing a node / edge / face (adjacent selected cells: one patch), and
    // elements whose layouts would overlap (magnified together, like one lens over that area, so
    // their relative positions stay right too). What still collides (two nodes projected onto the
    // same spot) is nudged.
    struct ClusterLayout
    {
        std::vector<size_t> members; // candidates, in priority order
        std::vector<uint32_t> groups;
        Eigen::Vector2f center = Eigen::Vector2f::Zero();
        std::vector<Eigen::Vector2f> offset; // anchor - center, per member
        float scale = 1.0f;
        Eigen::Vector2f shift = Eigen::Vector2f::Zero();
        Eigen::AlignedBox2f bounds; // of its label boxes (with the gap)
        float scale_limit = std::numeric_limits<float>::infinity(); // lowered when copies do not fit side by side
    };

    void layout_cluster(ClusterLayout& L) const
    {
        const Eigen::AlignedBox2f area = layout_area();
        const std::vector<size_t>& m = L.members;

        // Center: the middle of its labels' own anchors, so the copy is centered on the element(s)
        // whatever else was computed (scaling about any point keeps the shape).
        Eigen::AlignedBox2f anchors;
        for (size_t idx : m)
        {
            anchors.extend(m_candidates[idx].center);
        }
        L.center = anchors.center();
        L.offset.resize(m.size());
        float reach_label = 0.0f;
        for (size_t i = 0; i < m.size(); ++i)
        {
            L.offset[i] = m_candidates[m[i]].center - L.center;
            Obb b{};
            make_label(m_candidates[m[i]], m_candidates[m[i]].center, b, true);
            reach_label = std::max(reach_label, b.half.norm());
        }
        // (with a gap between the labels: packed edge to edge they read as one blob)
        const float gap = 0.35f * m_font;
        auto box_at = [&](size_t i, float s, const Eigen::Vector2f& t) {
            Obb b{};
            make_label(m_candidates[m[i]], L.center + s * L.offset[i] + t, b, true);
            b.half.array() += 0.5f * gap;
            return b;
        };

        // Largest scale: the copy inside the view (and a generous size for its labels).
        Eigen::AlignedBox2f rel;
        for (const auto& o : L.offset)
        {
            rel.extend(o);
        }
        const Eigen::Vector2f extent = rel.sizes();
        const Eigen::Vector2f room = area.sizes() - Eigen::Vector2f::Constant(2.0f * reach_label);
        float scale_cap = L.scale_limit; // elements may be sub-pixel: no fixed limit
        for (int d = 0; d < 2; ++d)
        {
            if (extent[d] > 1e-3f)
            {
                scale_cap = std::min(scale_cap, std::max(room[d], 0.0f) / extent[d]);
            }
        }
        const float size_cap = 5.0f * m_font * std::sqrt(float(m.size())) + 4.0f * reach_label;
        if (extent.maxCoeff() > 1e-3f)
        {
            scale_cap = std::min(scale_cap, size_cap / extent.maxCoeff());
        }
        scale_cap = std::max(scale_cap, 1.0f);

        // Smallest scale at which no two labels overlap, leaving out pairs whose anchors are far
        // closer together than the labels' typical spacing (two nodes projected almost onto each
        // other: an edge pointing at the camera; a face and its 2D cell). Separating those would
        // blow the copy up for a few labels; they are nudged instead.
        const float spacing = extent.maxCoeff() / std::sqrt(float(m.size()));
        const float outlier = std::max(0.15f * spacing, 1e-5f); // relative: elements may be sub-pixel
        float scale = 1.0f;
        const Eigen::Vector2f zero = Eigen::Vector2f::Zero();
        for (size_t i = 0; i < m.size(); ++i)
        {
            for (size_t j = i + 1; j < m.size(); ++j)
            {
                if ((L.offset[i] - L.offset[j]).norm() < outlier)
                {
                    continue;
                }
                if (!intersect(box_at(i, 1.0f, zero), box_at(j, 1.0f, zero)))
                {
                    continue;
                }
                if (!intersect(box_at(i, scale, zero), box_at(j, scale, zero)))
                {
                    continue; // already apart at the scale so far
                }
                float lo = scale, hi = scale_cap;
                if (intersect(box_at(i, hi, zero), box_at(j, hi, zero)))
                {
                    scale = scale_cap; // does not fit: as large as it may get
                    continue;
                }
                for (int it = 0; it < 24 && hi - lo > 1e-3f * lo; ++it)
                {
                    const float mid = 0.5f * (lo + hi);
                    (intersect(box_at(i, mid, zero), box_at(j, mid, zero)) ? lo : hi) = mid;
                }
                scale = hi;
            }
        }
        L.scale = scale;

        // Shift that brings the copy into the view.
        Eigen::AlignedBox2f b;
        for (const auto& o : L.offset)
        {
            b.extend(L.center + scale * o);
        }
        const Eigen::Vector2f lo = area.min() + Eigen::Vector2f::Constant(reach_label);
        const Eigen::Vector2f hi = area.max() - Eigen::Vector2f::Constant(reach_label);
        L.shift = Eigen::Vector2f::Zero();
        if (scale > 1.0f)
        {
            for (int d = 0; d < 2; ++d)
            {
                if (b.min()[d] < lo[d])
                {
                    L.shift[d] = lo[d] - b.min()[d];
                }
                else if (b.max()[d] > hi[d])
                {
                    L.shift[d] = hi[d] - b.max()[d];
                }
            }
        }
        L.bounds.setEmpty();
        for (size_t i = 0; i < m.size(); ++i)
        {
            const Obb ob = box_at(i, scale, L.shift);
            const Eigen::Vector2f u = ob.axis, v(-ob.axis.y(), ob.axis.x());
            const Eigen::Vector2f h = (u * ob.half.x()).cwiseAbs() + (v * ob.half.y()).cwiseAbs();
            L.bounds.extend(ob.center - h);
            L.bounds.extend(ob.center + h);
        }
    }

    // Separate copies (disjoint elements) that overlap push each other apart, both by half, along
    // the axis they overlap least on, staying in the view. Copies that are not magnified (labels
    // on their elements) do not move.
    // Returns whether copies still overlap (they do not fit side by side).
    bool separate_clusters(std::vector<ClusterLayout>& clusters) const
    {
        const Eigen::AlignedBox2f area = layout_area();
        const Eigen::Vector2f lo = area.min(), hi = area.max();
        auto movable = [](const ClusterLayout& L) { return L.scale > 1.0f || L.shift.norm() > 0.5f; };
        auto move = [&](ClusterLayout& L, Eigen::Vector2f d) {
            for (int k = 0; k < 2; ++k) // stay in the view
            {
                d[k] = std::clamp(d[k], lo[k] - L.bounds.min()[k], hi[k] - L.bounds.max()[k]);
            }
            L.shift += d;
            L.bounds.translate(d);
        };
        for (int iteration = 0; iteration < 32; ++iteration)
        {
            bool moved = false;
            for (size_t a = 0; a < clusters.size(); ++a)
            {
                for (size_t b = a + 1; b < clusters.size(); ++b)
                {
                    ClusterLayout& A = clusters[a];
                    ClusterLayout& B = clusters[b];
                    if (!A.bounds.intersects(B.bounds) || (!movable(A) && !movable(B)))
                    {
                        continue;
                    }
                    const Eigen::Vector2f overlap =
                        A.bounds.max().cwiseMin(B.bounds.max()) - A.bounds.min().cwiseMax(B.bounds.min());
                    const int axis = overlap.x() < overlap.y() ? 0 : 1;
                    const float side = A.bounds.center()[axis] <= B.bounds.center()[axis] ? -1.0f : 1.0f;
                    Eigen::Vector2f d = Eigen::Vector2f::Zero();
                    d[axis] = side * (overlap[axis] + 2.0f);
                    if (movable(A) && movable(B))
                    {
                        move(A, 0.5f * d);
                        move(B, -0.5f * d);
                    }
                    else if (movable(A))
                    {
                        move(A, d);
                    }
                    else
                    {
                        move(B, -d);
                    }
                    moved = true;
                }
            }
            if (!moved)
            {
                return false;
            }
        }
        for (size_t a = 0; a < clusters.size(); ++a)
        {
            for (size_t b = a + 1; b < clusters.size(); ++b)
            {
                if (clusters[a].bounds.intersects(clusters[b].bounds) &&
                    (movable(clusters[a]) || movable(clusters[b])))
                {
                    return true;
                }
            }
        }
        return false;
    }

    void place_magnified(const std::vector<size_t>& order, OccupancyGrid& grid)
    {
        const size_t max_labels = static_cast<size_t>(std::max(m_settings.max_labels, 1));
        const uint32_t groups = static_cast<uint32_t>(m_group_edges.size());

        // Clusters (union-find over the groups: elements sharing an entity).
        std::vector<ClusterLayout> clusters;
        {
            std::unordered_map<uint32_t, size_t> index; // root -> cluster
            for (size_t idx : order)
            {
                const uint32_t root = group_root(m_candidates[idx].group);
                const auto [it, inserted] = index.try_emplace(root, clusters.size());
                if (inserted)
                {
                    clusters.emplace_back();
                }
                clusters[it->second].members.push_back(idx);
            }
            for (uint32_t g = 0; g < groups; ++g)
            {
                if (const auto it = index.find(group_root(g)); it != index.end())
                {
                    clusters[it->second].groups.push_back(g);
                }
            }
            for (ClusterLayout& L : clusters)
            {
                layout_cluster(L);
            }
        }
        // Copies that do not fit side by side (a small view, many selections) get smaller until
        // they do: a few touching labels read better than a tangle of nudged ones.
        for (int round = 0; round < 10 && separate_clusters(clusters); ++round)
        {
            for (ClusterLayout& L : clusters)
            {
                if (L.scale > 1.0f)
                {
                    L.scale_limit = std::max(1.0f, 0.85f * L.scale);
                }
                layout_cluster(L);
            }
        }

        size_t fallback_dir_idx = 0;
        for (const ClusterLayout& L : clusters)
        {
            const bool magnified = L.scale > 1.0f || L.shift.norm() > 0.5f;
            bool outline = false;
            if (magnified)
            {
                for (uint32_t g : L.groups)
                {
                    for (const OverlayEdge& e : m_group_edges[g])
                    {
                        m_result.magnified_edges.push_back({L.center + L.scale * (e.a - L.center) + L.shift,
                                                            L.center + L.scale * (e.b - L.center) + L.shift,
                                                            e.surface});
                        outline = true;
                    }
                }
            }
            for (size_t i = 0; i < L.members.size(); ++i)
            {
                if (m_result.labels.size() >= max_labels)
                {
                    return;
                }
                const Candidate& c = m_candidates[L.members[i]];
                const Eigen::Vector2f pos = L.center + L.scale * L.offset[i] + L.shift;
                Obb b{};
                IdLabel label = make_label(c, pos, b, true);
                if (grid.overlaps(b))
                {
                    nudge_label(c, pos, L.center + L.shift, grid, fallback_dir_idx);
                    continue;
                }
                grid.insert(b);
                if (magnified)
                {
                    label.anchor = c.center;
                    // Nodes point to where they are; the other labels sit on the outline (without one: all).
                    label.has_leader = c.kind == EntityKind::Node || !outline;
                }
                m_result.labels.push_back(std::move(label));
            }
        }
    }

    // Radially pushes an overlapping label outward from its element/face group center, adding a leader line.
    // `from`: where it would sit (its entity, or its spot on a magnified copy), `group_center`:
    // pushed away from there. The leader line always points to the entity itself.
    void nudge_label(const Candidate& c, const Eigen::Vector2f& from, const Eigen::Vector2f& group_center,
                     OccupancyGrid& grid, size_t& fallback_dir_idx)
    {
        Eigen::Vector2f base_dir = from - group_center;
        const float dlen = base_dir.norm();
        if (dlen > 2.0f)
        {
            base_dir /= dlen;
        }
        else
        {
            const float angle = float(fallback_dir_idx++) * 2.3999632f; // golden angle
            base_dir = {std::cos(angle), std::sin(angle)};
        }

        // Keep nudged labels away from the edges, the top toolbar and the inspect card.
        const Eigen::AlignedBox2f area = layout_area();
        constexpr float angle_offsets[] = {0.0f, 0.35f, -0.35f, 0.70f, -0.70f, 1.10f, -1.10f, 1.57f, -1.57f};
        for (int ring = 1; ring <= 6; ++ring)
        {
            const float dist = float(ring) * (m_font * 2.1f);
            for (float da : angle_offsets)
            {
                const float cs = std::cos(da), sn = std::sin(da);
                const Eigen::Vector2f dir(base_dir.x() * cs - base_dir.y() * sn,
                                          base_dir.x() * sn + base_dir.y() * cs);
                const Eigen::Vector2f pos = from + dir * dist;
                if (!area.contains(pos))
                {
                    continue;
                }
                Obb shifted_box{};
                IdLabel shifted = make_label(c, pos, shifted_box);
                if (!grid.overlaps(shifted_box))
                {
                    shifted.anchor = c.center;
                    shifted.has_leader = true;
                    grid.insert(shifted_box);
                    m_result.labels.push_back(std::move(shifted));
                    return;
                }
            }
        }
    }

    // `on_edge`: pos lies on the edge (itself or its magnified copy): aligned with it if set.
    IdLabel make_label(const Candidate& c, const Eigen::Vector2f& pos, Obb& out_box, bool on_edge = false) const
    {
        IdLabel label;
        label.kind = c.kind;
        label.original = c.original;
        label.surface = c.surface;
        label.center = pos;
        label.anchor = c.center;
        label.font = m_font;
        // Soften back / interior entities of a whole 3D element while keeping them legible.
        label.alpha = c.surface ? 1.0f : 0.78f;
        label.text = id_text(c.id);
        label.text_size = {float(std::strlen(label.text.data())) * m_req.glyph_width * label.font,
                           m_req.glyph_height * label.font};
        const float pad = box_padding * label.font;
        switch (c.kind)
        {
        case EntityKind::Node:
            label.radius = 0.5f * label.text_size.norm() + pad;
            out_box = {pos, {1.0f, 0.0f}, Eigen::Vector2f::Constant(label.radius + 2.0f)};
            break;
        case EntityKind::Edge: {
            const Eigen::Vector2f half = 0.5f * label.text_size + Eigen::Vector2f::Constant(pad);
            label.half_box = half;
            if (m_settings.edge_aligned && (on_edge || (pos - c.center).squaredNorm() < 1.0f))
            {
                const float tip_len = tip_length * 2.0f * half.y();
                Eigen::Vector2f u = c.direction;
                if (u.x() < 0.0f || (u.x() == 0.0f && u.y() > 0.0f))
                {
                    u = -u;
                }
                const Eigen::Vector2f v(-u.y(), u.x());
                label.axis = u;
                label.box = {pos - half.x() * u - half.y() * v, pos + half.x() * u - half.y() * v,
                             pos + half.x() * u + half.y() * v, pos - half.x() * u + half.y() * v};
                label.tips[0] = {label.box[1], label.box[2], pos + (half.x() + tip_len) * u};
                label.tips[1] = {label.box[3], label.box[0], pos - (half.x() + tip_len) * u};
                label.has_tips = true;
                out_box = {pos, u, {half.x() + tip_len + 1.5f, half.y() + 1.5f}};
            }
            else
            {
                label.axis = {1.0f, 0.0f};
                label.box = {pos + Eigen::Vector2f(-half.x(), -half.y()), pos + Eigen::Vector2f(half.x(), -half.y()),
                             pos + Eigen::Vector2f(half.x(), half.y()), pos + Eigen::Vector2f(-half.x(), half.y())};
                label.has_tips = false;
                out_box = {pos, {1.0f, 0.0f}, half + Eigen::Vector2f::Constant(2.0f)};
            }
            break;
        }
        case EntityKind::Face:
        case EntityKind::Element:
            label.half_box = 0.5f * label.text_size + Eigen::Vector2f::Constant(pad);
            out_box = {pos, {1.0f, 0.0f}, label.half_box + Eigen::Vector2f::Constant(2.0f)};
            break;
        }
        return label;
    }

    const IdLabelRequest& m_req;
    const IdLabelSettings& m_settings;
    const Camera& m_camera;
    const float m_font;
    const Projector m_project;

    std::vector<Eigen::Matrix4f> m_inv_models;
    IdLabelResult m_result;
    std::vector<Candidate> m_candidates;
    std::unordered_map<CandidateKey, size_t, KeyHash> m_index;

    // Selection modes: one group per labeled element / face (begin_group()), with its edges on
    // screen (for the magnified copy) and the groups that share an entity with it.
    uint32_t m_group = 0;
    std::vector<std::vector<OverlayEdge>> m_group_edges;
    std::vector<uint32_t> m_group_parent; // union-find: groups sharing entities are laid out together
};

} // namespace

IdLabelResult compute_id_labels(const IdLabelRequest& req)
{
    const auto start = std::chrono::steady_clock::now();
    if (!req.settings || !req.settings->any() || !req.camera || req.viewport.x() < 1.0f || req.viewport.y() < 1.0f)
    {
        return {};
    }
    IdLabelResult result = LabelPass(req).run();
    result.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    return result;
}

bool IdLabelCache::changed(const IdLabelRequest& r)
{
    m_tmp_numbers.clear();
    m_tmp_pointers.clear();
    m_tmp_blocks.clear();
    const Camera& c = *r.camera;
    const IdLabelSettings& s = *r.settings;
    const WindowView window = c.window.value_or(WindowView{.scale = 0.0f}); // 0: no window
    const HeadView head = c.head.value_or(HeadView{.fov_y = 0.0f});         // 0: no head

    // Only SelectionAndHover depends on the mouse cursor; SelectionOnly and Everywhere
    // stay 100% cached while the mouse moves!
    const bool uses_mouse = s.scope == IdLabelSettings::Scope::SelectionAndHover;
    m_tmp_numbers.insert(m_tmp_numbers.end(), {uses_mouse && r.mouse ? r.mouse->x() : -1e9f,
                                               uses_mouse && r.mouse ? r.mouse->y() : -1e9f,
                                               r.viewport.x(),
                                               r.viewport.y(),
                                               r.shrink,
                                               float(r.transparent),
                                               r.ui_scale,
                                               r.glyph_width,
                                               r.glyph_height,
                                               c.target.x(),
                                               c.target.y(),
                                               c.target.z(),
                                               c.distance,
                                               c.orientation.w(),
                                               c.orientation.x(),
                                               c.orientation.y(),
                                               c.orientation.z(),
                                               c.fov_y,
                                               window.eye.x(),
                                               window.eye.y(),
                                               window.eye.z(),
                                               window.depth,
                                               window.scale,
                                               float(head.eye.x()),
                                               float(head.eye.y()),
                                               float(head.eye.z()),
                                               head.orientation.w(),
                                               head.orientation.x(),
                                               head.orientation.y(),
                                               head.orientation.z(),
                                               head.fov_y,
                                               float(s.nodes),
                                               float(s.edges),
                                               float(s.faces),
                                               float(s.elements),
                                               float(s.scope),
                                               float(s.hover_target),
                                               s.font_size,
                                               float(s.edge_aligned),
                                               float(s.max_labels),
                                               float(s.occlusion)});
    for (const LabelSource& src : r.sources)
    {
        m_tmp_pointers.insert(m_tmp_pointers.end(),
                              {src.faces.get(), src.mesh.get(), src.topology.get(), src.face_ids.get()});
        m_tmp_numbers.insert(m_tmp_numbers.end(), src.model.data(), src.model.data() + 16);
        m_tmp_blocks.insert(m_tmp_blocks.end(), src.visible_blocks.begin(), src.visible_blocks.end());
        m_tmp_blocks.push_back(0xff);
    }

    const bool sel_same = m_selection.size() == r.selection.size() &&
                          std::equal(m_selection.begin(), m_selection.end(), r.selection.begin());
    if (sel_same && m_tmp_numbers == m_numbers && m_tmp_pointers == m_pointers && m_tmp_blocks == m_blocks)
    {
        return false;
    }
    m_numbers.swap(m_tmp_numbers);
    m_pointers.swap(m_tmp_pointers);
    m_blocks.swap(m_tmp_blocks);
    m_selection.assign(r.selection.begin(), r.selection.end());
    return true;
}

} // namespace mesh_tools::viewer
