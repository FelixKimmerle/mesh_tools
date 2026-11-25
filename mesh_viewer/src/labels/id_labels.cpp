#include "id_labels.hpp"

#include "screen_geometry.hpp"
#include "parallel/parallel.hpp"
#include "picking/ray_picker.hpp"
#include "render/camera.hpp"
#include "render/render_settings.hpp"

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

// Shape proportions, relative to the font size.
constexpr float box_padding = 0.25f;      // around the text of boxes / circles
constexpr float tip_length = 0.45f;       // edge triangles beyond the box, relative to the box height
constexpr float node_share = 0.8f;        // node circle diameter <= this x shortest edge on screen
constexpr float node_share_edges = 0.4f;  // ... when edge labels are on too (they sit between the nodes)
constexpr float edge_share = 0.9f;        // edge label length <= this x edge length on screen
constexpr float edge_share_nodes = 0.55f; // ... when node labels are on too
constexpr float face_share = 0.9f;        // face label half diagonal <= this x face inradius on screen

Eigen::Vector3f transform_point(const Eigen::Matrix4f& m, const Eigen::Vector3f& p)
{
    return (m * p.homogeneous()).head<3>();
}

bool block_visible(const LabelSource& s, uint32_t block)
{
    return block_shown(s.visible_blocks, block);
}

struct SurfaceHit
{
    float t = 0.0f;
    size_t source = 0;
    uint32_t face = 0; // render face
};

// Closest surface hit over all sources (world ray, t = view depth as in RayPicker::pixel_ray).
std::optional<SurfaceHit> closest_surface_hit(std::span<const LabelSource> sources, const proc::spatial::Ray& world_ray,
                                              float shrink)
{
    std::optional<SurfaceHit> best;
    float best_t = world_ray.t_max;
    for (size_t s = 0; s < sources.size(); ++s)
    {
        const LabelSource& src = sources[s];
        if (!src.faces)
            continue;
        proc::spatial::Ray ray = world_ray.transformed(src.model.inverse());
        ray.t_max = best_t;
        if (const auto hit = src.faces->closest_hit(ray, shrink, src.visible_blocks))
        {
            best_t = hit->t;
            best = SurfaceHit{hit->t, s, hit->face};
        }
    }
    return best;
}

// Screen position (request units) of a world point, from the camera frame like
// RayPicker::pixel_ray (no ill-conditioned matrix inverse). nullopt behind the camera.
struct Projector
{
    Eigen::Vector3f position;
    Eigen::Matrix3f to_view; // world -> view rotation
    float tan_half = 1.0f;
    float aspect = 1.0f;
    Eigen::Vector2f viewport;

    std::optional<Eigen::Vector2f> operator()(const Eigen::Vector3f& world) const
    {
        const Eigen::Vector3f v = to_view * (world - position);
        const float depth = -v.z();
        if (depth <= 0.0f)
            return std::nullopt;
        const float x = v.x() / (depth * tan_half * aspect);
        const float y = -v.y() / (depth * tan_half);
        return Eigen::Vector2f((x + 1.0f) * 0.5f * viewport.x() - 0.5f, (y + 1.0f) * 0.5f * viewport.y() - 0.5f);
    }
};

// One label candidate: an entity with its screen geometry. Shared entities seen
// from several faces are merged (the tightest room wins).
struct Candidate
{
    EntityKind kind = EntityKind::Node;
    bool original = true;
    uint32_t id = 0;
    Eigen::Vector2f center;                               // label center on screen
    Eigen::Vector2f direction{1, 0};                      // edge: unit direction on screen
    float room = std::numeric_limits<float>::infinity();  // node: shortest edge, edge: length, face: inradius
    float reach = std::numeric_limits<float>::infinity(); // distance of the entity to the closest lens center
};

// Duplicate detection: one label per entity (per cell copy in the exploded view,
// where every cell shows its own copy of shared faces / edges / nodes).
struct KeyHash
{
    size_t operator()(const std::array<uint64_t, 2>& k) const
    {
        uint64_t h = k[0] * 0x9E3779B97F4A7C15ull;
        h ^= k[1] + 0x632BE59BD9B4E019ull + (h << 6) + (h >> 2);
        return static_cast<size_t>(h);
    }
};

std::array<char, 16> id_text(uint32_t id)
{
    std::array<char, 16> text{};
    const auto r = std::format_to_n(text.data(), text.size() - 1, "{}", id);
    *r.out = '\0';
    return text;
}
// A face to label: render face `face` of label source `source`.
struct FaceRef
{
    uint32_t source;
    uint32_t face;
};

// A candidate that passed the size checks: its font and opacity.
struct Sized
{
    size_t candidate;
    float distance; // to the closest lens center
    float font;
    float alpha;
};

// One compute_id_labels() call, step by step (the numbered steps in id_labels.hpp).
class LabelPass
{
  public:
    explicit LabelPass(const IdLabelRequest& req)
        : m_req(req), m_settings(*req.settings), m_camera(*req.camera),
          m_lens_scope(m_settings.scope == IdLabelSettings::Scope::Lens), m_radius(m_settings.radius * req.ui_scale),
          m_base_font(m_settings.font_size * req.ui_scale),
          m_min_font(std::min(m_settings.min_font_size * req.ui_scale, m_base_font)),
          m_magnification(std::max(m_settings.magnification, 1.0f)),
          m_project{m_camera.position(), m_camera.orientation.conjugate().toRotationMatrix(),
                    std::tan(m_camera.fov_y / 2.0f), req.viewport.x() / req.viewport.y(), req.viewport}
    {
    }

    IdLabelResult run()
    {
        for (const LabelSource& src : m_req.sources)
            if (m_settings.needs_topology() &&
                (!src.topology || (src.faces && src.faces->needs_face_ids() && !src.face_ids)))
                m_result.waiting_for_topology = true;
        m_result.radius = m_radius;

        find_lens_centers();
        if (m_lens_scope && m_centers.empty())
            return std::move(m_result);
        collect_candidates(visible_faces());
        place_labels(size_candidates());
        return std::move(m_result);
    }

  private:
    // ---- 1. Lens centers: the mouse (where it hits the surface) and the pinned points ----

    void find_lens_centers()
    {
        if (m_req.mouse)
        {
            const proc::spatial::Ray ray = RayPicker::pixel_ray(m_camera, *m_req.mouse, m_req.viewport);
            const std::optional<SurfaceHit> hit = closest_surface_hit(m_req.sources, ray, m_req.shrink);
            if (hit)
                m_result.mouse_world = ray.at(hit->t);
            // Off the mesh the mouse still magnifies, but a lens needs a surface below it.
            if (hit || !m_lens_scope)
                m_centers.push_back(*m_req.mouse);
        }
        for (const Eigen::Vector3f& pin : m_req.pins)
            if (const auto p = m_project(pin); p && inside_view(*p))
            {
                m_centers.push_back(*p);
                m_result.pin_screen.push_back(*p);
            }
    }

    // ---- 2. The faces to label ----

    // Faces seen by a grid of rays (also the occlusion test: hidden geometry costs
    // nothing), or with transparent surfaces in lens mode all faces of the cells
    // near the lens centers. Each face once, in a deterministic order.
    std::vector<FaceRef> visible_faces() const
    {
        std::vector<FaceRef> faces;
        std::unordered_set<uint64_t> seen;
        auto add_face = [&](size_t source, uint32_t face) {
            if (seen.insert((uint64_t(source) << 32) | face).second)
                faces.push_back({uint32_t(source), face});
        };
        if (occlusion())
        {
            // Rays are traced in parallel (thousands per frame, independent), their
            // faces added in ray order.
            const std::vector<Eigen::Vector2f> points = ray_grid();
            std::vector<std::optional<SurfaceHit>> hits(points.size());
            parallel::for_each_index(
                points.size(),
                [&](size_t i) {
                    hits[i] = closest_surface_hit(
                        m_req.sources, RayPicker::pixel_ray(m_camera, points[i], m_req.viewport), m_req.shrink);
                },
                64);
            for (const auto& hit : hits)
                if (hit)
                    add_face(hit->source, hit->face);
        }
        else
            for (const Eigen::Vector2f& c : m_centers)
                add_faces_near(c, add_face);
        return faces;
    }

    bool occlusion() const
    {
        return (m_settings.occlusion && !m_req.transparent) || !m_lens_scope;
    }

    // The ray positions (request units): a capped grid over each lens, or over the
    // whole view plus a finer grid around the mouse where labels are magnified.
    std::vector<Eigen::Vector2f> ray_grid() const
    {
        std::vector<Eigen::Vector2f> points;
        // Rays closer than a minimal label would only find faces too small for labels.
        const float min_spacing = std::max(0.75f * m_min_font, 3.0f);
        if (m_lens_scope)
        {
            constexpr float max_rays_per_lens = 2500.0f;
            const float area = 3.14159f * m_radius * m_radius;
            const float spacing = std::max(min_spacing, std::sqrt(area / max_rays_per_lens));
            const int steps = int(std::ceil(m_radius / spacing));
            for (const Eigen::Vector2f& c : m_centers)
                for (int iy = -steps; iy <= steps; ++iy)
                    for (int ix = -steps; ix <= steps; ++ix)
                    {
                        const Eigen::Vector2f offset(float(ix) * spacing, float(iy) * spacing);
                        if (offset.squaredNorm() <= m_radius * m_radius && inside_view(c + offset))
                            points.push_back(c + offset);
                    }
            return points;
        }
        constexpr float max_rays = 2500.0f;
        const float spacing = std::max(min_spacing, std::sqrt(m_req.viewport.prod() / max_rays));
        for (float y = 0.5f * spacing; y < m_req.viewport.y(); y += spacing)
            for (float x = 0.5f * spacing; x < m_req.viewport.x(); x += spacing)
                points.push_back({x, y});
        if (m_req.mouse)
        {
            // At most ~1000 rays: a finer grid than the view's, where labels are magnified.
            const float r = 0.6f * m_radius;
            const float fine = std::max({min_spacing / m_magnification, 3.0f, r * std::sqrt(3.14159f / 1000.0f)});
            for (float y = -r; y <= r; y += fine)
                for (float x = -r; x <= r; x += fine)
                    if (x * x + y * y <= r * r)
                        points.push_back(*m_req.mouse + Eigen::Vector2f(x, y));
        }
        return points;
    }

    // Transparent surfaces: all faces of the cells within the lens radius around the
    // surface point under a lens center (box query, capped; halved until it fits).
    template <typename AddFace> void add_faces_near(const Eigen::Vector2f& center, AddFace&& add_face) const
    {
        constexpr size_t max_groups = 4000;
        const proc::spatial::Ray ray = RayPicker::pixel_ray(m_camera, center, m_req.viewport);
        const auto hit = closest_surface_hit(m_req.sources, ray, m_req.shrink);
        if (!hit)
            return;
        const Eigen::Vector3f world = ray.at(hit->t);
        const float world_per_unit = 2.0f * hit->t * std::tan(m_camera.fov_y / 2.0f) / m_req.viewport.y();
        for (size_t s = 0; s < m_req.sources.size(); ++s)
        {
            const LabelSource& src = m_req.sources[s];
            if (!src.faces)
                continue;
            const float model_scale = src.model.topLeftCorner<3, 3>().colwise().norm().minCoeff();
            const Eigen::Vector3f c_model = transform_point(src.model.inverse(), world);
            std::vector<std::pair<uint32_t, uint32_t>> groups; // face ranges of the cells found
            float r = m_radius * world_per_unit / std::max(model_scale, 1e-12f);
            for (int tries = 0; tries < 8; ++tries, r *= 0.5f)
            {
                groups.clear();
                proc::spatial::Aabb box;
                box.min = c_model - Eigen::Vector3f::Constant(r);
                box.max = c_model + Eigen::Vector3f::Constant(r);
                if (src.faces->query_cells(box, [&](uint32_t first, uint32_t end) {
                        groups.emplace_back(first, end);
                        return groups.size() < max_groups;
                    }))
                    break;
            }
            for (const auto& [first, end] : groups)
                for (uint32_t face = first; face < end; ++face)
                    add_face(s, face);
        }
    }

    // ---- 3. Candidates: the entities of those faces with their room on screen ----

    void collect_candidates(const std::vector<FaceRef>& faces)
    {
        std::vector<Eigen::Vector2f> screen;
        for (const FaceRef& ref : faces)
        {
            const LabelSource& src = m_req.sources[ref.source];
            const FaceGeometry& g = *src.faces;
            const proc::CellRef cell = g.face_cell(ref.face);
            if (!block_visible(src, cell.block))
                continue;
            const FaceGeometry::Loop loop = g.face_loop(ref.face, m_req.shrink);
            if (loop.size < 2 || !project_loop(src, loop, screen))
                continue; // crosses the camera plane: not labeled
            // In the exploded view every cell shows its own copy of shared entities.
            const uint64_t copy = m_req.shrink < 1.0f ? (uint64_t(cell.block) << 36 | cell.cell) : 0;
            const Key key{ref.source, copy};

            if (m_settings.nodes)
                add_nodes(loop, screen, key);
            const proc::MeshTopology* topo = src.topology.get();
            if (!topo || (g.needs_face_ids() && !src.face_ids))
                continue; // ids of edges / faces need the topology
            const uint32_t tf = g.topology_face(ref.face, *topo, src.face_ids.get());
            if (tf == no_id)
                continue;
            if (m_settings.faces)
                add_face(*topo, tf, screen, key);
            if (m_settings.edges)
                add_edges(*topo, tf, loop, screen, key);
        }
    }

    // The face loop on screen; false if a point is behind the camera.
    bool project_loop(const LabelSource& src, const FaceGeometry::Loop& loop, std::vector<Eigen::Vector2f>& screen) const
    {
        screen.assign(loop.size, Eigen::Vector2f::Zero());
        for (uint32_t k = 0; k < loop.size; ++k)
        {
            const auto p = m_project(transform_point(src.model, loop.points[k]));
            if (!p)
                return false;
            screen[k] = *p;
        }
        return true;
    }

    // Where a candidate comes from: label source and cell copy (exploded view).
    struct Key
    {
        size_t source;
        uint64_t copy;
    };

    // The face's nodes; room: the shorter of the two loop edges at the node.
    void add_nodes(const FaceGeometry::Loop& loop, const std::vector<Eigen::Vector2f>& screen, Key key)
    {
        const uint32_t n = loop.size;
        for (uint32_t k = 0; k < n; ++k)
        {
            Candidate c;
            c.kind = EntityKind::Node;
            c.id = loop.nodes[k];
            c.original = true;
            c.center = screen[k];
            c.room = std::min((screen[(k + 1) % n] - screen[k]).norm(), (screen[(k + n - 1) % n] - screen[k]).norm());
            c.reach = lens_distance(c.center);
            add(c, key);
        }
    }

    // The face itself, labeled at the center of its visible part (zoomed in, faces may
    // be larger than the view); room: the distance from there to the visible border.
    void add_face(const proc::MeshTopology& topo, uint32_t tf, const std::vector<Eigen::Vector2f>& screen, Key key)
    {
        const std::vector<Eigen::Vector2f> visible = clip_polygon(screen, m_req.viewport);
        if (visible.size() < 3)
            return;
        Candidate c;
        c.kind = EntityKind::Face;
        c.id = tf;
        c.original = topo.face_is_original(tf);
        c.center = polygon_centroid(visible);
        for (size_t k = 0; k < visible.size(); ++k)
            c.room = std::min(c.room, segment_distance(c.center, visible[k], visible[(k + 1) % visible.size()]));
        c.reach = polygon_reach(screen);
        add(c, key);
    }

    // The face's edges, labeled at the middle of their visible part; room: that length.
    void add_edges(const proc::MeshTopology& topo, uint32_t tf, const FaceGeometry::Loop& loop,
                   const std::vector<Eigen::Vector2f>& screen, Key key)
    {
        for (uint32_t e : topo.face_edges(tf))
        {
            if (e == no_id)
                continue;
            const auto [a, b] = topo.edge_nodes(e);
            std::optional<Eigen::Vector2f> pa, pb;
            for (uint32_t k = 0; k < loop.size; ++k)
            {
                if (loop.nodes[k] == a)
                    pa = screen[k];
                if (loop.nodes[k] == b)
                    pb = screen[k];
            }
            if (!pa || !pb)
                continue;
            const float length = (*pb - *pa).norm();
            if (length <= 0.0f)
                continue;
            Eigen::Vector2f va = *pa, vb = *pb;
            if (!clip_segment(va, vb, m_req.viewport))
                continue;
            Candidate c;
            c.kind = EntityKind::Edge;
            c.id = e;
            c.original = topo.edge_is_original(e);
            c.reach = segment_reach(*pa, *pb);
            c.direction = (*pb - *pa) / length;
            c.center = 0.5f * (va + vb);
            c.room = (vb - va).norm();
            add(c, key);
        }
    }

    // Adds a candidate, or tightens the room of the same entity seen from another face.
    void add(const Candidate& c, Key key)
    {
        const std::array<uint64_t, 2> k{(uint64_t(c.kind) << 60) | (uint64_t(key.source) << 44) | key.copy, c.id};
        const auto [it, inserted] = m_index.emplace(k, m_candidates.size());
        if (inserted)
            m_candidates.push_back(c);
        else
        {
            m_candidates[it->second].room = std::min(m_candidates[it->second].room, c.room);
            m_candidates[it->second].reach = std::min(m_candidates[it->second].reach, c.reach);
        }
    }

    // ---- 4. Fonts ----

    // The largest font that fits the entity (capped at the normal size), scaled by
    // the lens: magnified at a lens center, shrinking smoothly towards the lens
    // border. The readability limit shrinks with it, so a label that is readable at
    // normal size stays visible and just gets smaller towards the border. Sorted by
    // priority: closest to a lens center first; nodes count as closer than edges,
    // edges as closer than faces (the finer entities win the room around the cursor).
    std::vector<Sized> size_candidates() const
    {
        std::vector<Sized> sized;
        sized.reserve(m_candidates.size());
        const float border_scale = m_lens_scope ? std::clamp(m_settings.border_scale, 0.1f, 1.0f) : 1.0f;
        // Without a cutoff the magnification still falls off around the mouse.
        const float falloff = m_lens_scope ? m_radius : 0.6f * m_radius;
        for (size_t i = 0; i < m_candidates.size(); ++i)
        {
            const Candidate& c = m_candidates[i];
            if (!inside_view(c.center))
                continue;
            const float d = c.reach;
            if (m_lens_scope && d > m_radius)
                continue;
            const float fit = fitting_font(c);
            const float t = std::isfinite(d) ? smoothstep01(d / falloff) : 1.0f; // 0 at a lens center, 1 at the border
            const float scale = m_magnification + (border_scale - m_magnification) * t;
            const float limit = m_min_font * (1.0f + (border_scale - 1.0f) * t);
            const float font = std::min(fit, m_base_font) * scale;
            if (font < limit)
                continue; // not readable here
            // A short fade at the cutoff, so labels do not pop.
            const float alpha = m_lens_scope ? smoothstep01((m_radius - d) / (0.08f * m_radius)) : 1.0f;
            sized.push_back({i, d, font, alpha});
        }
        auto priority = [&](const Sized& s) {
            constexpr float weight[] = {0.5f, 0.8f, 1.0f, 1.0f}; // Node, Edge, Face, Element
            return s.distance * weight[size_t(m_candidates[s.candidate].kind)];
        };
        std::sort(sized.begin(), sized.end(), [&](const Sized& a, const Sized& b) {
            const float pa = priority(a), pb = priority(b);
            if (pa != pb)
                return pa < pb;
            return m_candidates[a.candidate].kind < m_candidates[b.candidate].kind;
        });
        if (!m_lens_scope && !m_req.mouse)
            std::stable_sort(sized.begin(), sized.end(), [](const Sized& a, const Sized& b) { return a.font > b.font; });
        return sized;
    }

    // The font size at which the label's shape just fits the room of its entity
    // (the share of the room depends on which other levels are labeled too).
    float fitting_font(const Candidate& c) const
    {
        const float chars = float(std::strlen(id_text(c.id).data()));
        const float text_w = chars * m_req.glyph_width, text_h = m_req.glyph_height; // at font size 1
        float shape = 0.0f, room = 0.0f; // shape size at font size 1, and the room it gets
        switch (c.kind)
        {
        case EntityKind::Node:
            shape = std::hypot(text_w, text_h) + 2.0f * box_padding; // circle diameter
            room = c.room * (m_settings.edges ? node_share_edges : node_share);
            break;
        case EntityKind::Edge: {
            const float hw = 0.5f * text_w + box_padding, hh = 0.5f * text_h + box_padding;
            const float tip = tip_length * 2.0f * hh;
            if (m_settings.edge_aligned)
                shape = 2.0f * (hw + tip); // along the edge
            else
            {
                const float exit = std::min(std::abs(c.direction.x()) > 1e-6f ? hw / std::abs(c.direction.x()) : 1e30f,
                                            std::abs(c.direction.y()) > 1e-6f ? hh / std::abs(c.direction.y()) : 1e30f);
                shape = 2.0f * (exit + tip); // tip to tip
            }
            room = c.room * (m_settings.nodes ? edge_share_nodes : edge_share);
            break;
        }
        case EntityKind::Face:
        case EntityKind::Element:
            shape = std::hypot(0.5f * text_w + box_padding, 0.5f * text_h + box_padding); // half diagonal
            room = c.room * face_share;
            break;
        }
        return shape > 0.0f ? room / shape : 0.0f;
    }

    // ---- 5. Layout: labels stay on their entity; one that overlaps placed labels is dropped ----

    void place_labels(const std::vector<Sized>& sized)
    {
        const size_t max_labels = static_cast<size_t>(std::max(m_settings.max_labels, 1));
        std::vector<Obb> placed;
        auto overlaps = [&](const Obb& r) {
            return std::any_of(placed.begin(), placed.end(), [&](const Obb& q) { return intersect(r, q); });
        };
        std::array<Obb, 3> shapes;
        for (const Sized& s : sized)
        {
            if (m_result.labels.size() >= max_labels)
                break;
            const IdLabel label = make_label(m_candidates[s.candidate], s, shapes);
            const size_t num_shapes = label.kind == EntityKind::Edge && !m_settings.edge_aligned ? 3 : 1;
            if (std::any_of(shapes.begin(), shapes.begin() + num_shapes, overlaps))
                continue;
            placed.insert(placed.end(), shapes.begin(), shapes.begin() + num_shapes);
            m_result.labels.push_back(label);
        }
    }

    // The label of a candidate, and the boxes it covers (for overlaps): one, or for an
    // edge label aligned with the screen its box and the bounding boxes of its two
    // triangles.
    IdLabel make_label(const Candidate& c, const Sized& s, std::array<Obb, 3>& shapes) const
    {
        IdLabel label;
        label.kind = c.kind;
        label.original = c.original;
        label.center = c.center;
        label.font = std::max(std::round(s.font), 1.0f);
        label.alpha = s.alpha;
        label.text = id_text(c.id);
        label.text_size = {float(std::strlen(label.text.data())) * m_req.glyph_width * label.font,
                           m_req.glyph_height * label.font};
        const float pad = box_padding * label.font;
        switch (c.kind)
        {
        case EntityKind::Node:
            label.radius = 0.5f * label.text_size.norm() + pad;
            shapes[0] = {c.center, {1.0f, 0.0f}, Eigen::Vector2f::Constant(label.radius)};
            break;
        case EntityKind::Edge:
            if (m_settings.edge_aligned)
                shape_aligned_edge_label(c, label, pad, shapes);
            else
                shape_screen_edge_label(c, label, pad, shapes);
            break;
        case EntityKind::Face:
        case EntityKind::Element:
            label.half_box = 0.5f * label.text_size + Eigen::Vector2f::Constant(pad);
            shapes[0] = {c.center, {1.0f, 0.0f}, label.half_box};
            break;
        }
        return label;
    }

    // Edge label along the edge: box, triangles and text (kept upright).
    static void shape_aligned_edge_label(const Candidate& c, IdLabel& label, float pad, std::array<Obb, 3>& shapes)
    {
        const Eigen::Vector2f half = 0.5f * label.text_size + Eigen::Vector2f::Constant(pad);
        label.half_box = half;
        const float tip_len = tip_length * 2.0f * half.y();
        Eigen::Vector2f u = c.direction;
        if (u.x() < 0.0f || (u.x() == 0.0f && u.y() > 0.0f))
            u = -u;
        const Eigen::Vector2f v(-u.y(), u.x());
        label.axis = u;
        label.box = {c.center - half.x() * u - half.y() * v, c.center + half.x() * u - half.y() * v,
                     c.center + half.x() * u + half.y() * v, c.center - half.x() * u + half.y() * v};
        label.tips[0] = {label.box[1], label.box[2], c.center + (half.x() + tip_len) * u};
        label.tips[1] = {label.box[3], label.box[0], c.center - (half.x() + tip_len) * u};
        shapes[0] = {c.center, u, {half.x() + tip_len, half.y()}};
    }

    // Edge label with a box aligned with the screen; the edge leaves it through the
    // sides it reaches first, on each of those a triangle with its tip on the edge.
    static void shape_screen_edge_label(const Candidate& c, IdLabel& label, float pad, std::array<Obb, 3>& shapes)
    {
        const Eigen::Vector2f half = 0.5f * label.text_size + Eigen::Vector2f::Constant(pad);
        label.half_box = half;
        const float tip_len = tip_length * 2.0f * half.y();
        const Eigen::Vector2f u = c.direction;
        label.box = {c.center + Eigen::Vector2f(-half.x(), -half.y()), c.center + Eigen::Vector2f(half.x(), -half.y()),
                     c.center + Eigen::Vector2f(half.x(), half.y()), c.center + Eigen::Vector2f(-half.x(), half.y())};
        const bool through_sides = std::abs(u.x()) * half.y() >= std::abs(u.y()) * half.x();
        const float exit = through_sides ? half.x() / std::abs(u.x()) : half.y() / std::abs(u.y());
        for (int side = 0; side < 2; ++side)
        {
            const Eigen::Vector2f dir = side == 0 ? u : Eigen::Vector2f(-u);
            std::array<Eigen::Vector2f, 3>& t = label.tips[side];
            if (through_sides)
            {
                const float x = c.center.x() + (dir.x() > 0.0f ? half.x() : -half.x());
                t[0] = {x, c.center.y() - half.y()};
                t[1] = {x, c.center.y() + half.y()};
            }
            else
            {
                const float y = c.center.y() + (dir.y() > 0.0f ? half.y() : -half.y());
                t[0] = {c.center.x() - half.x(), y};
                t[1] = {c.center.x() + half.x(), y};
            }
            t[2] = c.center + (exit + tip_len) * dir;
            // The triangle's bounding box counts for overlaps.
            const Eigen::Vector2f lo = t[0].cwiseMin(t[1]).cwiseMin(t[2]), hi = t[0].cwiseMax(t[1]).cwiseMax(t[2]);
            shapes[1 + side] = {0.5f * (lo + hi), {1.0f, 0.0f}, 0.5f * (hi - lo)};
        }
        shapes[0] = {c.center, {1.0f, 0.0f}, half};
    }

    // ---- Helpers ----

    bool inside_view(const Eigen::Vector2f& p) const
    {
        return p.x() >= 0.0f && p.y() >= 0.0f && p.x() <= m_req.viewport.x() && p.y() <= m_req.viewport.y();
    }

    // Distance to the closest lens center (infinite without any).
    float lens_distance(const Eigen::Vector2f& p) const
    {
        float d = std::numeric_limits<float>::infinity();
        for (const Eigen::Vector2f& c : m_centers)
            d = std::min(d, (p - c).norm());
        return d;
    }

    // Distance of a segment / polygon to the closest lens center (0: a center lies on / in it).
    float segment_reach(const Eigen::Vector2f& a, const Eigen::Vector2f& b) const
    {
        float d = std::numeric_limits<float>::infinity();
        for (const Eigen::Vector2f& c : m_centers)
            d = std::min(d, segment_distance(c, a, b));
        return d;
    }
    float polygon_reach(std::span<const Eigen::Vector2f> p) const
    {
        float d = std::numeric_limits<float>::infinity();
        for (const Eigen::Vector2f& c : m_centers)
        {
            if (inside_polygon(c, p))
                return 0.0f;
            for (size_t k = 0; k < p.size(); ++k)
                d = std::min(d, segment_distance(c, p[k], p[(k + 1) % p.size()]));
        }
        return d;
    }

    const IdLabelRequest& m_req;
    const IdLabelSettings& m_settings;
    const Camera& m_camera;
    const bool m_lens_scope;
    const float m_radius;        // lens radius (request units)
    const float m_base_font;     // normal font size
    const float m_min_font;      // readability limit
    const float m_magnification; // at a lens center
    const Projector m_project;

    IdLabelResult m_result;
    std::vector<Eigen::Vector2f> m_centers; // lens centers on screen
    std::vector<Candidate> m_candidates;
    std::unordered_map<std::array<uint64_t, 2>, size_t, KeyHash> m_index; // entity -> candidate
};

} // namespace

IdLabelResult compute_id_labels(const IdLabelRequest& req)
{
    const auto start = std::chrono::steady_clock::now();
    if (!req.settings || !req.settings->any() || !req.camera || req.viewport.x() < 1.0f || req.viewport.y() < 1.0f)
        return {};
    IdLabelResult result = LabelPass(req).run();
    result.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    return result;
}


bool IdLabelCache::changed(const IdLabelRequest& r)
{
    std::vector<float> numbers;
    std::vector<const void*> pointers;
    std::vector<uint8_t> blocks;
    const Camera& c = *r.camera;
    const IdLabelSettings& s = *r.settings;
    numbers.insert(numbers.end(), {r.mouse ? r.mouse->x() : -1e9f,
                                   r.mouse ? r.mouse->y() : -1e9f,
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
                                   float(s.nodes),
                                   float(s.edges),
                                   float(s.faces),
                                   float(s.scope),
                                   s.radius,
                                   s.font_size,
                                   s.min_font_size,
                                   s.magnification,
                                   s.border_scale,
                                   float(s.edge_aligned),
                                   float(s.max_labels),
                                   float(s.occlusion)});
    for (const Eigen::Vector3f& pin : r.pins)
        numbers.insert(numbers.end(), {pin.x(), pin.y(), pin.z()});
    for (const LabelSource& src : r.sources)
    {
        pointers.insert(pointers.end(), {src.faces.get(), src.topology.get(), src.face_ids.get()});
        numbers.insert(numbers.end(), src.model.data(), src.model.data() + 16);
        blocks.insert(blocks.end(), src.visible_blocks.begin(), src.visible_blocks.end());
        blocks.push_back(0xff);
    }
    if (numbers == m_numbers && pointers == m_pointers && blocks == m_blocks)
        return false;
    m_numbers = std::move(numbers);
    m_pointers = std::move(pointers);
    m_blocks = std::move(blocks);
    return true;
}

} // namespace mesh_tools::viewer
