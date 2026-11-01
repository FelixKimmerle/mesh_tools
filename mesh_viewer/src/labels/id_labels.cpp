#include "id_labels.hpp"

#include "picking/ray_picker.hpp"
#include "render/camera.hpp"
#include "render/render_settings.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <format>
#include <optional>
#include <unordered_set>

namespace mesh_tools::viewer
{

namespace
{

using proc::EntityKind;
using proc::no_id;

Eigen::Vector3f to_vec(const std::array<float, 3>& a)
{
    return {a[0], a[1], a[2]};
}

Eigen::Vector3f transform_point(const Eigen::Matrix4f& m, const Eigen::Vector3f& p)
{
    return (m * p.homogeneous()).head<3>();
}

bool block_visible(const LabelSource& s, uint32_t block)
{
    return block >= s.visible_blocks.size() || s.visible_blocks[block];
}

// Model-space position of a surface vertex with the exploded-view shrink applied
// (exactly like the vertex shader and the ray picker).
Eigen::Vector3f shrunk_vertex(const MeshGeometry& g, uint32_t v, float shrink)
{
    const Eigen::Vector3f c = to_vec(g.surface_vertices[v].center);
    return c + (to_vec(g.surface_vertices[v].position) - c) * shrink;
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
        if (!src.geometry || !src.geometry->bvh)
            continue;
        const MeshGeometry& g = *src.geometry;
        proc::spatial::Ray ray = world_ray.transformed(src.model.inverse());
        ray.t_max = best_t;
        auto test = [&](uint32_t triangle, const proc::spatial::Ray& r) -> std::optional<float> {
            const uint32_t i0 = g.surface_indices[3 * triangle];
            if (!block_visible(src, g.face_cells[g.surface_vertex_face[i0]].block))
                return std::nullopt;
            const auto hit = proc::spatial::intersect_triangle(
                r, shrunk_vertex(g, i0, shrink), shrunk_vertex(g, g.surface_indices[3 * triangle + 1], shrink),
                shrunk_vertex(g, g.surface_indices[3 * triangle + 2], shrink));
            return hit ? std::optional<float>(hit->t) : std::nullopt;
        };
        if (const auto hit = g.bvh->closest_hit(ray, test))
        {
            best_t = hit->t;
            best = SurfaceHit{hit->t, s, g.surface_vertex_face[g.surface_indices[3 * hit->triangle]]};
        }
    }
    return best;
}

// Screen position (request units) and view depth of a world point, from the
// camera frame like RayPicker::pixel_ray (no ill-conditioned matrix inverse).
struct Projected
{
    Eigen::Vector2f screen;
    float depth = 0.0f;
};

struct Projector
{
    Eigen::Vector3f position;
    Eigen::Matrix3f to_view; // world -> view rotation
    float tan_half = 1.0f;
    float aspect = 1.0f;
    Eigen::Vector2f viewport;

    std::optional<Projected> operator()(const Eigen::Vector3f& world) const
    {
        const Eigen::Vector3f v = to_view * (world - position);
        const float depth = -v.z();
        if (depth <= 0.0f)
            return std::nullopt;
        const float x = v.x() / (depth * tan_half * aspect);
        const float y = -v.y() / (depth * tan_half);
        return Projected{{(x + 1.0f) * 0.5f * viewport.x() - 0.5f, (y + 1.0f) * 0.5f * viewport.y() - 0.5f}, depth};
    }
};

struct Candidate
{
    IdLabel label; // text filled in only when placed
    uint32_t id = 0;
    uint32_t element = no_id; // element of the file the entity is (faces / edges), vertex cell (nodes)
    Eigen::Vector3f world;    // anchor
    float depth = 0.0f;
    float distance = 0.0f; // to the cursor on screen
    // Element labels: visible when the first surface hit belongs to this cell.
    size_t source = 0;
    proc::CellRef cell;
};

// Duplicate detection: one label per entity (per cell copy in the exploded view,
// where every cell shows its own copy of shared faces / edges / nodes).
struct KeyHash
{
    size_t operator()(const std::array<uint64_t, 3>& k) const
    {
        uint64_t h = k[0] * 0x9E3779B97F4A7C15ull;
        h ^= k[1] + 0x632BE59BD9B4E019ull + (h << 6) + (h >> 2);
        h ^= k[2] + 0x85EBCA77C2B2AE63ull + (h << 6) + (h >> 2);
        return static_cast<size_t>(h);
    }
};

template <typename... Args> std::array<char, 40> format_text(std::format_string<Args...> fmt, Args&&... args)
{
    std::array<char, 40> text{};
    const auto r = std::format_to_n(text.data(), text.size() - 1, fmt, std::forward<Args>(args)...);
    *r.out = '\0';
    return text;
}

// N<id>[=C<vertex cell>], E<id>=C<element> / e<id>, F<id>=C<element> / f<id>, C<id>.
std::array<char, 40> label_text(EntityKind kind, uint32_t id, uint32_t element)
{
    switch (kind)
    {
    case EntityKind::Node:
        return element != no_id ? format_text("N{}=C{}", id, element) : format_text("N{}", id);
    case EntityKind::Edge:
        return element != no_id ? format_text("E{}=C{}", id, element) : format_text("e{}", id);
    case EntityKind::Face:
        return element != no_id ? format_text("F{}=C{}", id, element) : format_text("f{}", id);
    case EntityKind::Element:
        return format_text("C{}", id);
    }
    return {};
}

} // namespace

IdLabelResult compute_id_labels(const IdLabelRequest& req)
{
    const auto start = std::chrono::steady_clock::now();
    IdLabelResult result;
    const IdLabelSettings& settings = *req.settings;
    if (!settings.any() || !req.camera || req.viewport.x() < 1.0f || req.viewport.y() < 1.0f)
        return result;
    const Camera& camera = *req.camera;
    for (const LabelSource& src : req.sources)
        if (settings.cells && (!src.topology || !src.face_ids))
            result.waiting_for_topology = true;

    const float max_size = settings.max_size * req.ui_scale;
    const float min_size = std::min(settings.min_size * req.ui_scale, max_size);
    const float glyph_w = req.glyph_width, glyph_h = req.glyph_height;

    // 1. Surface point under the cursor: the lens center in 3D, and the hovered cell.
    const proc::spatial::Ray mouse_ray = RayPicker::pixel_ray(camera, req.mouse, req.viewport);
    const auto center_hit = closest_surface_hit(req.sources, mouse_ray, req.shrink);
    if (!center_hit)
        return result;
    const LabelSource& hovered_src = req.sources[center_hit->source];
    const MeshGeometry& hovered_geometry = *hovered_src.geometry;
    const proc::CellRef hovered_cell = hovered_geometry.face_cells[center_hit->face];
    // World size of a pixel at that depth (t is the view depth).
    const float world_per_unit = 2.0f * center_hit->t * std::tan(camera.fov_y / 2.0f) / req.viewport.y();

    const Projector project{camera.position(), camera.orientation.conjugate().toRotationMatrix(),
                            std::tan(camera.fov_y / 2.0f), req.viewport.x() / req.viewport.y(), req.viewport};
    auto world_of = [&](const LabelSource& src, uint32_t v) {
        return transform_point(src.model, shrunk_vertex(*src.geometry, v, req.shrink));
    };

    // 2. Lens radius: the configured one, but at least covering the hovered cell, so
    // zoomed in (cells larger than the lens) its nodes / edges / faces still get labels.
    const auto [hovered_first, hovered_end] = hovered_geometry.faces_of_cell(hovered_cell);
    float hovered_extent = 0.0f;
    for (size_t f = hovered_first; f < hovered_end; ++f)
    {
        const auto [v0, v1] = hovered_geometry.face_vertices(f);
        for (uint32_t v = v0; v < v1; ++v)
            if (const auto p = project(world_of(hovered_src, v)))
                hovered_extent = std::max(hovered_extent, (p->screen - req.mouse).norm());
    }
    const float radius =
        std::min(std::max(settings.radius * req.ui_scale, 1.3f * hovered_extent + max_size), req.viewport.norm());

    // Fish eye: positions are pushed away from the cursor (Sarkar-Brown distortion
    // d' = R (k+1) u / (k u + 1), u = d / R), magnifying the center k+1 times and
    // compressing towards the border, so dense meshes get room for readable labels
    // at the cursor. k adapts to the on-screen element size: no distortion when the
    // elements are large enough for their labels anyway.
    const float model_scale_h = hovered_src.model.topLeftCorner<3, 3>().colwise().norm().maxCoeff();
    const float mean_edge_px =
        std::max(hovered_geometry.mean_edge_length * model_scale_h * req.shrink / world_per_unit, 1e-3f);
    const float wanted_px = 5.0f * glyph_w * max_size; // room for a label of ~4 characters
    const float k = settings.fisheye ? std::clamp(wanted_px / mean_edge_px - 1.0f, 0.0f,
                                                  std::max(settings.max_magnification - 1.0f, 0.0f))
                                     : 0.0f;
    auto fisheye = [&](const Eigen::Vector2f& p) -> Eigen::Vector2f {
        const Eigen::Vector2f d = p - req.mouse;
        const float len = d.norm();
        if (k <= 0.0f || len <= 0.0f)
            return p;
        const float u = std::min(len / radius, 1.0f);
        return req.mouse + d * (radius * (k + 1.0f) * u / (k * u + 1.0f) / len);
    };
    result.magnification = k + 1.0f;
    // Where labels can be placed at all: the local magnification of the fish eye,
    // (k+1) / (k u + 1)^2, must make the elements at least about half a label
    // wide. Candidates further out could only be dropped by the layout, so they
    // are not collected (keeps zoomed out views of dense meshes fast).
    float useful_radius = radius;
    {
        const float q = 0.5f * wanted_px / mean_edge_px;
        if (q > 1.0f)
            useful_radius = k > 0.0f ? radius * std::clamp((std::sqrt((k + 1.0f) / q) - 1.0f) / k, 0.15f, 1.0f)
                                     : radius * std::clamp(1.0f / q, 0.15f, 1.0f);
    }

    // 3. The faces to label. With occlusion: the faces seen by a grid of rays inside
    // the lens (about two rays per element, capped), so hidden geometry (interior
    // cells of the exploded view, back faces) costs nothing and needs no
    // per-label occlusion test. Without (transparent surfaces): all faces of the
    // cells near the lens center (box query, capped). Plus all faces of the hovered
    // cell in any case: its ids are always shown, also on its hidden side.
    struct FaceRef
    {
        uint32_t source;
        uint32_t face;
    };
    std::vector<FaceRef> faces;
    std::unordered_set<uint64_t> face_seen;
    auto add_face = [&](size_t source, uint32_t face) {
        if (face_seen.insert((uint64_t(source) << 32) | face).second)
            faces.push_back({uint32_t(source), face});
    };
    for (size_t f = hovered_first; f < hovered_end; ++f)
        add_face(center_hit->source, uint32_t(f));
    const size_t hovered_faces = faces.size();

    const bool occlusion = settings.occlusion && !req.transparent;
    if (occlusion)
    {
        constexpr float max_rays = 700.0f;
        float spacing = std::clamp(0.5f * mean_edge_px, 4.0f, 48.0f);
        const float area = 3.14159f * useful_radius * useful_radius;
        if (area / (spacing * spacing) > max_rays)
            spacing = std::sqrt(area / max_rays);
        const int steps = int(std::ceil(useful_radius / spacing));
        for (int iy = -steps; iy <= steps; ++iy)
            for (int ix = -steps; ix <= steps; ++ix)
            {
                const Eigen::Vector2f offset(float(ix) * spacing, float(iy) * spacing);
                if (offset.squaredNorm() > useful_radius * useful_radius)
                    continue;
                const auto hit = closest_surface_hit(
                    req.sources, RayPicker::pixel_ray(camera, req.mouse + offset, req.viewport), req.shrink);
                if (hit)
                    add_face(hit->source, hit->face);
            }
    }
    else
    {
        constexpr size_t max_groups = 4000;
        const Eigen::Vector3f center = mouse_ray.at(center_hit->t);
        for (size_t s = 0; s < req.sources.size(); ++s)
        {
            const LabelSource& src = req.sources[s];
            if (!src.geometry || !src.geometry->bvh)
                continue;
            const MeshGeometry& g = *src.geometry;
            const proc::SurfaceBvh& bvh = *g.bvh;
            const float model_scale = src.model.topLeftCorner<3, 3>().colwise().norm().minCoeff();
            const Eigen::Vector3f c_model = transform_point(src.model.inverse(), center);
            std::vector<uint32_t> groups;
            float r = useful_radius * world_per_unit / std::max(model_scale, 1e-12f);
            for (int tries = 0; tries < 8; ++tries, r *= 0.5f)
            {
                groups.clear();
                proc::spatial::Aabb box;
                box.min = c_model - Eigen::Vector3f::Constant(r);
                box.max = c_model + Eigen::Vector3f::Constant(r);
                if (bvh.bvh.query(box, [&](uint32_t group) {
                        groups.push_back(group);
                        return groups.size() < max_groups;
                    }))
                    break;
            }
            for (uint32_t group : groups)
                for (uint32_t tri = bvh.group_first_triangle[group]; tri < bvh.group_first_triangle[group + 1]; ++tri)
                    add_face(s, g.surface_vertex_face[g.surface_indices[3 * tri]]);
        }
    }

    // 4. Candidates: the entities of those faces inside the lens.
    const bool exploded = req.shrink < 1.0f;
    std::vector<Candidate> candidates;
    std::unordered_set<std::array<uint64_t, 3>, KeyHash> seen;
    auto add = [&](bool hovered, EntityKind kind, uint32_t id, uint32_t element, const Eigen::Vector3f& world,
                   size_t source, uint64_t copy, proc::CellRef cell) {
        const auto p = project(world);
        if (!p)
            return;
        const float d = (p->screen - req.mouse).norm();
        if (!hovered && d > useful_radius)
            return;
        if (!seen.insert({(uint64_t(kind) << 56) | (uint64_t(source) << 32) | copy, id, 0}).second)
            return;
        // Big at the cursor, shrinking steeply (w^1.5) towards the lens border,
        // where labels reach the minimum size and fade out.
        const float w = std::max(1.0f - d / radius, 0.0f);
        Candidate c;
        c.label.anchor = p->screen;
        c.label.size = min_size + (max_size - min_size) * w * std::sqrt(w);
        c.label.alpha = hovered ? 1.0f : smoothstep01(w / 0.25f);
        c.label.kind = kind;
        c.label.original = kind == EntityKind::Node || kind == EntityKind::Element || element != no_id;
        c.id = id;
        c.element = element;
        c.world = world;
        c.depth = p->depth;
        c.distance = hovered ? d - 1e6f : d; // the hovered cell's entities first
        c.source = source;
        c.cell = cell;
        candidates.push_back(c);
    };

    for (size_t i = 0; i < faces.size(); ++i)
    {
        const bool hovered = i < hovered_faces;
        const size_t s = faces[i].source;
        const uint32_t f = faces[i].face;
        const LabelSource& src = req.sources[s];
        const MeshGeometry& g = *src.geometry;
        const proc::MeshTopology* topo = src.topology.get();
        const std::vector<uint32_t>* face_ids = src.face_ids.get();
        const proc::CellRef cell = g.face_cells[f];
        if (!block_visible(src, cell.block))
            continue;
        // In the exploded view every cell shows its own copy of shared entities.
        const uint64_t copy = exploded ? (uint64_t(cell.block) << 40 | cell.cell) : 0;
        const auto [v0, v1] = g.face_vertices(f);

        if (settings.nodes)
            for (uint32_t v = v0; v < v1; ++v)
            {
                const uint32_t node = g.surface_vertex_node[v];
                add(hovered, EntityKind::Node, node, topo ? topo->node_element(node) : no_id, world_of(src, v), s, copy,
                    cell);
            }

        if (!settings.cells || !topo || !face_ids)
            continue;
        const uint32_t element = topo->element_id(cell);
        const uint32_t tf = (*face_ids)[f];
        const bool area_element = topo->element_type(element).dim == 2;

        Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
        for (uint32_t v = v0; v < v1; ++v)
            centroid += world_of(src, v);
        centroid /= float(std::max(v1 - v0, 1u));

        if (settings.faces && tf != no_id)
            add(hovered, EntityKind::Face, tf, topo->face_element(tf), centroid, s, copy, cell);
        if (!area_element)
            add(hovered, EntityKind::Element, element, element,
                transform_point(src.model, to_vec(g.surface_vertices[v0].center)), s, copy, cell);
        else if (!settings.faces) // with faces on, the face label names the element already
            add(hovered, EntityKind::Element, element, element, centroid, s, copy, cell);
        if (settings.edges && tf != no_id)
            for (uint32_t e : topo->face_edges(tf))
            {
                if (e == no_id)
                    continue;
                const auto [a, b] = topo->edge_nodes(e);
                std::optional<Eigen::Vector3f> pa, pb;
                for (uint32_t v = v0; v < v1; ++v)
                {
                    if (g.surface_vertex_node[v] == a)
                        pa = world_of(src, v);
                    if (g.surface_vertex_node[v] == b)
                        pb = world_of(src, v);
                }
                if (pa && pb)
                    add(hovered, EntityKind::Edge, e, topo->edge_element(e), 0.5f * (*pa + *pb), s, copy, cell);
            }
    }

    // Hovered cell first, then closest to the cursor; at equal distance the larger entity first.
    std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
        return a.distance != b.distance ? a.distance < b.distance : a.label.kind > b.label.kind;
    });

    // 5. Layout, in that order: a label that overlaps the ones placed already tries a
    // slot next to its spot (above, below, left, right), else it is dropped.
    const size_t max_labels = static_cast<size_t>(std::max(settings.max_labels, 1));
    const size_t max_tries = 16 * max_labels;
    std::vector<Eigen::Vector4f> placed; // x0, y0, x1, y1
    auto overlaps = [&](const Eigen::Vector4f& r) {
        for (const Eigen::Vector4f& q : placed)
            if (r[0] < q[2] && q[0] < r[2] && r[1] < q[3] && q[1] < r[3])
                return true;
        return false;
    };
    size_t tries = 0;
    for (Candidate& c : candidates)
    {
        if (result.labels.size() >= max_labels || ++tries > max_tries)
            break;
        IdLabel& label = c.label;
        label.text = label_text(c.label.kind, c.id, c.element);
        const float pad = std::max(1.0f, label.size * 0.12f);
        const float w = float(std::strlen(label.text.data())) * glyph_w * label.size + 2.0f * pad;
        const float h = glyph_h * label.size + 2.0f * pad;
        const Eigen::Vector2f base = fisheye(label.anchor);
        constexpr float shifts[5][2] = {{0, 0}, {0, -1}, {0, 1}, {-1, 0}, {1, 0}};
        std::optional<Eigen::Vector4f> rect;
        for (const auto& shift : shifts)
        {
            const float x = base.x() + shift[0] * (0.5f * w + 2.0f), y = base.y() + shift[1] * h;
            const Eigen::Vector4f r(x - 0.5f * w, y - 0.5f * h, x + 0.5f * w, y + 0.5f * h);
            if (!overlaps(r))
            {
                rect = r;
                break;
            }
        }
        if (!rect)
            continue;
        placed.push_back(*rect);
        label.position = {0.5f * ((*rect)[0] + (*rect)[2]), 0.5f * ((*rect)[1] + (*rect)[3])};
        label.box = {(*rect)[2] - (*rect)[0], (*rect)[3] - (*rect)[1]};
        label.padding = pad;
        result.labels.push_back(label);
    }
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
    numbers.insert(numbers.end(),
                   {r.mouse.x(),          r.mouse.y(),        r.viewport.x(),   r.viewport.y(),     r.shrink,
                    float(r.transparent), r.ui_scale,         r.glyph_width,    r.glyph_height,     c.target.x(),
                    c.target.y(),         c.target.z(),       c.distance,       c.orientation.w(),  c.orientation.x(),
                    c.orientation.y(),    c.orientation.z(),  c.fov_y,          float(s.nodes),     float(s.cells),
                    float(s.faces),       float(s.edges),     s.radius,         s.max_size,         s.min_size,
                    float(s.max_labels),  float(s.occlusion), float(s.fisheye), s.max_magnification});
    for (const LabelSource& src : r.sources)
    {
        pointers.insert(pointers.end(), {src.geometry.get(), src.topology.get(), src.face_ids.get()});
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
