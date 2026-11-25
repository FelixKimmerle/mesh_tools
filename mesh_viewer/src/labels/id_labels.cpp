#include "id_labels.hpp"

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

// Distance of p to the segment ab.
float segment_distance(const Eigen::Vector2f& p, const Eigen::Vector2f& a, const Eigen::Vector2f& b)
{
    const Eigen::Vector2f ab = b - a;
    const float len2 = ab.squaredNorm();
    const float t = len2 > 0.0f ? std::clamp((p - a).dot(ab) / len2, 0.0f, 1.0f) : 0.0f;
    return (a + t * ab - p).norm();
}

// Clips a polygon to the rectangle [0, size] (Sutherland-Hodgman).
std::vector<Eigen::Vector2f> clip_polygon(std::span<const Eigen::Vector2f> polygon, const Eigen::Vector2f& size)
{
    std::vector<Eigen::Vector2f> out(polygon.begin(), polygon.end()), in;
    for (int axis = 0; axis < 2; ++axis)
        for (const float sign : {1.0f, -1.0f})
        {
            // Keep sign * (p[axis] - bound) >= 0 with bound 0 (sign +1) or size (sign -1).
            const float bound = sign > 0.0f ? 0.0f : size[axis];
            in.swap(out);
            out.clear();
            for (size_t i = 0; i < in.size(); ++i)
            {
                const Eigen::Vector2f& a = in[i];
                const Eigen::Vector2f& b = in[(i + 1) % in.size()];
                const float da = sign * (a[axis] - bound), db = sign * (b[axis] - bound);
                if (da >= 0.0f)
                    out.push_back(a);
                if ((da >= 0.0f) != (db >= 0.0f))
                    out.push_back(a + (b - a) * (da / (da - db)));
            }
        }
    return out;
}

// Area centroid of a polygon (vertex average if degenerate).
Eigen::Vector2f polygon_centroid(std::span<const Eigen::Vector2f> p)
{
    float area = 0.0f;
    Eigen::Vector2f c = Eigen::Vector2f::Zero(), mean = Eigen::Vector2f::Zero();
    for (size_t i = 0; i < p.size(); ++i)
    {
        const Eigen::Vector2f& a = p[i];
        const Eigen::Vector2f& b = p[(i + 1) % p.size()];
        const float cross = a.x() * b.y() - b.x() * a.y();
        area += cross;
        c += (a + b) * cross;
        mean += a;
    }
    if (std::abs(area) < 1e-6f)
        return mean / float(std::max<size_t>(p.size(), 1));
    return c / (3.0f * area);
}

bool inside_polygon(const Eigen::Vector2f& q, std::span<const Eigen::Vector2f> p)
{
    bool inside = false;
    for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
        if ((p[i].y() > q.y()) != (p[j].y() > q.y()) &&
            q.x() < (p[j].x() - p[i].x()) * (q.y() - p[i].y()) / (p[j].y() - p[i].y()) + p[i].x())
            inside = !inside;
    return inside;
}

// Clips the segment ab to the rectangle [0, size] (Liang-Barsky); false if outside.
bool clip_segment(Eigen::Vector2f& a, Eigen::Vector2f& b, const Eigen::Vector2f& size)
{
    float t0 = 0.0f, t1 = 1.0f;
    const Eigen::Vector2f d = b - a;
    for (int axis = 0; axis < 2; ++axis)
        for (const auto [p, q] : {std::pair{-d[axis], a[axis]}, std::pair{d[axis], size[axis] - a[axis]}})
        {
            if (p == 0.0f)
            {
                if (q < 0.0f)
                    return false;
                continue;
            }
            const float r = q / p;
            if (p < 0.0f)
                t0 = std::max(t0, r);
            else
                t1 = std::min(t1, r);
            if (t0 > t1)
                return false;
        }
    const Eigen::Vector2f a0 = a;
    a = a0 + t0 * d;
    b = a0 + t1 * d;
    return true;
}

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

// Oriented rectangle: center, unit axis of its x extent, half extents.
struct Obb
{
    Eigen::Vector2f center;
    Eigen::Vector2f axis;
    Eigen::Vector2f half;
};

// Separating axis test of two oriented rectangles.
bool intersect(const Obb& a, const Obb& b)
{
    const Eigen::Vector2f d = b.center - a.center;
    const Eigen::Vector2f av(-a.axis.y(), a.axis.x()), bv(-b.axis.y(), b.axis.x());
    for (const Eigen::Vector2f& n : {a.axis, av, b.axis, bv})
    {
        const float ra = a.half.x() * std::abs(a.axis.dot(n)) + a.half.y() * std::abs(av.dot(n));
        const float rb = b.half.x() * std::abs(b.axis.dot(n)) + b.half.y() * std::abs(bv.dot(n));
        if (std::abs(d.dot(n)) >= ra + rb)
            return false;
    }
    return true;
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
        if (settings.needs_topology() && (!src.topology || !src.face_ids))
            result.waiting_for_topology = true;

    const bool lens_scope = settings.scope == IdLabelSettings::Scope::Lens;
    const float radius = settings.radius * req.ui_scale;
    const float base_font = settings.font_size * req.ui_scale;
    const float min_font = std::min(settings.min_font_size * req.ui_scale, base_font);
    const float magnification = std::max(settings.magnification, 1.0f);
    const float gw = req.glyph_width, gh = req.glyph_height;
    result.radius = radius;

    const Projector project{camera.position(), camera.orientation.conjugate().toRotationMatrix(),
                            std::tan(camera.fov_y / 2.0f), req.viewport.x() / req.viewport.y(), req.viewport};
    auto world_of = [&](const LabelSource& src, uint32_t v) {
        return transform_point(src.model, shrunk_vertex(*src.geometry, v, req.shrink));
    };
    auto inside_view = [&](const Eigen::Vector2f& p) {
        return p.x() >= 0.0f && p.y() >= 0.0f && p.x() <= req.viewport.x() && p.y() <= req.viewport.y();
    };

    // 1. Lens centers: the mouse (where it hits the surface) and the pinned points.
    std::vector<Eigen::Vector2f> centers;
    std::optional<SurfaceHit> mouse_hit;
    if (req.mouse)
    {
        const proc::spatial::Ray ray = RayPicker::pixel_ray(camera, *req.mouse, req.viewport);
        mouse_hit = closest_surface_hit(req.sources, ray, req.shrink);
        if (mouse_hit)
            result.mouse_world = ray.at(mouse_hit->t);
        // Off the mesh the mouse still magnifies, but a lens needs a surface below it.
        if (mouse_hit || !lens_scope)
            centers.push_back(*req.mouse);
    }
    for (const Eigen::Vector3f& pin : req.pins)
        if (const auto p = project(pin); p && inside_view(*p))
        {
            centers.push_back(*p);
            result.pin_screen.push_back(*p);
        }
    if (lens_scope && centers.empty())
        return result;
    // Distance to the closest lens center (infinite without any).
    auto lens_distance = [&](const Eigen::Vector2f& p) {
        float d = std::numeric_limits<float>::infinity();
        for (const Eigen::Vector2f& c : centers)
            d = std::min(d, (p - c).norm());
        return d;
    };

    // 2. The faces to label.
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
    const bool occlusion = (settings.occlusion && !req.transparent) || !lens_scope;
    // Rays closer than a minimal label would only find faces too small for labels.
    const float min_spacing = std::max(0.75f * min_font, 3.0f);
    // Rays are collected first and traced in parallel (thousands per frame, independent),
    // then their faces are added in ray order (deterministic).
    std::vector<Eigen::Vector2f> ray_points;
    auto shoot = [&](const Eigen::Vector2f& p) { ray_points.push_back(p); };
    if (occlusion && lens_scope)
    {
        // A grid of rays per lens (capped): the faces seen there. Hidden geometry costs nothing.
        constexpr float max_rays_per_lens = 2500.0f;
        const float area = 3.14159f * radius * radius;
        const float spacing = std::max(min_spacing, std::sqrt(area / max_rays_per_lens));
        const int steps = int(std::ceil(radius / spacing));
        for (const Eigen::Vector2f& c : centers)
            for (int iy = -steps; iy <= steps; ++iy)
                for (int ix = -steps; ix <= steps; ++ix)
                {
                    const Eigen::Vector2f offset(float(ix) * spacing, float(iy) * spacing);
                    if (offset.squaredNorm() <= radius * radius && inside_view(c + offset))
                        shoot(c + offset);
                }
    }
    else if (occlusion)
    {
        // The whole view (capped), plus a finer grid around the mouse where labels are magnified.
        constexpr float max_rays = 2500.0f;
        const float spacing = std::max(min_spacing, std::sqrt(req.viewport.prod() / max_rays));
        for (float y = 0.5f * spacing; y < req.viewport.y(); y += spacing)
            for (float x = 0.5f * spacing; x < req.viewport.x(); x += spacing)
                shoot({x, y});
        if (req.mouse)
        {
            // At most ~1000 rays: a finer grid than the view's, where labels are magnified.
            const float r = 0.6f * radius;
            const float fine = std::max({min_spacing / magnification, 3.0f, r * std::sqrt(3.14159f / 1000.0f)});
            for (float y = -r; y <= r; y += fine)
                for (float x = -r; x <= r; x += fine)
                    if (x * x + y * y <= r * r)
                        shoot(*req.mouse + Eigen::Vector2f(x, y));
        }
    }
    if (!ray_points.empty())
    {
        std::vector<std::optional<SurfaceHit>> hits(ray_points.size());
        parallel::for_each_index(
            ray_points.size(),
            [&](size_t i) {
                hits[i] = closest_surface_hit(req.sources, RayPicker::pixel_ray(camera, ray_points[i], req.viewport),
                                              req.shrink);
            },
            64);
        for (const auto& hit : hits)
            if (hit)
                add_face(hit->source, hit->face);
    }
    if (!occlusion)
    {
        // Transparent: all faces of the cells near each lens center (box query, capped).
        constexpr size_t max_groups = 4000;
        for (const Eigen::Vector2f& c : centers)
        {
            const proc::spatial::Ray ray = RayPicker::pixel_ray(camera, c, req.viewport);
            const auto hit = closest_surface_hit(req.sources, ray, req.shrink);
            if (!hit)
                continue;
            const Eigen::Vector3f center = ray.at(hit->t);
            const float world_per_unit = 2.0f * hit->t * std::tan(camera.fov_y / 2.0f) / req.viewport.y();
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
                float r = radius * world_per_unit / std::max(model_scale, 1e-12f);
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
                    for (uint32_t tri = bvh.group_first_triangle[group]; tri < bvh.group_first_triangle[group + 1];
                         ++tri)
                        add_face(s, g.surface_vertex_face[g.surface_indices[3 * tri]]);
            }
        }
    }

    // 3. Candidates: the entities of those faces with their room on screen.
    const bool exploded = req.shrink < 1.0f;
    std::vector<Candidate> candidates;
    std::unordered_map<std::array<uint64_t, 2>, size_t, KeyHash> index;
    // Adds a candidate or tightens the room of a known one.
    auto add = [&](EntityKind kind, uint32_t id, size_t source, uint64_t copy, const Candidate& c) {
        const std::array<uint64_t, 2> key{(uint64_t(kind) << 60) | (uint64_t(source) << 44) | copy, id};
        const auto [it, inserted] = index.emplace(key, candidates.size());
        if (inserted)
            candidates.push_back(c);
        else
        {
            candidates[it->second].room = std::min(candidates[it->second].room, c.room);
            candidates[it->second].reach = std::min(candidates[it->second].reach, c.reach);
        }
    };

    // Distance of a segment / polygon to the closest lens center (0: a center lies on / in it).
    auto segment_reach = [&](const Eigen::Vector2f& a, const Eigen::Vector2f& b) {
        float d = std::numeric_limits<float>::infinity();
        for (const Eigen::Vector2f& c : centers)
            d = std::min(d, segment_distance(c, a, b));
        return d;
    };
    auto polygon_reach = [&](std::span<const Eigen::Vector2f> p) {
        float d = std::numeric_limits<float>::infinity();
        for (const Eigen::Vector2f& c : centers)
        {
            if (inside_polygon(c, p))
                return 0.0f;
            for (size_t k = 0; k < p.size(); ++k)
                d = std::min(d, segment_distance(c, p[k], p[(k + 1) % p.size()]));
        }
        return d;
    };

    std::vector<Eigen::Vector2f> screen;
    for (const FaceRef& ref : faces)
    {
        const LabelSource& src = req.sources[ref.source];
        const MeshGeometry& g = *src.geometry;
        const proc::CellRef cell = g.face_cells[ref.face];
        if (!block_visible(src, cell.block))
            continue;
        const proc::MeshTopology* topo = src.topology.get();
        const std::vector<uint32_t>* face_ids = src.face_ids.get();
        // In the exploded view every cell shows its own copy of shared entities.
        const uint64_t copy = exploded ? (uint64_t(cell.block) << 36 | cell.cell) : 0;
        const auto [v0, v1] = g.face_vertices(ref.face);
        const uint32_t n = v1 - v0;
        if (n < 2)
            continue;

        // The face polygon on screen (loop order).
        screen.assign(n, Eigen::Vector2f::Zero());
        bool complete = true;
        for (uint32_t k = 0; k < n; ++k)
        {
            const auto p = project(world_of(src, v0 + k));
            complete = complete && p.has_value();
            if (p)
                screen[k] = *p;
        }
        if (!complete)
            continue; // crosses the camera plane: not labeled

        if (settings.nodes)
            for (uint32_t k = 0; k < n; ++k)
            {
                Candidate c;
                c.kind = EntityKind::Node;
                c.id = g.surface_vertex_node[v0 + k];
                c.original = true;
                c.center = screen[k];
                c.room =
                    std::min((screen[(k + 1) % n] - screen[k]).norm(), (screen[(k + n - 1) % n] - screen[k]).norm());
                c.reach = lens_distance(c.center);
                add(EntityKind::Node, c.id, ref.source, copy, c);
            }

        if (!topo || !face_ids)
            continue;
        const uint32_t tf = (*face_ids)[ref.face];
        if (settings.faces && tf != no_id)
        {
            // The label goes to the center of the face's visible part (zoomed in, faces
            // may be larger than the view).
            const std::vector<Eigen::Vector2f> visible = clip_polygon(screen, req.viewport);
            if (visible.size() >= 3)
            {
                Candidate c;
                c.kind = EntityKind::Face;
                c.id = tf;
                c.original = topo->face_is_original(tf);
                c.center = polygon_centroid(visible);
                for (size_t k = 0; k < visible.size(); ++k)
                    c.room =
                        std::min(c.room, segment_distance(c.center, visible[k], visible[(k + 1) % visible.size()]));
                c.reach = polygon_reach(screen);
                add(EntityKind::Face, tf, ref.source, copy, c);
            }
        }
        if (settings.edges && tf != no_id)
            for (uint32_t e : topo->face_edges(tf))
            {
                if (e == no_id)
                    continue;
                const auto [a, b] = topo->edge_nodes(e);
                std::optional<Eigen::Vector2f> pa, pb;
                for (uint32_t k = 0; k < n; ++k)
                {
                    if (g.surface_vertex_node[v0 + k] == a)
                        pa = screen[k];
                    if (g.surface_vertex_node[v0 + k] == b)
                        pb = screen[k];
                }
                if (!pa || !pb)
                    continue;
                Candidate c;
                c.kind = EntityKind::Edge;
                c.id = e;
                c.original = topo->edge_is_original(e);
                c.reach = segment_reach(*pa, *pb);
                const float length = (*pb - *pa).norm();
                if (length <= 0.0f)
                    continue;
                c.direction = (*pb - *pa) / length;
                // Label at the middle of the visible part.
                Eigen::Vector2f va = *pa, vb = *pb;
                if (!clip_segment(va, vb, req.viewport))
                    continue;
                c.center = 0.5f * (va + vb);
                c.room = (vb - va).norm();
                add(EntityKind::Edge, e, ref.source, copy, c);
            }
    }

    // 4. Fonts: the largest that fits the entity (capped at the normal size), scaled
    // by the lens: magnified at a lens center, shrinking smoothly towards the lens
    // border. The readability limit shrinks with it, so a label that is readable at
    // normal size stays visible and just gets smaller towards the border.
    struct Sized
    {
        size_t candidate;
        float distance; // to the closest lens center
        float font;
        float alpha;
    };
    std::vector<Sized> sized;
    sized.reserve(candidates.size());
    const float border_scale = lens_scope ? std::clamp(settings.border_scale, 0.1f, 1.0f) : 1.0f;
    // Without a cutoff the magnification still falls off around the mouse.
    const float falloff = lens_scope ? radius : 0.6f * radius;
    for (size_t i = 0; i < candidates.size(); ++i)
    {
        const Candidate& c = candidates[i];
        if (!inside_view(c.center))
            continue;
        const float d = c.reach;
        if (lens_scope && d > radius)
            continue;
        const float chars = float(std::strlen(id_text(c.id).data()));
        const float text_w = chars * gw, text_h = gh; // at font size 1
        // Size of the shape at font size 1, and the room it gets.
        float shape = 0.0f, room = 0.0f;
        switch (c.kind)
        {
        case EntityKind::Node:
            shape = std::hypot(text_w, text_h) + 2.0f * box_padding; // circle diameter
            room = c.room * (settings.edges ? node_share_edges : node_share);
            break;
        case EntityKind::Edge: {
            const float hw = 0.5f * text_w + box_padding, hh = 0.5f * text_h + box_padding;
            const float tip = tip_length * 2.0f * hh;
            if (settings.edge_aligned)
                shape = 2.0f * (hw + tip); // along the edge
            else
            {
                const float exit = std::min(std::abs(c.direction.x()) > 1e-6f ? hw / std::abs(c.direction.x()) : 1e30f,
                                            std::abs(c.direction.y()) > 1e-6f ? hh / std::abs(c.direction.y()) : 1e30f);
                shape = 2.0f * (exit + tip); // tip to tip
            }
            room = c.room * (settings.nodes ? edge_share_nodes : edge_share);
            break;
        }
        case EntityKind::Face:
        case EntityKind::Element:
            shape = std::hypot(0.5f * text_w + box_padding, 0.5f * text_h + box_padding); // half diagonal
            room = c.room * face_share;
            break;
        }
        const float fit = shape > 0.0f ? room / shape : 0.0f;
        const float t = std::isfinite(d) ? smoothstep01(d / falloff) : 1.0f; // 0 at a lens center, 1 at the border
        const float scale = magnification + (border_scale - magnification) * t;
        const float limit = min_font * (1.0f + (border_scale - 1.0f) * t);
        const float font = std::min(fit, base_font) * scale;
        if (font < limit)
            continue; // not readable here
        // A short fade at the cutoff, so labels do not pop.
        const float alpha = lens_scope ? smoothstep01((radius - d) / (0.08f * radius)) : 1.0f;
        sized.push_back({i, d, font, alpha});
    }
    // Closest to a lens center first. Nodes count as closer than edges, edges as
    // closer than faces: the finer entities win the room around the cursor.
    auto priority = [&](const Sized& s) {
        constexpr float weight[] = {0.5f, 0.8f, 1.0f, 1.0f}; // Node, Edge, Face, Element
        return s.distance * weight[size_t(candidates[s.candidate].kind)];
    };
    std::sort(sized.begin(), sized.end(), [&](const Sized& a, const Sized& b) {
        const float pa = priority(a), pb = priority(b);
        if (pa != pb)
            return pa < pb;
        return candidates[a.candidate].kind < candidates[b.candidate].kind;
    });
    if (!lens_scope && !req.mouse)
        std::stable_sort(sized.begin(), sized.end(), [](const Sized& a, const Sized& b) { return a.font > b.font; });

    // 5. Layout: labels stay on their entity; one that overlaps placed labels is dropped.
    const size_t max_labels = static_cast<size_t>(std::max(settings.max_labels, 1));
    std::vector<Obb> placed;
    auto overlaps = [&](const Obb& r) {
        return std::any_of(placed.begin(), placed.end(), [&](const Obb& q) { return intersect(r, q); });
    };
    for (const Sized& s : sized)
    {
        if (result.labels.size() >= max_labels)
            break;
        const Candidate& c = candidates[s.candidate];
        IdLabel label;
        label.kind = c.kind;
        label.original = c.original;
        label.center = c.center;
        label.font = std::max(std::round(s.font), 1.0f);
        label.alpha = s.alpha;
        label.text = id_text(c.id);
        label.text_size = {float(std::strlen(label.text.data())) * gw * label.font, gh * label.font};
        const float pad = box_padding * label.font;
        std::array<Obb, 3> shapes;
        size_t num_shapes = 1;
        switch (c.kind)
        {
        case EntityKind::Node:
            label.radius = 0.5f * label.text_size.norm() + pad;
            shapes[0] = {c.center, {1.0f, 0.0f}, Eigen::Vector2f::Constant(label.radius)};
            break;
        case EntityKind::Edge: {
            const Eigen::Vector2f half = 0.5f * label.text_size + Eigen::Vector2f::Constant(pad);
            label.half_box = half;
            const float tip_len = tip_length * 2.0f * half.y();
            if (settings.edge_aligned)
            {
                // Everything along the edge: box, triangles and text (kept upright).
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
            else
            {
                // Box aligned with the screen; the edge leaves it through the sides it
                // reaches first, on each of those a triangle with its tip on the edge.
                const Eigen::Vector2f u = c.direction;
                label.box = {
                    c.center + Eigen::Vector2f(-half.x(), -half.y()), c.center + Eigen::Vector2f(half.x(), -half.y()),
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
                    const Eigen::Vector2f lo = t[0].cwiseMin(t[1]).cwiseMin(t[2]),
                                          hi = t[0].cwiseMax(t[1]).cwiseMax(t[2]);
                    shapes[num_shapes++] = {0.5f * (lo + hi), {1.0f, 0.0f}, 0.5f * (hi - lo)};
                }
                shapes[0] = {c.center, {1.0f, 0.0f}, half};
            }
            break;
        }
        case EntityKind::Face:
        case EntityKind::Element:
            label.half_box = 0.5f * label.text_size + Eigen::Vector2f::Constant(pad);
            shapes[0] = {c.center, {1.0f, 0.0f}, label.half_box};
            break;
        }
        if (std::any_of(shapes.begin(), shapes.begin() + num_shapes, overlaps))
            continue;
        placed.insert(placed.end(), shapes.begin(), shapes.begin() + num_shapes);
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
