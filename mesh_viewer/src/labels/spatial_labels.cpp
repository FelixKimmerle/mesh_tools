#include "spatial_labels.hpp"

#include "render/render_settings.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <unordered_map>
#include <unordered_set>

namespace mesh_tools::viewer
{

namespace
{

using Eigen::Vector3d;
using Eigen::Vector3f;
using proc::EntityKind;
using proc::no_id;

constexpr size_t most_elements = 16;  // selected ones that are labeled
constexpr size_t most_labels = 160;   // around what is pointed at
constexpr size_t enough_faces = 24;   // around it
constexpr double largest_copy = 0.24; // of a magnified copy as it is seen: radius / distance
constexpr double deepest_copy = 0.32; // along the line of sight
constexpr double copy_gap = 0.02;     // rad between copies

struct Entity
{
    EntityKind kind = EntityKind::Node;
    uint32_t id = 0;
    bool surface = true;
    Vector3d at = Vector3d::Zero();
};

// What belongs together: an element or a face, with everything that is labeled on it.
struct Group
{
    std::vector<Entity> entities;
    std::vector<SpatialLine> lines;
    Vector3d center = Vector3d::Zero();
    double radius = 0.0;
};

// A group that is too small for its labels.
struct Copy
{
    Group group;
    double magnify = 1.0;                // as it is seen
    double reach = 0.0;                  // rad: how far it goes from its middle, labels included
    Vector3d towards = Vector3d::Zero(); // from the eye to its middle, unit vector
};

double text_width(uint32_t id, double height)
{
    int digits = 1;
    for (; id >= 10; id /= 10)
    {
        ++digits;
    }
    return height * (0.6 * digits + 0.5);
}

class Pass
{
  public:
    explicit Pass(const SpatialLabelRequest& request) : m_req(request), m_settings(*request.settings)
    {
    }

    SpatialLabels run()
    {
        for (const LabelSource& source : m_req.sources)
        {
            if (m_settings.needs_topology() &&
                (!source.topology || (source.faces && source.faces->needs_face_ids() && !source.face_ids)))
            {
                m_out.waiting_for_topology = true;
            }
        }
        size_t elements = 0;
        for (auto it = m_req.selection.rbegin(); it != m_req.selection.rend() && elements < most_elements; ++it)
        {
            const LabelSource* source = it->kind == SelectionItem::Kind::Cell ? find(it->object) : nullptr;
            if (source)
            {
                add(element(*source, {it->block, it->cell}));
                ++elements;
            }
        }
        for (const SpatialLabelRequest::Pointed& pointed : m_req.pointed)
        {
            const LabelSource* source = find(pointed.object);
            if (!source || !source->faces || pointed.face >= source->faces->face_count())
            {
                continue;
            }
            const proc::CellRef cell = source->faces->face_cell(pointed.face);
            if (m_settings.scope == IdLabelSettings::Scope::Everywhere && add_around(*source, pointed.face))
            {
                continue;
            }
            const SelectionItem item = SelectionItem::make_cell(pointed.object, cell.block, cell.cell);
            if (std::find(m_req.selection.begin(), m_req.selection.end(), item) != m_req.selection.end())
            {
                continue; // labeled already
            }
            add(m_settings.hover_target == IdLabelSettings::Target::WholeElement ? element(*source, cell)
                                                                                 : face(*source, pointed.face));
        }
        add_copies();
        return std::move(m_out);
    }

  private:
    const LabelSource* find(ObjectId object) const
    {
        const auto it = std::find_if(m_req.sources.begin(), m_req.sources.end(),
                                     [&](const LabelSource& s) { return s.object == object; });
        return it == m_req.sources.end() ? nullptr : &*it;
    }

    static Vector3d placed(const LabelSource& source, const Vector3f& p)
    {
        return (source.model * p.homogeneous()).head<3>().cast<double>();
    }

    uint32_t topology_face(const LabelSource& source, uint32_t face) const
    {
        if (!source.topology || (source.faces->needs_face_ids() && !source.face_ids))
        {
            return no_id;
        }
        return source.faces->topology_face(face, *source.topology, source.face_ids.get());
    }

    static void measure(Group& group, std::span<const Vector3d> corners)
    {
        for (const Vector3d& p : corners)
        {
            group.center += p / double(corners.size());
        }
        for (const Vector3d& p : corners)
        {
            group.radius = std::max(group.radius, (p - group.center).norm());
        }
    }

    // A whole element: its nodes, edges, faces and itself.
    Group element(const LabelSource& source, proc::CellRef cell) const
    {
        Group group;
        if (!source.mesh || cell.block >= source.mesh->cell_blocks.size() ||
            cell.cell >= proc::num_cells(source.mesh->cell_blocks[cell.block]))
        {
            return group;
        }
        const std::span<const int64_t> nodes = proc::cell_nodes(source.mesh->cell_blocks[cell.block], cell.cell);
        std::vector<Vector3f> local;
        Vector3f middle = Vector3f::Zero();
        for (const int64_t node : nodes)
        {
            const double* p = &source.mesh->points[size_t(node) * 3];
            local.push_back((Vector3d(p[0], p[1], p[2]) - source.origin).cast<float>());
            middle += local.back() / float(nodes.size());
        }
        std::vector<Vector3d> corners;
        std::unordered_map<uint32_t, Vector3d> at;
        for (size_t i = 0; i < nodes.size(); ++i)
        {
            corners.push_back(placed(source, middle + m_req.shrink * (local[i] - middle)));
            at[uint32_t(nodes[i])] = corners.back();
        }
        measure(group, corners);

        const proc::MeshTopology* topology = source.topology.get();
        std::unordered_set<uint32_t> outer_nodes, outer_edges;
        const uint32_t id = topology ? topology->element_id(cell) : no_id;
        if (topology)
        {
            for (const uint32_t f : topology->element_faces(id))
            {
                const bool outer = topology->face_volumes(f).size() <= 1 || topology->face_is_original(f);
                if (outer)
                {
                    outer_nodes.insert(topology->face_nodes(f).begin(), topology->face_nodes(f).end());
                    outer_edges.insert(topology->face_edges(f).begin(), topology->face_edges(f).end());
                }
                Vector3d center = Vector3d::Zero();
                size_t found = 0;
                for (const uint32_t node : topology->face_nodes(f))
                {
                    if (const auto it = at.find(node); it != at.end())
                    {
                        center += it->second;
                        ++found;
                    }
                }
                if (m_settings.faces && found >= 3)
                {
                    group.entities.push_back({EntityKind::Face, f, outer, center / double(found)});
                }
            }
            for (const uint32_t e : topology->element_edges(id))
            {
                if (e == no_id)
                {
                    continue;
                }
                const auto [a, b] = topology->edge_nodes(e);
                const auto from = at.find(a), to = at.find(b);
                if (from == at.end() || to == at.end())
                {
                    continue;
                }
                const bool outer = outer_edges.empty() || outer_edges.contains(e) || topology->edge_is_original(e);
                group.lines.push_back({from->second, to->second, outer});
                if (m_settings.edges)
                {
                    group.entities.push_back({EntityKind::Edge, e, outer, 0.5 * (from->second + to->second)});
                }
            }
            if (m_settings.elements)
            {
                group.entities.push_back({EntityKind::Element, id, true, group.center});
            }
        }
        if (m_settings.nodes)
        {
            for (const auto& [node, p] : at)
            {
                group.entities.push_back(
                    {EntityKind::Node, node, outer_nodes.empty() || outer_nodes.contains(node), p});
            }
        }
        return group;
    }

    void add_face(Group& group, const LabelSource& source, uint32_t face, std::vector<Vector3d>& corners) const
    {
        const FaceGeometry::Loop loop = source.faces->face_loop(face, m_req.shrink);
        Vector3d center = Vector3d::Zero();
        std::array<Vector3d, 4> at;
        for (size_t i = 0; i < loop.size; ++i)
        {
            at[i] = placed(source, loop.points[i]);
            center += at[i] / double(loop.size);
            corners.push_back(at[i]);
        }
        for (size_t i = 0; i < loop.size; ++i)
        {
            group.lines.push_back({at[i], at[(i + 1) % loop.size], true});
            if (m_settings.nodes)
            {
                group.entities.push_back({EntityKind::Node, loop.nodes[i], true, at[i]});
            }
        }
        const uint32_t id = topology_face(source, face);
        if (id == no_id)
        {
            return;
        }
        const proc::MeshTopology& topology = *source.topology;
        if (m_settings.faces)
        {
            group.entities.push_back({EntityKind::Face, id, true, center});
        }
        if (m_settings.elements)
        {
            const uint32_t element = topology.element_id(source.faces->face_cell(face));
            group.entities.push_back({EntityKind::Element, element, true, center});
        }
        for (const uint32_t e : m_settings.edges ? topology.face_edges(id) : std::span<const uint32_t>())
        {
            if (e == no_id)
            {
                continue;
            }
            const auto [a, b] = topology.edge_nodes(e);
            const auto end = loop.nodes.begin() + loop.size;
            const auto from = std::find(loop.nodes.begin(), end, a), to = std::find(loop.nodes.begin(), end, b);
            if (from != end && to != end)
            {
                const Vector3d middle =
                    0.5 * (at[size_t(from - loop.nodes.begin())] + at[size_t(to - loop.nodes.begin())]);
                group.entities.push_back({EntityKind::Edge, e, true, middle});
            }
        }
    }

    Group face(const LabelSource& source, uint32_t face) const
    {
        Group group;
        std::vector<Vector3d> corners;
        add_face(group, source, face, corners);
        measure(group, corners);
        return group;
    }

    // The faces around this one. False: they are too small for labels.
    bool add_around(const LabelSource& source, uint32_t face)
    {
        const Group middle = this->face(source, face);
        const double height = text_height(middle.center);
        if (middle.radius < 1.3 * height)
        {
            return false;
        }
        const FaceGeometry::Loop loop = source.faces->face_loop(face, m_req.shrink);
        Vector3f at = Vector3f::Zero();
        for (size_t i = 0; i < loop.size; ++i)
        {
            at += loop.points[i] / float(loop.size);
        }
        const float scale = source.model.col(0).head<3>().norm();
        std::vector<uint32_t> faces;
        float reach = static_cast<float>(middle.radius) / std::max(scale, 1e-30f);
        for (int i = 0; i < 5 && faces.size() < enough_faces; ++i, reach *= 1.6f)
        {
            faces.clear();
            source.faces->query_cells({at - Vector3f::Constant(reach), at + Vector3f::Constant(reach)},
                                      [&](uint32_t first, uint32_t end) {
                                          for (uint32_t f = first; f < end; ++f)
                                          {
                                              if (block_shown(source.visible_blocks, source.faces->face_cell(f).block))
                                              {
                                                  faces.push_back(f);
                                              }
                                          }
                                          return faces.size() < 4 * enough_faces;
                                      });
        }
        Group group;
        std::vector<Vector3d> corners;
        for (const uint32_t f : faces)
        {
            add_face(group, source, f, corners);
        }
        // (neighbors share nodes and edges; in the exploded view each has its own)
        std::unordered_set<uint64_t> seen;
        std::erase_if(group.entities, [&](const Entity& e) {
            return m_req.shrink >= 1.0f && !seen.insert(uint64_t(e.kind) << 32 | e.id).second;
        });
        std::sort(group.entities.begin(), group.entities.end(), [&](const Entity& a, const Entity& b) {
            return (a.at - middle.center).squaredNorm() < (b.at - middle.center).squaredNorm();
        });
        group.entities.resize(std::min(group.entities.size(), most_labels));
        group.lines = middle.lines;
        put(group, height);
        return true;
    }

    double text_height(const Vector3d& at) const
    {
        return m_req.text_angle * (at - m_req.eye).norm();
    }

    void add(Group group)
    {
        if (group.entities.empty())
        {
            return;
        }
        const double distance = (group.center - m_req.eye).norm();
        const double height = text_height(group.center);
        const Vector3d to_eye = (m_req.eye - group.center).stableNormalized();
        const Vector3d upwards = (m_req.up - to_eye * to_eye.dot(m_req.up)).stableNormalized();
        const Vector3d right = upwards.cross(to_eye);
        // Room for the labels beside or above each other, as they are seen? (Not quite: spread())
        double magnify = 1.0;
        for (size_t i = 0; i < group.entities.size(); ++i)
        {
            for (size_t j = 0; j < i; ++j)
            {
                const Entity &a = group.entities[i], &b = group.entities[j];
                if (a.kind >= EntityKind::Face && b.kind >= EntityKind::Face && a.kind != b.kind)
                {
                    continue; // separate()
                }
                const Vector3d apart = a.at - b.at;
                const double width = 0.55 * (text_width(a.id, height) + text_width(b.id, height));
                const auto needed = [](double room, double length) { return room / std::max(std::abs(length), 1e-30); };
                // (what is far apart, but one behind the other from here, needs no larger copy)
                magnify = std::max(magnify, std::min({0.85 * needed(width, apart.dot(right)),
                                                      0.85 * needed(1.5 * height, apart.dot(upwards)),
                                                      1.15 * needed(width, apart.norm())}));
            }
        }
        double seen = 0.2 * group.radius;
        for (const SpatialLine& line : group.lines)
        {
            seen = std::max(seen, (line.a - group.center).cross(to_eye).norm());
        }
        magnify = std::min({magnify, largest_copy * distance / std::max(seen, 1e-30),
                            deepest_copy * distance / std::max(group.radius, 1e-30)});
        if (magnify > 1.25)
        {
            m_out.lines.insert(m_out.lines.end(), group.lines.begin(), group.lines.end());
            const double reach = std::atan(magnify * seen / distance) + m_req.text_angle;
            m_copies.push_back({std::move(group), magnify, reach, -to_eye});
        }
        else
        {
            separate(group, height);
            spread(group, height, to_eye);
            put(group, height);
        }
    }

    void add_copies()
    {
        for (size_t i = 0; i < m_copies.size(); ++i)
        {
            make_room(i);
            add_copy(m_copies[i]);
        }
    }

    // Moves a copy to the side, as it is seen, until it covers none of those before it.
    void make_room(size_t which)
    {
        Copy& copy = m_copies[which];
        for (size_t round = 0; round <= which; ++round)
        {
            bool free = true;
            for (size_t i = 0; i < which; ++i)
            {
                const Copy& other = m_copies[i];
                const double apart = copy.reach + other.reach + copy_gap;
                const double now = std::acos(std::clamp(copy.towards.dot(other.towards), -1.0, 1.0));
                if (now >= apart)
                {
                    continue;
                }
                // on the side where its element is
                Vector3d axis = other.towards.cross(copy.towards);
                axis = axis.norm() > 1e-6 ? axis : other.towards.cross(m_req.up);
                copy.towards = Eigen::AngleAxisd(1.001 * apart, axis.stableNormalized()) * other.towards;
                free = false;
            }
            if (free)
            {
                return;
            }
        }
    }

    // Closer to the eye it looks the same if it is as much smaller: so close that all of it is in front of the
    // element, and with it of the surface around it.
    void add_copy(const Copy& copy)
    {
        const Group& group = copy.group;
        const double distance = (group.center - m_req.eye).norm();
        const double closer = 1.0 / (1.0 + copy.magnify * group.radius / distance);
        const double scale = copy.magnify * closer, height = m_req.text_angle * distance * closer;
        Group out = group;
        out.center = m_req.eye + distance * closer * copy.towards;
        // (turned with the line of sight: its middle is seen from the same side)
        const Vector3d straight = (group.center - m_req.eye).stableNormalized();
        const Eigen::Quaterniond turn = Eigen::Quaterniond::FromTwoVectors(straight, copy.towards);
        const auto moved = [&](const Vector3d& p) {
            return Vector3d(out.center + scale * (turn * (p - group.center)));
        };
        for (Entity& e : out.entities)
        {
            e.at = moved(e.at);
        }
        for (SpatialLine& line : out.lines)
        {
            line = {moved(line.a), moved(line.b), line.surface, true};
        }
        if (const double aside = std::acos(std::clamp(straight.dot(copy.towards), -1.0, 1.0)); aside > 0.5 * copy.reach)
        {
            const Vector3d back =
                Eigen::AngleAxisd(std::min(aside, 0.8 * copy.reach), copy.towards.cross(straight).stableNormalized()) *
                copy.towards;
            out.lines.push_back({group.center, m_req.eye + distance * closer * back, false, true});
        }
        const Vector3d to_eye = -copy.towards;
        separate(out, height);
        spread(out, height, to_eye);
        put(out, height);
    }

    // Labels that cover each other from here make way, but stay close to what they belong to.
    void spread(Group& group, double height, const Vector3d& to_eye) const
    {
        constexpr int rounds = 10;
        const double farthest = 1.6 * height;
        const Vector3d up = (m_req.up - to_eye * to_eye.dot(m_req.up)).stableNormalized();
        const Vector3d right = up.cross(to_eye);
        struct Box
        {
            Eigen::Vector2d home, at, half;
            double gives; // share of the way; a node marks its place more precisely than the others
        };
        std::vector<Box> boxes;
        for (const Entity& e : group.entities)
        {
            const Eigen::Vector2d at(e.at.dot(right), e.at.dot(up));
            const Eigen::Vector2d half(0.55 * text_width(e.id, height), 0.75 * height);
            boxes.push_back({at, at, half, e.kind == EntityKind::Node ? 0.3 : 1.0});
        }
        for (int round = 0; round < rounds; ++round)
        {
            for (size_t i = 0; i < boxes.size(); ++i)
            {
                for (size_t j = 0; j < i; ++j)
                {
                    Box &a = boxes[i], &b = boxes[j];
                    const Eigen::Vector2d apart = a.at - b.at, over = a.half + b.half - apart.cwiseAbs();
                    if (over.x() <= 0.0 || over.y() <= 0.0)
                    {
                        continue;
                    }
                    const int axis = over.x() < over.y() ? 0 : 1; // the shorter way
                    const double push = 0.5 * over[axis] * (apart[axis] < 0.0 ? -1.0 : 1.0) / (a.gives + b.gives);
                    a.at[axis] += a.gives * push;
                    b.at[axis] -= b.gives * push;
                }
            }
            for (Box& box : boxes)
            {
                const Eigen::Vector2d off = box.at - box.home;
                box.at = box.home + off * std::min(1.0, farthest / std::max(off.norm(), 1e-30));
            }
        }
        for (size_t i = 0; i < boxes.size(); ++i)
        {
            const Eigen::Vector2d off = boxes[i].at - boxes[i].home;
            group.entities[i].at += off.x() * right + off.y() * up;
        }
    }

    // A surface element is its own face: their labels one above the other.
    void separate(Group& group, double height) const
    {
        for (Entity& e : group.entities)
        {
            const auto same = [&](const Entity& f) {
                return f.kind == EntityKind::Face && (f.at - e.at).norm() < 0.5 * height;
            };
            if (e.kind == EntityKind::Element && std::any_of(group.entities.begin(), group.entities.end(), same))
            {
                const auto face = std::find_if(group.entities.begin(), group.entities.end(), same);
                e.at += 0.85 * height * m_req.up;
                face->at -= 0.85 * height * m_req.up;
            }
        }
    }

    void put(const Group& group, double height)
    {
        for (const Entity& e : group.entities)
        {
            // in front of the surface it is on
            const Vector3d to_eye = (m_req.eye - e.at).stableNormalized();
            m_out.labels.push_back({e.kind, e.id, e.surface, e.at + 0.3 * height * to_eye, height});
        }
        m_out.lines.insert(m_out.lines.end(), group.lines.begin(), group.lines.end());
    }

    const SpatialLabelRequest& m_req;
    const IdLabelSettings& m_settings;
    SpatialLabels m_out;
    std::vector<Copy> m_copies;
};

} // namespace

SpatialLabels compute_spatial_labels(const SpatialLabelRequest& request)
{
    if (!request.settings || !request.settings->any())
    {
        return {};
    }
    return Pass(request).run();
}

} // namespace mesh_tools::viewer
