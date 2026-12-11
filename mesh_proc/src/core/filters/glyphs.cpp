#include "glyphs.hpp"

#include "core/cell_geometry.hpp"
#include "core/field_values.hpp"
#include "core/surface.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace mesh_tools::proc
{

namespace
{

// Tuple `i` of a 2 / 3 component array as a 3D vector (complex: Re(u exp(i phase))).
Eigen::Vector3d vector_value(const Field& field, size_t i, double phase)
{
    auto component = [&](int c) { return field_value(field, i, c, ComplexPart::Real, phase); };
    return {component(0), component(1), field.num_components > 2 ? component(2) : 0.0};
}

void check_vector_field(const Field& field)
{
    if (field.num_components < 2 || field.num_components > 3)
    {
        throw std::runtime_error("Glyphs: '" + field.name + "' has " + std::to_string(field.num_components) +
                                 " components, a vector needs 2 or 3.");
    }
}

struct Candidate
{
    Eigen::Vector3d position;
    Eigen::Vector3d vector;
};

struct CellKey
{
    int64_t x, y, z;
    bool operator==(const CellKey&) const = default;
};
struct CellKeyHash
{
    size_t operator()(const CellKey& k) const
    {
        return size_t(k.x * 73856093) ^ size_t(k.y * 19349663) ^ size_t(k.z * 83492791);
    }
};

CellKey key_of(const Eigen::Vector3d& p, const Eigen::Vector3d& lo, double h)
{
    return {int64_t(std::floor((p.x() - lo.x()) / h)), int64_t(std::floor((p.y() - lo.y()) / h)),
            int64_t(std::floor((p.z() - lo.z()) / h))};
}

bool exceeds_occupied_cells(const std::vector<Candidate>& c, const Eigen::Vector3d& lo, double h, size_t limit)
{
    std::unordered_set<CellKey, CellKeyHash> cells;
    cells.reserve(std::min(c.size(), limit + 1));
    for (const auto& a : c)
    {
        cells.insert(key_of(a.position, lo, h));
        if (cells.size() > limit)
        {
            return true;
        }
    }
    return false;
}

GlyphSet thin_and_pack_glyphs(std::vector<Candidate> candidates, const Eigen::Vector3d& origin,
                              GlyphThinning thinning, size_t max_glyphs, size_t stride, float fallback_spacing,
                              const ProgressFn& progress)
{
    GlyphSet result;
    result.candidates = candidates.size();
    result.spacing = fallback_spacing;

    if (thinning == GlyphThinning::Stride && stride > 1)
    {
        std::vector<Candidate> thinned;
        thinned.reserve(candidates.size() / stride + 1);
        for (size_t i = 0; i < candidates.size(); i += stride)
        {
            thinned.push_back(candidates[i]);
        }
        candidates = std::move(thinned);
        result.spacing = fallback_spacing * std::pow(float(stride), 1.0f / 2.5f);
    }
    else if (thinning == GlyphThinning::Even && max_glyphs > 0 && candidates.size() > max_glyphs)
    {
        Aabb box;
        for (const auto& c : candidates)
        {
            box.extend(c.position);
        }
        const Eigen::Vector3d lo = box.min;
        double h_small = std::max(box.extent().maxCoeff(), 1e-12) * 1e-6;
        double h_large = std::max(box.extent().maxCoeff(), 1e-12) * 2.0;
        for (int iteration = 0; iteration < 24; ++iteration)
        {
            report(progress, "Thinning out", 0.1f + 0.7f * float(iteration) / 24.0f);
            const double h = std::sqrt(h_small * h_large);
            if (exceeds_occupied_cells(candidates, lo, h, max_glyphs))
            {
                h_small = h;
            }
            else
            {
                h_large = h;
            }
            if (h_large / h_small < 1.02)
            {
                break;
            }
        }
        const double h = h_large;

        report(progress, "Picking anchors", 0.85f);
        std::unordered_map<CellKey, size_t, CellKeyHash> best;
        best.reserve(max_glyphs * 2);
        for (size_t i = 0; i < candidates.size(); ++i)
        {
            const CellKey k = key_of(candidates[i].position, lo, h);
            const Eigen::Vector3d center =
                lo + h * Eigen::Vector3d(double(k.x) + 0.5, double(k.y) + 0.5, double(k.z) + 0.5);
            auto [it, inserted] = best.emplace(k, i);
            if (!inserted && (candidates[i].position - center).squaredNorm() <
                                 (candidates[it->second].position - center).squaredNorm())
            {
                it->second = i;
            }
        }
        std::vector<size_t> keep;
        keep.reserve(best.size());
        for (const auto& [k, i] : best)
        {
            keep.push_back(i);
        }
        std::sort(keep.begin(), keep.end());
        std::vector<Candidate> thinned;
        thinned.reserve(keep.size());
        for (size_t i : keep)
        {
            thinned.push_back(candidates[i]);
        }
        candidates = std::move(thinned);
        result.spacing = float(h);
    }

    result.positions.reserve(3 * candidates.size());
    result.vectors.reserve(3 * candidates.size());
    float lo_mag = std::numeric_limits<float>::infinity(), hi_mag = 0.0f;
    for (const auto& c : candidates)
    {
        const Eigen::Vector3d p = c.position - origin;
        for (int k = 0; k < 3; ++k)
        {
            result.positions.push_back(float(p[k]));
            result.vectors.push_back(float(c.vector[k]));
        }
        const float m = float(c.vector.norm());
        lo_mag = std::min(lo_mag, m);
        hi_mag = std::max(hi_mag, m);
    }
    result.min_magnitude = candidates.empty() ? 0.0f : lo_mag;
    result.max_magnitude = hi_mag;
    report(progress, "Done", 1.0f);
    return result;
}

} // namespace

GlyphSet sample_glyphs(const Mesh64& mesh, const Eigen::Vector3d& origin, const GlyphOptions& options,
                       std::span<const uint32_t> surface_nodes, float fallback_spacing, const ProgressFn& progress)
{
    report(progress, "Collecting anchors", 0.0f);
    std::vector<Candidate> candidates;
    auto add = [&](const Eigen::Vector3d& p, const Eigen::Vector3d& v) {
        if (v.allFinite())
        {
            candidates.push_back({p, v});
        }
    };

    if (options.location == FieldLocation::Point)
    {
        const auto it = mesh.point_data.find(options.field);
        if (it == mesh.point_data.end())
        {
            throw std::runtime_error("Glyphs: point data array '" + options.field + "' not found.");
        }
        check_vector_field(it->second);
        if (options.surface_only)
        {
            for (uint32_t node : surface_nodes)
            {
                add(point(mesh, node), vector_value(it->second, node, options.phase));
            }
        }
        else
        {
            for (size_t p = 0; p < num_points(mesh); ++p)
            {
                add(point(mesh, int64_t(p)), vector_value(it->second, p, options.phase));
            }
        }
    }
    else
    {
        bool found = false;
        for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
        {
            const auto& block = mesh.cell_blocks[b];
            const auto it = block.cell_data.find(options.field);
            if (it == block.cell_data.end())
            {
                continue;
            }
            found = true;
            check_vector_field(it->second);
            for (size_t c = 0; c < num_cells(block); ++c)
            {
                add(cell_center(mesh, {uint32_t(b), c}), vector_value(it->second, c, options.phase));
            }
        }
        if (!found)
        {
            throw std::runtime_error("Glyphs: cell data array '" + options.field + "' not found.");
        }
    }

    return thin_and_pack_glyphs(std::move(candidates), origin, options.thinning, options.max_glyphs, options.stride,
                                fallback_spacing, progress);
}

GlyphSet sample_normal_glyphs(const Mesh64& mesh, const Eigen::Vector3d& origin, const NormalGlyphOptions& options,
                              float fallback_spacing, const ProgressFn& progress)
{
    report(progress, "Extracting surface", 0.0f);
    const Mesh64 surface = extract_surface(mesh);
    const double sign = options.flip ? -1.0 : 1.0;

    std::vector<Candidate> candidates;
    if (options.location == FieldLocation::Cell)
    {
        for (size_t b = 0; b < surface.cell_blocks.size(); ++b)
        {
            const auto& block = surface.cell_blocks[b];
            for (size_t c = 0; c < num_cells(block); ++c)
            {
                const auto nodes = cell_nodes(block, c);
                if (nodes.size() < 3)
                {
                    continue;
                }
                const Eigen::Vector3d p0 = point(surface, nodes[0]);
                const Eigen::Vector3d p1 = point(surface, nodes[1]);
                const Eigen::Vector3d p2 = point(surface, nodes[2]);
                Eigen::Vector3d n = (p1 - p0).cross(p2 - p0);
                if (nodes.size() >= 4)
                {
                    const Eigen::Vector3d p3 = point(surface, nodes[3]);
                    n += (p2 - p0).cross(p3 - p0);
                }
                const double len = n.norm();
                if (len > 0.0 && std::isfinite(len))
                {
                    candidates.push_back({cell_center(surface, {uint32_t(b), c}), (sign / len) * n});
                }
            }
        }
    }
    else
    {
        const size_t np = num_points(surface);
        std::vector<Eigen::Vector3d> accum(np, Eigen::Vector3d::Zero());
        std::vector<uint8_t> used(np, 0);
        for (const auto& block : surface.cell_blocks)
        {
            for (size_t c = 0; c < num_cells(block); ++c)
            {
                const auto nodes = cell_nodes(block, c);
                if (nodes.size() < 3)
                {
                    continue;
                }
                const Eigen::Vector3d p0 = point(surface, nodes[0]);
                const Eigen::Vector3d p1 = point(surface, nodes[1]);
                const Eigen::Vector3d p2 = point(surface, nodes[2]);
                Eigen::Vector3d n = (p1 - p0).cross(p2 - p0);
                if (nodes.size() >= 4)
                {
                    const Eigen::Vector3d p3 = point(surface, nodes[3]);
                    n += (p2 - p0).cross(p3 - p0);
                }
                if (!n.allFinite())
                {
                    continue;
                }
                for (int64_t node : nodes)
                {
                    accum[size_t(node)] += n;
                    used[size_t(node)] = 1;
                }
            }
        }
        for (size_t p = 0; p < np; ++p)
        {
            if (!used[p])
            {
                continue;
            }
            const double len = accum[p].norm();
            if (len > 0.0 && std::isfinite(len))
            {
                candidates.push_back({point(surface, int64_t(p)), (sign / len) * accum[p]});
            }
        }
    }

    return thin_and_pack_glyphs(std::move(candidates), origin, options.thinning, options.max_glyphs, options.stride,
                                fallback_spacing, progress);
}

} // namespace mesh_tools::proc
