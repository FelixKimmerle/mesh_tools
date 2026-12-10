#include "glyphs.hpp"

#include "core/cell_geometry.hpp"
#include "core/field_values.hpp"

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

    GlyphSet result;
    result.candidates = candidates.size();
    result.spacing = fallback_spacing;

    if (options.thinning == GlyphThinning::Stride && options.stride > 1)
    {
        std::vector<Candidate> thinned;
        thinned.reserve(candidates.size() / options.stride + 1);
        for (size_t i = 0; i < candidates.size(); i += options.stride)
        {
            thinned.push_back(candidates[i]);
        }
        candidates = std::move(thinned);
        // Spacing grows roughly with the cube root (volume) .. square root (surface) of the stride.
        result.spacing = fallback_spacing * std::pow(float(options.stride), 1.0f / 2.5f);
    }
    else if (options.thinning == GlyphThinning::Even && options.max_glyphs > 0 &&
             candidates.size() > options.max_glyphs)
    {
        // Bisection (in log space) on the cube size so that ~max_glyphs cubes are occupied.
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
            if (exceeds_occupied_cells(candidates, lo, h, options.max_glyphs))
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
        const double h = h_large; // at most max_glyphs cubes

        // Per cube the anchor closest to the cube center.
        report(progress, "Picking anchors", 0.85f);
        std::unordered_map<CellKey, size_t, CellKeyHash> best;
        best.reserve(options.max_glyphs * 2);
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
        std::sort(keep.begin(), keep.end()); // deterministic order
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

} // namespace mesh_tools::proc
