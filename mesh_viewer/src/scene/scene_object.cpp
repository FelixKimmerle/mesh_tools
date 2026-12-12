#include "scene_object.hpp"

#include "harmonic_series.hpp"

#include "app/viewer_log.hpp"
#include "render/color_map.hpp"
#include "render/render_settings.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace mesh_tools::viewer
{

bool SceneObject::shows_cells(const RenderSettings& settings) const
{
    // Until the per-cell geometry is ready, the boundary is shrunk instead
    // (its faces carry their owning cell centers, so this is a good preview).
    return settings.exploded() && static_cast<bool>(cells);
}

namespace
{

void merge_step_range(const TimeStep& step, const ColorBy& color, ValueRange& range)
{
    if (*color.association == FieldAssociation::Point)
    {
        if (auto it = step.point_data.find(color.field); it != step.point_data.end())
        {
            range.merge(field_range(it->second, color.component, color.complex_part));
        }
        return;
    }
    for (const auto& block_fields : step.cell_data)
    {
        if (auto it = block_fields.find(color.field); it != block_fields.end())
        {
            range.merge(field_range(it->second, color.component, color.complex_part));
        }
    }
}

ValueRange harmonic_range(const proc::Mesh64& source_mesh, const ColorBy& color)
{
    ValueRange range;
    for (const Field* f : find_fields(source_mesh, *color.association, color.field))
    {
        if (!f)
        {
            continue;
        }
        if (proc::is_complex(*f))
        {
            if (color.component == magnitude_component && f->num_components > 1)
            {
                range.merge(proc::magnitude_range_over_phases(*f));
            }
            else
            {
                range.merge(proc::field_range_over_phases(*f, color.component, ComplexPart::Real));
            }
        }
        else
        {
            range.merge(proc::field_range(*f, color.component, color.complex_part));
        }
    }
    return range;
}

} // namespace

ValueRange SceneObject::color_range(const ColorBy& c, bool full_series)
{
    if (!c.active() || !mesh)
    {
        return {};
    }
    if (!full_series || !time_series || time_series->num_steps() <= 1 || !time_series->reader)
    {
        return data_range(*mesh, c);
    }
    auto& ts = *time_series;
    if (ts.harmonic)
    {
        auto reader = std::static_pointer_cast<HarmonicSeriesReader>(ts.reader);
        if (reader && reader->source() && !find_fields(*reader->source(), *c.association, c.field).empty())
        {
            return harmonic_range(*reader->source(), c);
        }
        return data_range(*mesh, c);
    }

    for (const auto& [key, cached] : ts.range_cache)
    {
        if (key.same_values(c))
        {
            return cached;
        }
    }

    ValueRange range;
    constexpr size_t max_cached_steps = 64;
    const size_t n = ts.num_steps();
    for (size_t s = 0; s < n; ++s)
    {
        if (s == ts.current_step)
        {
            range.merge(data_range(*mesh, c));
        }
        else if (auto it = ts.cache.find(s); it != ts.cache.end())
        {
            merge_step_range(it->second, c, range);
        }
        else
        {
            try
            {
                TimeStep loaded = ts.reader->read_step(s);
                loaded.merge_complex();
                merge_step_range(loaded, c, range);
                if (ts.cache.size() < max_cached_steps)
                {
                    ts.cache.emplace(s, std::move(loaded));
                }
            }
            catch (const std::exception& e)
            {
                viewer_log.warning("{}: failed to read step {} for range: {}", name, s, e.what());
            }
        }
    }
    if (range.valid())
    {
        ts.range_cache.emplace_back(c, range);
        return range;
    }
    return data_range(*mesh, c);
}

void SceneObject::set_color_by(std::optional<FieldAssociation> association, const std::string& field, int component)
{
    apply_color_by(color, *mesh, association, field, component, version, time_series && time_series->harmonic);
    if (color.active() && time_series && time_series->lock_color_range)
    {
        color.range = color_range(color, true);
    }
}

void SceneObject::set_complex_part(ComplexPart part)
{
    apply_complex_part(color, *mesh, part);
    if (color.active() && part != ComplexPart::Phase && time_series && time_series->lock_color_range)
    {
        color.range = color_range(color, true);
    }
}

void SceneObject::set_solid_coloring(bool block_colors)
{
    apply_solid_coloring(color, block_colors);
}

Eigen::Vector3f SceneObject::world_center() const
{
    const Eigen::Vector3d local =
        info.bounds.valid() ? Eigen::Vector3d(info.bounds.center() - origin) : Eigen::Vector3d::Zero();
    const Eigen::Vector4f p = model * Eigen::Vector4f(float(local.x()), float(local.y()), float(local.z()), 1.0f);
    return p.head<3>();
}

float SceneObject::world_radius() const
{
    return info.bounds.valid() ? float(info.bounds.radius()) : 0.0f;
}

size_t Transport::step_at(double t) const
{
    // Tolerance: times are compared with copies of themselves, and a wrapped phase may land a
    // hair below a step.
    const double eps = times.empty() ? 0.0 : 1e-9 * std::max(1.0, std::abs(times.back() - times.front()));
    const auto it = std::upper_bound(times.begin(), times.end(), t + eps);
    return it == times.begin() ? 0 : size_t(it - times.begin()) - 1;
}

size_t SceneObject::TimeSeriesState::step_at(double t) const
{
    if (harmonic)
    {
        // a phase in periods: wraps to [0, 1)
        t -= std::floor(t);
        if (t > 1.0 - 1e-9)
        {
            t = 0.0; // a hair below a whole period is the start of the next one
        }
    }
    return Transport::step_at(t);
}

} // namespace mesh_tools::viewer
