#include "scene_object.hpp"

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

void SceneObject::set_color_by(std::optional<FieldAssociation> association, const std::string& field, int component)
{
    color.association = association;
    color.block_colors = false;
    color.field = association ? field : std::string();
    color.component = component;
    color.complex_part = ComplexPart::Magnitude;
    color.range = association ? data_range(*mesh, color) : ValueRange{};
}

void SceneObject::set_complex_part(ComplexPart part)
{
    const bool was_phase = color.complex_part == ComplexPart::Phase;
    color.complex_part = part;
    if (part == ComplexPart::Phase)
    {
        color.range = {};
        color.range.add(-std::numbers::pi);
        color.range.add(std::numbers::pi);
        if (color.color_map == 0)
        {
            color.color_map = cyclic_color_map();
        }
        return;
    }
    if (was_phase && color.color_map == cyclic_color_map())
    {
        color.color_map = 0;
    }
    color.range = color.active() ? data_range(*mesh, color) : ValueRange{};
}

void SceneObject::set_solid_coloring(bool block_colors)
{
    set_color_by(std::nullopt, {}, magnitude_component);
    color.block_colors = block_colors;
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
    if (harmonic && times.size() > 1)
    {
        // Evenly spaced over one period, starting at 0.
        const double period = double(times.size()) * (times[1] - times[0]);
        if (period > 0.0)
        {
            t = std::fmod(t, period);
            t += t < 0.0 ? period : 0.0;
            if (const double eps = 1e-9 * period; t > period - eps)
            {
                t = 0.0; // a hair below a whole period is the start of the next one
            }
        }
    }
    return Transport::step_at(t);
}

} // namespace mesh_tools::viewer
