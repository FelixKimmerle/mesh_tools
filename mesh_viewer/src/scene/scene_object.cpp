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
    apply_color_by(color, *mesh, association, field, component, version, time_series && time_series->harmonic);
}

void SceneObject::set_complex_part(ComplexPart part)
{
    apply_complex_part(color, *mesh, part);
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
