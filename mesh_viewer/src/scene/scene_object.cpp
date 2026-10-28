#include "scene_object.hpp"

#include "render/render_settings.hpp"

namespace mesh_tools::viewer
{

const GeometrySet& SceneObject::displayed(const RenderSettings& settings) const
{
    // Until the per-cell geometry is ready, the boundary is shrunk instead
    // (its faces carry their owning cell centers, so this is a good preview).
    return settings.exploded() && cells ? cells : boundary;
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

} // namespace mesh_tools::viewer
