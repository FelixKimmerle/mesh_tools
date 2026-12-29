#pragma once

#include "core/mesh_types.hpp"
#include "field_values.hpp"
#include "render/mesh_geometry.hpp"

#include <optional>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

enum class FieldAssociation
{
    Point,
    Cell,
};

// What an object is colored by (ParaView's "Coloring" combo): "Solid Color"
// (RenderSettings::surface_color), "Block Colors" (one palette color per cell
// block) or a point / cell data array mapped through a color map.
//
// The pipeline is generic: a field + component selector turns the data into
// one float per surface vertex (vertex_scalars), the surface shader maps it
// through the range and a color map lookup texture (ColorMapTexture). New
// data kinds (e.g. 3D tensors -> eigenvalues, complex modes) only need a new
// selector here; new color maps only a preset in render/color_map.cpp.
struct ColorBy
{
    std::optional<FieldAssociation> association; // nullopt: solid color or block colors
    bool block_colors = false;                   // without a field: one color per cell block
    std::string field;
    int component = magnitude_component;
    ComplexPart complex_part = ComplexPart::Magnitude;

    size_t color_map = 0; // index into color_map_presets()
    ValueRange range;     // values mapped to the ends of the color map
    bool show_legend = true;

    // Bookkeeping for per-view coloring overrides: the SceneObject::version and harmonic state
    // when `range` was last synced to the object's fields.
    uint64_t synced_version = 0;
    bool synced_harmonic = false;

    bool active() const
    {
        return association.has_value();
    }
    // Same scalar values per vertex (color map and range may differ).
    bool same_values(const ColorBy& other) const
    {
        return association == other.association && field == other.field && component == other.component &&
               complex_part == other.complex_part;
    }
};

// Mutators for a ColorBy (used for both SceneObject::color and per-View overrides).
void apply_color_by(ColorBy& color, const proc::Mesh64& mesh, std::optional<FieldAssociation> association,
                    const std::string& field, int component, uint64_t version = 0, bool harmonic = false);
void apply_complex_part(ColorBy& color, const proc::Mesh64& mesh, ComplexPart part);
void apply_solid_coloring(ColorBy& color, bool block_colors);

// The field a ColorBy refers to: the point data array, or one per cell block
// (nullptr for blocks without the array). Empty if it does not exist.
std::vector<const Field*> find_fields(const proc::Mesh64& mesh, FieldAssociation association, const std::string& name);

// Range of the selected component over the whole mesh (all blocks for cell data).
ValueRange data_range(const proc::Mesh64& mesh, const ColorBy& color);

// One scalar per surface vertex of `geometry` (NaN where there is no value).
// Point data is looked up through the vertex's mesh node, cell data through
// the cell owning the vertex's face.
std::vector<float> vertex_scalars(const proc::Mesh64& mesh, const MeshGeometry& geometry, const ColorBy& color);
// The same for the vertices of the surface as it is drawn (MeshGeometry::display).
std::vector<float> display_scalars(const proc::Mesh64& mesh, const MeshGeometry& geometry, const ColorBy& color);

// The values of the per-cell geometry (vertex pulling): one per mesh node for point
// data, one per cell (global index over all blocks) for cell data (NaN where there
// is no value). Empty if not colored by a field.
std::vector<float> mesh_scalars(const proc::Mesh64& mesh, const ColorBy& color);

// "pointVectors", "pointVectors (Magnitude)", "pointVectors (Y)", "z (Real, Magnitude)".
std::string component_label(int component, size_t num_components);
std::string color_by_title(const ColorBy& color, size_t num_components, bool complex);
// What color_by_title() puts in parentheses ("Real, Magnitude"); empty for a plain scalar.
std::string color_by_details(const ColorBy& color, size_t num_components, bool complex);

} // namespace mesh_tools::viewer
