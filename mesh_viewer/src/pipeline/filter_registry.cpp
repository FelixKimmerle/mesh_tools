#include "filters.hpp"

namespace mesh_tools::viewer
{

const char* to_string(DataKind kind)
{
    switch (kind)
    {
    case DataKind::Mesh:
        return "mesh";
    case DataKind::Glyphs:
        return "glyphs";
    }
    return "?";
}

// Every filter type, in menu order. Add new filters here.
const std::vector<FilterType>& filter_types()
{
    static const std::vector<FilterType> types = {
        {"Gradient", "Gradient of a point scalar (new vector array)", {DataKind::Mesh}, make_gradient_filter},
        {"Curl", "Curl (rot) of a 3D point vector field", {DataKind::Mesh}, make_curl_filter},
        {"Divergence", "Divergence of a point vector field", {DataKind::Mesh}, make_divergence_filter},
        {"Magnitude", "L2 magnitude of a point or cell array", {DataKind::Mesh}, make_magnitude_filter},
        {"Cell to Point", "Average a cell data array onto points", {DataKind::Mesh}, make_cell_to_point_filter},
        {"Point to Cell", "Average a point data array onto cells", {DataKind::Mesh}, make_point_to_cell_filter},
        {"Glyphs", "Arrows for a vector array, thinned out evenly", {DataKind::Mesh}, make_glyph_filter},
        {"Normal Glyphs", "Outward surface normals (faces or vertices) as arrows", {DataKind::Mesh},
         make_normal_glyph_filter},
        {"Warp by Vector", "Displace vertices along a point vector field", {DataKind::Mesh}, make_warp_filter},
        {"Threshold", "Extract cells whose scalar value lies in [min, max]", {DataKind::Mesh}, make_threshold_filter},
        {"Extract Surface", "Extract the outer boundary surface of a mesh", {DataKind::Mesh},
         make_extract_surface_filter},
        {"Triangulate", "Split cells into triangles / tetrahedra", {DataKind::Mesh}, make_triangulate_filter},
        {"Refine Uniform", "Subdivide every surface cell uniformly", {DataKind::Mesh}, make_refine_filter},
        {"Flip Orientation", "Reverse surface cell normals", {DataKind::Mesh}, make_flip_orientation_filter},
    };
    return types;
}

const FilterType* find_filter_type(std::string_view name)
{
    for (const auto& t : filter_types())
    {
        if (name == t.name)
        {
            return &t;
        }
    }
    return nullptr;
}

} // namespace mesh_tools::viewer
