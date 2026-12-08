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
        {"Gradient",
         "Gradient of a point data scalar (new vector array on a copy of the mesh)",
         {DataKind::Mesh},
         make_gradient_filter},
        {"Glyphs", "Arrows for a vector array, thinned out evenly", {DataKind::Mesh}, make_glyph_filter},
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
