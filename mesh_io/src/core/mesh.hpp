#pragma once

#include "element_type.hpp"

#include <complex>
#include <cstdint>
#include <format>
#include <iostream>
#include <ranges>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <variant>
#include <vector>

namespace mesh_tools
{

struct Dynamic
{
};

using IndexVariant =
    std::variant<std::vector<int32_t>, std::vector<int64_t>, std::vector<uint64_t>, std::vector<uint32_t>>;
using CoordsVariant = std::variant<std::vector<float>, std::vector<double>>;
// One alternative per numeric VTU/VTK type (Int8 ... Float64), so data keeps its exact type
// through read / write (like numpy dtypes in meshio), plus complex<double>.
using DataVariant =
    std::variant<std::vector<int8_t>, std::vector<uint8_t>, std::vector<int16_t>, std::vector<uint16_t>,
                 std::vector<int32_t>, std::vector<uint32_t>, std::vector<int64_t>, std::vector<uint64_t>,
                 std::vector<float>, std::vector<double>, std::vector<std::complex<double>>>;

// Moved OUTSIDE of the Mesh class so it does not depend on template parameters.
// This allows seamless copying of maps between static and dynamic meshes.
struct Field
{
    std::string name;
    size_t num_components = 1;
    DataVariant data;
};

// VTU has no complex type, so complex fields are stored as two plain
// '<name>_real' / '<name>_imag' arrays. This merges such a pair back into a
// single complex<double> field under the base name. Both parts must be
// Float64 (or both Float32) with the same size and component count.
inline void merge_complex_fields(std::unordered_map<std::string, Field>& fields)
{
    std::vector<std::string> bases;
    for (const auto& [name, field] : fields)
    {
        constexpr std::string_view suffix = "_real";
        if (name.size() > suffix.size() && name.ends_with(suffix))
        {
            std::string base = name.substr(0, name.size() - suffix.size());
            if (fields.count(base + "_imag"))
            {
                bases.push_back(std::move(base));
            }
        }
    }

    for (const auto& base : bases)
    {
        Field& re = fields.at(base + "_real");
        Field& im = fields.at(base + "_imag");
        if (re.num_components != im.num_components)
        {
            throw std::runtime_error("Cannot merge complex field '" + base + "': component counts differ.");
        }

        const auto* re_d = std::get_if<std::vector<double>>(&re.data);
        const auto* im_d = std::get_if<std::vector<double>>(&im.data);
        const auto* re_f = std::get_if<std::vector<float>>(&re.data);
        const auto* im_f = std::get_if<std::vector<float>>(&im.data);

        std::vector<std::complex<double>> merged;
        auto fill = [&merged, &base](const auto& rv, const auto& iv) {
            if (rv.size() != iv.size())
            {
                throw std::runtime_error("Cannot merge complex field '" + base + "': size mismatch.");
            }
            merged.reserve(rv.size());
            for (size_t i = 0; i < rv.size(); ++i)
            {
                merged.emplace_back(rv[i], iv[i]);
            }
        };
        if (re_d && im_d)
        {
            fill(*re_d, *im_d);
        }
        else if (re_f && im_f)
        {
            fill(*re_f, *im_f);
        }
        else
        {
            throw std::runtime_error("Cannot merge complex field '" + base +
                                     "': parts must both be Float64 or both be Float32.");
        }

        Field field;
        field.name = base;
        field.num_components = re.num_components;
        field.data = DataVariant{std::move(merged)};
        fields.erase(base + "_real");
        fields.erase(base + "_imag");
        fields[base] = std::move(field);
    }
}

template <typename T, typename DynamicVariant>
using StorageFor = std::conditional_t<std::is_same_v<T, Dynamic>, DynamicVariant, std::vector<T>>;

template <class T> struct is_variant : std::false_type
{
};
template <class... Types> struct is_variant<std::variant<Types...>> : std::true_type
{
};

template <typename T_INDEX = Dynamic, typename T_COORDS = Dynamic> class Mesh
{
  public:
    using IndexStorage = StorageFor<T_INDEX, IndexVariant>;
    using CoordsStorage = StorageFor<T_COORDS, CoordsVariant>;

    struct CellBlock
    {
        std::string name;
        ElementType element_type;
        IndexStorage connectivity;
        std::unordered_map<std::string, Field> cell_data;
    };

    CoordsStorage points;
    std::vector<CellBlock> cell_blocks;
    std::unordered_map<std::string, Field> point_data;
    std::unordered_map<std::string, Field> field_data;

    template <typename T> std::vector<T>& get_point_field(const std::string& name)
    {
        return std::get<std::vector<T>>(point_data.at(name).data);
    }

    template <typename T> const std::vector<T>& get_point_field(const std::string& name) const
    {
        return std::get<std::vector<T>>(point_data.at(name).data);
    }

    template <typename T> std::vector<T>& get_cell_field(size_t block_index, const std::string& name)
    {
        return std::get<std::vector<T>>(cell_blocks.at(block_index).cell_data.at(name).data);
    }

    template <typename T> const std::vector<T>& get_cell_field(size_t block_index, const std::string& name) const
    {
        return std::get<std::vector<T>>(cell_blocks.at(block_index).cell_data.at(name).data);
    }

    // The geometry alone: points and cell blocks (name, type, connectivity), no point / cell /
    // field data (e.g. the fixed part of a time series).
    Mesh without_data() const
    {
        Mesh res;
        res.points = points;
        res.cell_blocks.reserve(cell_blocks.size());
        for (const auto& block : cell_blocks)
        {
            res.cell_blocks.push_back({block.name, block.element_type, block.connectivity, {}});
        }
        return res;
    }

    template <typename U_INDEX, typename U_COORDS> Mesh<U_INDEX, U_COORDS> cast() const
    {
        Mesh<U_INDEX, U_COORDS> res;
        res.points = cast_array<U_COORDS>(this->points);

        for (const auto& block : this->cell_blocks)
        {
            typename Mesh<U_INDEX, U_COORDS>::CellBlock new_block;
            new_block.name = block.name;
            new_block.element_type = block.element_type;
            new_block.connectivity = cast_array<U_INDEX>(block.connectivity);
            new_block.cell_data = block.cell_data;
            res.cell_blocks.push_back(std::move(new_block));
        }

        res.point_data = this->point_data;
        res.field_data = this->field_data;
        return res;
    }

    Mesh<Dynamic, Dynamic> to_dynamic() const
    {
        if constexpr (std::is_same_v<T_INDEX, Dynamic> && std::is_same_v<T_COORDS, Dynamic>)
        {
            return *this;
        }
        else
        {
            Mesh<Dynamic, Dynamic> res;
            res.points = wrap_in_variant<CoordsVariant>(this->points);

            for (const auto& block : this->cell_blocks)
            {
                typename Mesh<Dynamic, Dynamic>::CellBlock new_block;
                new_block.name = block.name;
                new_block.element_type = block.element_type;
                new_block.connectivity = wrap_in_variant<IndexVariant>(block.connectivity);
                new_block.cell_data = block.cell_data;
                res.cell_blocks.push_back(std::move(new_block));
            }

            res.point_data = this->point_data;
            res.field_data = this->field_data;
            return res;
        }
    }

    // Merges '<name>_real' / '<name>_imag' field pairs (as written by the VTU
    // writer for complex data) back into complex<double> fields, for point
    // data, every cell block, and field data.
    void merge_complex()
    {
        merge_complex_fields(point_data);
        for (auto& block : cell_blocks)
        {
            merge_complex_fields(block.cell_data);
        }
        merge_complex_fields(field_data);
    }

  private:
    template <typename T_OUT, typename T_IN_CONTAINER>
    static std::vector<T_OUT> cast_array(const T_IN_CONTAINER& in_data)
    {
        if constexpr (is_variant<T_IN_CONTAINER>::value)
        {
            return std::visit(
                [](const auto& vec) -> std::vector<T_OUT> {
                    using T_IN = typename std::decay_t<decltype(vec)>::value_type;
                    if constexpr (std::is_same_v<T_IN, T_OUT>)
                    {
                        return vec;
                    }
                    else if constexpr (std::is_constructible_v<T_OUT, T_IN>)
                    {
                        std::vector<T_OUT> casted;
                        casted.reserve(vec.size());
                        for (const auto& val : vec)
                        {
                            casted.push_back(static_cast<T_OUT>(val));
                        }
                        return casted;
                    }
                    else
                    {
                        throw std::runtime_error("Incompatible field cast requested.");
                    }
                },
                in_data);
        }
        else
        {
            using T_IN = typename T_IN_CONTAINER::value_type;
            if constexpr (std::is_same_v<T_IN, T_OUT>)
            {
                return in_data;
            }
            else if constexpr (std::is_constructible_v<T_OUT, T_IN>)
            {
                std::vector<T_OUT> casted;
                casted.reserve(in_data.size());
                for (const auto& val : in_data)
                {
                    casted.push_back(static_cast<T_OUT>(val));
                }
                return casted;
            }
            else
            {
                throw std::runtime_error("Incompatible field cast requested.");
            }
        }
    }

    template <typename TargetVariant, typename T_IN_CONTAINER>
    static TargetVariant wrap_in_variant(const T_IN_CONTAINER& in_data)
    {
        if constexpr (is_variant<T_IN_CONTAINER>::value)
        {
            return std::visit([](const auto& vec) -> TargetVariant { return wrap_vector<TargetVariant>(vec); },
                              in_data);
        }
        else
        {
            return wrap_vector<TargetVariant>(in_data);
        }
    }

    template <typename TargetVariant, typename T_VEC> static TargetVariant wrap_vector(const T_VEC& vec)
    {
        using T = typename T_VEC::value_type;
        if constexpr (std::is_constructible_v<TargetVariant, std::vector<T>>)
        {
            return TargetVariant{vec};
        }
        else
        {
            if constexpr (std::is_same_v<TargetVariant, CoordsVariant>)
            {
                return TargetVariant{std::vector<double>(vec.begin(), vec.end())};
            }
            else if constexpr (std::is_same_v<TargetVariant, IndexVariant>)
            {
                return TargetVariant{std::vector<int64_t>(vec.begin(), vec.end())};
            }
            else
            {
                return TargetVariant{std::vector<double>(vec.begin(), vec.end())};
            }
        }
    }
};

using DynamicMesh = Mesh<Dynamic, Dynamic>;

inline Mesh<int64_t, double> generate_primitive_mesh(ElementType element_type)
{

    Mesh<int64_t, double> result;
    Mesh<int64_t, double>::CellBlock cellblock;
    cellblock.element_type = element_type;
    cellblock.connectivity.resize(element_type.num_linear_nodes);
    for (int64_t i = 0; i < static_cast<int64_t>(element_type.num_linear_nodes); ++i)
    {
        cellblock.connectivity[static_cast<size_t>(i)] = i;
    }

    result.points.resize(element_type.num_linear_nodes * 3, 0.0);

    if (element_type.dim == 0)
    {
        result.cell_blocks.push_back(cellblock);
        return result;
    }

    result.points[3] = 1; // node 1 = (1,0,0); node 0 stays at the origin
    if (element_type.dim == 1)
    {
        result.cell_blocks.push_back(cellblock);
        return result;
    }

    size_t nodes = 2;
    for (uint8_t i = 0; i < element_type.dim - 1; i++)
    {
        bool is_prism = (element_type.topology_bits >> i) & 1;
        if (is_prism)
        {
            for (size_t j = 0; j < nodes; j++)
            {
                result.points[nodes * 3 + j * 3 + 0] = result.points[j * 3 + 0];
                result.points[nodes * 3 + j * 3 + 1] = result.points[j * 3 + 1];
                result.points[nodes * 3 + j * 3 + 2] = result.points[j * 3 + 2];
                result.points[nodes * 3 + j * 3 + i + 1] = 1;
            }
            nodes *= 2;
        }
        else
        {
            result.points[nodes * 3 + i + 1] = 1;
            nodes++;
        }
    }

    result.cell_blocks.push_back(cellblock);

    return result;
}

} // namespace mesh_tools

template <typename T_INDEX, typename T_COORDS> struct std::formatter<mesh_tools::Mesh<T_INDEX, T_COORDS>>
{
    constexpr auto parse(std::format_parse_context& ctx)
    {
        return ctx.begin();
    }

    auto format(const mesh_tools::Mesh<T_INDEX, T_COORDS>& mesh, std::format_context& ctx) const
    {
        // Helper to extract size safely whether the container is a std::variant or std::vector
        auto get_size = [](const auto& storage) -> size_t {
            if constexpr (mesh_tools::is_variant<std::decay_t<decltype(storage)>>::value)
            {
                return std::visit([](const auto& vec) { return vec.size(); }, storage);
            }
            else
            {
                return storage.size();
            }
        };

        auto out = std::format_to(ctx.out(), "<mesh_tools::Mesh object>\n");
        out = std::format_to(out, "  Number of points: {}\n", get_size(mesh.points) / 3);

        size_t total_cells = 0;
        for (const auto& block : mesh.cell_blocks)
        {
            if (block.element_type.num_linear_nodes > 0)
            {
                total_cells += get_size(block.connectivity) / block.element_type.num_linear_nodes;
            }
        }

        if (total_cells == 0)
        {
            out = std::format_to(out, "  Number of cells: 0\n");
        }
        else
        {
            out = std::format_to(out, "  Number of cells:\n");
            for (const auto& block : mesh.cell_blocks)
            {
                if (block.element_type.num_linear_nodes > 0)
                {
                    size_t num_cells = get_size(block.connectivity) / block.element_type.num_linear_nodes;
                    out = std::format_to(out, "    {}: {}\n", block.element_type.get_friendly_name(), num_cells);
                }
            }
        }
        return out;
    }
};
