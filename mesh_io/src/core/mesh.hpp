#pragma once

#include "element_type.hpp"

#include <cstdint>
#include <format>
#include <iostream>
#include <string>
#include <vector>
#include <variant>
#include <unordered_map>
#include <complex>
#include <type_traits>
#include <stdexcept>

namespace mesh_tools
{

struct Dynamic {};

using IndexVariant = std::variant<std::vector<int32_t>, std::vector<int64_t>>;
using CoordsVariant = std::variant<std::vector<float>, std::vector<double>>;
using DataVariant = std::variant<
    std::vector<int8_t>, std::vector<uint8_t>,
    std::vector<int32_t>, std::vector<int64_t>, 
    std::vector<float>, std::vector<double>, 
    std::vector<std::complex<double>>
>;

// Moved OUTSIDE of the Mesh class so it does not depend on template parameters.
// This allows seamless copying of maps between static and dynamic meshes.
struct Field {
    std::string name;
    size_t num_components = 1;
    DataVariant data;          
};

template <typename T, typename DynamicVariant>
using StorageFor = std::conditional_t<std::is_same_v<T, Dynamic>, DynamicVariant, std::vector<T>>;

template<class T> struct is_variant : std::false_type {};
template<class... Types> struct is_variant<std::variant<Types...>> : std::true_type {};

template <typename T_INDEX = Dynamic, typename T_COORDS = Dynamic>
class Mesh
{
  public:
    using IndexStorage  = StorageFor<T_INDEX, IndexVariant>;
    using CoordsStorage = StorageFor<T_COORDS, CoordsVariant>;

    struct CellBlock {
        std::string name;
        ElementType element_type;
        IndexStorage connectivity;
        std::unordered_map<std::string, Field> cell_data;
    };

    CoordsStorage points;
    std::vector<CellBlock> cell_blocks;
    std::unordered_map<std::string, Field> point_data;
    std::unordered_map<std::string, Field> field_data;

    template <typename T>
    std::vector<T>& get_point_field(const std::string& name) {
        return std::get<std::vector<T>>(point_data.at(name).data);
    }

    template <typename T>
    const std::vector<T>& get_point_field(const std::string& name) const {
        return std::get<std::vector<T>>(point_data.at(name).data);
    }

    template <typename T>
    std::vector<T>& get_cell_field(size_t block_index, const std::string& name) {
        return std::get<std::vector<T>>(cell_blocks.at(block_index).cell_data.at(name).data);
    }

    template <typename T>
    const std::vector<T>& get_cell_field(size_t block_index, const std::string& name) const {
        return std::get<std::vector<T>>(cell_blocks.at(block_index).cell_data.at(name).data);
    }

    template <typename U_INDEX, typename U_COORDS>
    Mesh<U_INDEX, U_COORDS> cast() const {
        Mesh<U_INDEX, U_COORDS> res;
        res.points = cast_array<U_COORDS>(this->points);

        for (const auto& block : this->cell_blocks) {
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

    Mesh<Dynamic, Dynamic> to_dynamic() const {
        if constexpr (std::is_same_v<T_INDEX, Dynamic> && std::is_same_v<T_COORDS, Dynamic>) {
            return *this;
        } else {
            Mesh<Dynamic, Dynamic> res;
            res.points = wrap_in_variant<CoordsVariant>(this->points);

            for (const auto& block : this->cell_blocks) {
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

  private:
    template <typename T_OUT, typename T_IN_CONTAINER>
    static std::vector<T_OUT> cast_array(const T_IN_CONTAINER& in_data) {
        if constexpr (is_variant<T_IN_CONTAINER>::value) {
            return std::visit([](const auto& vec) -> std::vector<T_OUT> {
                using T_IN = typename std::decay_t<decltype(vec)>::value_type;
                if constexpr (std::is_same_v<T_IN, T_OUT>) return vec; 
                else if constexpr (std::is_constructible_v<T_OUT, T_IN>) {
                    std::vector<T_OUT> casted; casted.reserve(vec.size());
                    for (const auto& val : vec) casted.push_back(static_cast<T_OUT>(val));
                    return casted;
                } else throw std::runtime_error("Incompatible field cast requested.");
            }, in_data);
        } else {
            using T_IN = typename T_IN_CONTAINER::value_type;
            if constexpr (std::is_same_v<T_IN, T_OUT>) return in_data; 
            else if constexpr (std::is_constructible_v<T_OUT, T_IN>) {
                std::vector<T_OUT> casted; casted.reserve(in_data.size());
                for (const auto& val : in_data) casted.push_back(static_cast<T_OUT>(val));
                return casted;
            } else throw std::runtime_error("Incompatible field cast requested.");
        }
    }

    template <typename TargetVariant, typename T_IN_CONTAINER>
    static TargetVariant wrap_in_variant(const T_IN_CONTAINER& in_data) {
        if constexpr (is_variant<T_IN_CONTAINER>::value) {
            return std::visit([](const auto& vec) -> TargetVariant {
                return wrap_vector<TargetVariant>(vec);
            }, in_data);
        } else {
            return wrap_vector<TargetVariant>(in_data);
        }
    }

    template <typename TargetVariant, typename T_VEC>
    static TargetVariant wrap_vector(const T_VEC& vec) {
        using T = typename T_VEC::value_type;
        if constexpr (std::is_constructible_v<TargetVariant, std::vector<T>>) {
            return TargetVariant{vec};
        } else {
            if constexpr (std::is_same_v<TargetVariant, CoordsVariant>) {
                return TargetVariant{std::vector<double>(vec.begin(), vec.end())};
            } else if constexpr (std::is_same_v<TargetVariant, IndexVariant>) {
                return TargetVariant{std::vector<int64_t>(vec.begin(), vec.end())};
            } else {
                return TargetVariant{std::vector<double>(vec.begin(), vec.end())};
            }
        }
    }
};

using DynamicMesh = Mesh<Dynamic, Dynamic>;

} // namespace mesh_tools

template <typename T_INDEX, typename T_COORDS>
struct std::formatter<mesh_tools::Mesh<T_INDEX, T_COORDS>>
{
    constexpr auto parse(std::format_parse_context& ctx)
    {
        return ctx.begin();
    }

    auto format(const mesh_tools::Mesh<T_INDEX, T_COORDS>& mesh, std::format_context& ctx) const
    {
        // Helper to extract size safely whether the container is a std::variant or std::vector
        auto get_size = [](const auto& storage) -> size_t {
            if constexpr (mesh_tools::is_variant<std::decay_t<decltype(storage)>>::value) {
                return std::visit([](const auto& vec) { return vec.size(); }, storage);
            } else {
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