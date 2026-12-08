#pragma once

// DataArrays of VTU files: the numeric types, decoding an array (ascii, binary,
// appended) into one of the mesh's variant arrays, and concatenating arrays of
// several pieces / blocks. Internal to the VTU reader / writer.

#include "vtu_binary.hpp"

#include <mesh.hpp>
#include <pugixml.hpp>

#include <cctype>
#include <charconv>
#include <cstdint>
#include <cstring>
#include <format>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>
#include <vector>

namespace mesh_tools::io::vtu::detail
{

// The VTU type name of a C++ numeric type.
template <typename T> const char* vtu_type_str()
{
    if constexpr (std::is_same_v<T, int8_t>)
    {
        return "Int8";
    }
    if constexpr (std::is_same_v<T, uint8_t>)
    {
        return "UInt8";
    }
    if constexpr (std::is_same_v<T, int16_t>)
    {
        return "Int16";
    }
    if constexpr (std::is_same_v<T, uint16_t>)
    {
        return "UInt16";
    }
    if constexpr (std::is_same_v<T, int32_t>)
    {
        return "Int32";
    }
    if constexpr (std::is_same_v<T, uint32_t>)
    {
        return "UInt32";
    }
    if constexpr (std::is_same_v<T, int64_t>)
    {
        return "Int64";
    }
    if constexpr (std::is_same_v<T, uint64_t>)
    {
        return "UInt64";
    }
    if constexpr (std::is_same_v<T, float>)
    {
        return "Float32";
    }
    if constexpr (std::is_same_v<T, double>)
    {
        return "Float64";
    }
    throw std::runtime_error("Unsupported VTU type mapping.");
}

// Calls fn(std::type_identity<T>{}) with the C++ type of a VTU numeric type
// name. Returns false for non-numeric types (String, Bit, ...).
template <typename Fn> bool visit_vtu_type(std::string_view type, Fn&& fn)
{
    if (type == "Int8" || type == "Char")
    {
        fn(std::type_identity<int8_t>{});
    }
    else if (type == "UInt8")
    {
        fn(std::type_identity<uint8_t>{});
    }
    else if (type == "Int16")
    {
        fn(std::type_identity<int16_t>{});
    }
    else if (type == "UInt16")
    {
        fn(std::type_identity<uint16_t>{});
    }
    else if (type == "Int32")
    {
        fn(std::type_identity<int32_t>{});
    }
    else if (type == "UInt32")
    {
        fn(std::type_identity<uint32_t>{});
    }
    else if (type == "Int64")
    {
        fn(std::type_identity<int64_t>{});
    }
    else if (type == "UInt64")
    {
        fn(std::type_identity<uint64_t>{});
    }
    else if (type == "Float32")
    {
        fn(std::type_identity<float>{});
    }
    else if (type == "Float64")
    {
        fn(std::type_identity<double>{});
    }
    else
    {
        return false;
    }
    return true;
}

template <typename T> std::vector<T> bytes_to_vector(std::vector<unsigned char>& bytes, const BinaryLayout& layout)
{
    if (bytes.size() % sizeof(T) != 0)
    {
        throw std::runtime_error("VTU data size is not a multiple of its element size.");
    }
    const size_t count = bytes.size() / sizeof(T);
    if (layout.big_endian != host_is_big_endian() && sizeof(T) > 1)
    {
        byteswap_inplace(bytes.data(), sizeof(T), count);
    }
    std::vector<T> out(count);
    if (count)
    {
        std::memcpy(out.data(), bytes.data(), bytes.size());
    }
    return out;
}

// Parses whitespace separated ASCII values. Accepts nan / inf for floats.
template <typename T> std::vector<T> parse_ascii(std::string_view text)
{
    std::vector<T> out;
    size_t pos = 0;
    while (pos < text.size())
    {
        while (pos < text.size() && std::isspace(static_cast<unsigned char>(text[pos])))
        {
            ++pos;
        }
        if (pos >= text.size())
        {
            break;
        }
        size_t end = pos;
        while (end < text.size() && !std::isspace(static_cast<unsigned char>(text[end])))
        {
            ++end;
        }
        std::string_view token = text.substr(pos, end - pos);
        if (!token.empty() && token.front() == '+')
        {
            token.remove_prefix(1);
        }

        T value{};
        const auto [ptr, ec] = std::from_chars(token.data(), token.data() + token.size(), value);
        if (ec != std::errc{} || ptr != token.data() + token.size())
        {
            if constexpr (std::is_integral_v<T>)
            {
                // Integer arrays occasionally contain values like "1.0e+00".
                double d = 0.0;
                const auto [dptr, dec] = std::from_chars(token.data(), token.data() + token.size(), d);
                if (dec == std::errc{} && dptr == token.data() + token.size())
                {
                    value = static_cast<T>(d);
                }
                else
                {
                    throw std::runtime_error(std::format("Invalid ASCII value '{}' in VTU file.", token));
                }
            }
            else
            {
                throw std::runtime_error(std::format("Invalid ASCII value '{}' in VTU file.", token));
            }
        }
        out.push_back(value);
        pos = end;
    }
    return out;
}

// Puts `values` into the variant, keeping the exact type when the variant has
// it, otherwise widening (integers -> int64, anything -> double).
template <typename VariantType, typename T> VariantType to_variant(std::vector<T>&& values)
{
    if constexpr (std::is_constructible_v<VariantType, std::vector<T>>)
    {
        return VariantType{std::move(values)};
    }
    else if constexpr (std::is_integral_v<T> && std::is_constructible_v<VariantType, std::vector<int64_t>>)
    {
        return VariantType{std::vector<int64_t>(values.begin(), values.end())};
    }
    else if constexpr (std::is_constructible_v<VariantType, std::vector<double>>)
    {
        return VariantType{std::vector<double>(values.begin(), values.end())};
    }
    else
    {
        throw std::runtime_error("VTU data type cannot be stored in this array type.");
    }
}

template <typename T> std::vector<T> cast_vector(const auto& values)
{
    return std::vector<T>(values.begin(), values.end());
}

// Everything needed to decode DataArrays of one file.
struct ReadContext
{
    BinaryLayout layout;
    std::string_view appended_base64; // after the '_' marker
    std::string_view appended_raw;    // after the '_' marker
};

inline std::string describe_array(pugi::xml_node array_node)
{
    return std::format("DataArray '{}' (type {}, format {})", array_node.attribute("Name").value(),
                       array_node.attribute("type").value(), array_node.attribute("format").value());
}

// Decodes a DataArray into VariantType. Throws for unsupported types / formats.
template <typename VariantType> VariantType read_array(pugi::xml_node array_node, const ReadContext& ctx)
{
    const std::string_view type = array_node.attribute("type").value();
    const std::string_view format = array_node.attribute("format").value();

    std::optional<VariantType> result;
    const bool numeric = visit_vtu_type(type, [&]<typename T>(std::type_identity<T>) {
        if (format == "ascii")
        {
            result = to_variant<VariantType>(parse_ascii<T>(array_node.child_value()));
            return;
        }

        std::vector<unsigned char> bytes;
        if (format == "binary")
        {
            bytes = read_binary_base64(array_node.child_value(), ctx.layout);
        }
        else if (format == "appended")
        {
            const size_t offset = array_node.attribute("offset").as_ullong();
            const std::string_view appended = ctx.appended_raw.empty() ? ctx.appended_base64 : ctx.appended_raw;
            if (offset > appended.size())
            {
                throw std::runtime_error("Appended offset is out of bounds.");
            }
            bytes = ctx.appended_raw.empty() ? read_binary_base64(appended.substr(offset), ctx.layout)
                                             : read_binary_raw(appended.substr(offset), ctx.layout);
        }
        else
        {
            throw std::runtime_error(std::format("Unsupported VTU DataArray format '{}'.", format));
        }

        result = to_variant<VariantType>(bytes_to_vector<T>(bytes, ctx.layout));
    });

    if (!numeric)
    {
        throw std::runtime_error(std::format("Unsupported VTU data type '{}'.", type));
    }
    return std::move(*result);
}

// Reads an integer array (connectivity, offsets, types) as std::vector<T>.
template <typename T> std::vector<T> read_int_array(pugi::xml_node array_node, const ReadContext& ctx)
{
    using IntVariant =
        std::variant<std::vector<int8_t>, std::vector<uint8_t>, std::vector<int16_t>, std::vector<uint16_t>,
                     std::vector<int32_t>, std::vector<uint32_t>, std::vector<int64_t>, std::vector<uint64_t>>;
    const IntVariant v = read_array<IntVariant>(array_node, ctx);
    return std::visit([](const auto& values) { return cast_vector<T>(values); }, v);
}

// Concatenate variants into one flat array. All parts must hold the same
// alternative; used for merging per-piece / per-block data.
template <typename VariantType> VariantType concat_variants(const std::vector<const VariantType*>& parts)
{
    if (parts.empty())
    {
        throw std::runtime_error("Cannot concatenate zero data arrays.");
    }
    for (const auto* p : parts)
    {
        if (p->index() != parts.front()->index())
        {
            throw std::runtime_error("Cannot concatenate data arrays of different types.");
        }
    }

    return std::visit(
        [&parts](const auto& first) -> VariantType {
            using T = typename std::decay_t<decltype(first)>::value_type;
            std::vector<T> out;
            size_t total = 0;
            for (const auto* p : parts)
            {
                total += std::get<std::vector<T>>(*p).size();
            }
            out.reserve(total);
            for (const auto* p : parts)
            {
                const auto& v = std::get<std::vector<T>>(*p);
                out.insert(out.end(), v.begin(), v.end());
            }
            return VariantType{std::move(out)};
        },
        *parts.front());
}

// Same for the alternatives held by a list of variants.
template <typename VariantType> VariantType concat_variants(const std::vector<VariantType>& parts)
{
    std::vector<const VariantType*> pointers;
    pointers.reserve(parts.size());
    for (const auto& p : parts)
    {
        pointers.push_back(&p);
    }
    return concat_variants(pointers);
}

} // namespace mesh_tools::io::vtu::detail
