#include <formats/io_vtu.hpp>
#include <iostream>
#include <mesh.hpp>
#include <mesh_io.hpp>

#include <algorithm>
#include <complex>
#include <cstdint>
#include <cstring>
#include <format>
#include <limits>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <base64.h>
#include <pugixml.hpp>
#include <zlib.h>

namespace mesh_tools::io::vtu
{
namespace
{

template <typename T> const char* vtu_type_str()
{
    if constexpr (std::is_same_v<T, int8_t>)
        return "Int8";
    if constexpr (std::is_same_v<T, uint8_t>)
        return "UInt8";
    if constexpr (std::is_same_v<T, int32_t>)
        return "Int32";
    if constexpr (std::is_same_v<T, uint32_t>)
        return "UInt32";
    if constexpr (std::is_same_v<T, int64_t>)
        return "Int64";
    if constexpr (std::is_same_v<T, uint64_t>)
        return "UInt64";
    if constexpr (std::is_same_v<T, float>)
        return "Float32";
    if constexpr (std::is_same_v<T, double>)
        return "Float64";
    throw std::runtime_error("Unsupported VTU type mapping.");
}

enum class VTK_ElementType : uint8_t
{
    VERTEX = 1,
    POLY_VERTEX,
    LINE,
    POLY_LINE,
    TRIANGLE,
    TRIANGLE_STRIP,
    POLYGON,
    PIXEL,
    QUAD,
    TETRA,
    VOXEL,
    HEXAHEDRON,
    WEDGE,
    PYRAMID,
    PENTAGONAL_PRISM,
    HEXAGONAL_PRISM,
    END_OF_ENUM,
};

[[nodiscard]] constexpr std::optional<VTK_ElementType> to_vtk_element_type(uint8_t raw_value) noexcept
{
    constexpr uint8_t kMin = static_cast<uint8_t>(VTK_ElementType::VERTEX);
    constexpr uint8_t kMax = static_cast<uint8_t>(VTK_ElementType::END_OF_ENUM) - 1;

    if (raw_value >= kMin && raw_value <= kMax)
    {
        return static_cast<VTK_ElementType>(raw_value);
    }
    return std::nullopt;
}

[[nodiscard]] ElementType vtk_to_element(VTK_ElementType vtk_type)
{
    using namespace elements;
    switch (vtk_type)
    {
    case VTK_ElementType::VERTEX:
        return Point;
    case VTK_ElementType::LINE:
        return Line;
    case VTK_ElementType::TRIANGLE:
        return Triangle;
    case VTK_ElementType::QUAD:
    case VTK_ElementType::PIXEL:
        return Quad;
    case VTK_ElementType::TETRA:
        return Tet;
    case VTK_ElementType::HEXAHEDRON:
    case VTK_ElementType::VOXEL:
        return Hex;
    case VTK_ElementType::WEDGE:
        return Wedge;
    case VTK_ElementType::PYRAMID:
        return Pyramid;
    default:
        throw std::runtime_error(std::format("Unsupported VTK cell type: {}", std::to_underlying(vtk_type)));
    }
}

VTK_ElementType element_to_vtk(const ElementType& el, bool use_pixel_voxel)
{
    using namespace elements;
    if (el.order == 1)
    {
        if (el.dim == 0)
            return VTK_ElementType::VERTEX;
        if (el.dim == 1)
            return VTK_ElementType::LINE;
        if (el.dim == 2)
        {
            if (el.topology_bits == Triangle.topology_bits)
                return VTK_ElementType::TRIANGLE;
            if (el.topology_bits == Quad.topology_bits)
                return use_pixel_voxel ? VTK_ElementType::PIXEL : VTK_ElementType::QUAD;
        }
        if (el.dim == 3)
        {
            if (el.topology_bits == Tet.topology_bits)
                return VTK_ElementType::TETRA;
            if (el.topology_bits == Pyramid.topology_bits)
                return VTK_ElementType::PYRAMID;
            if (el.topology_bits == Wedge.topology_bits)
                return VTK_ElementType::WEDGE;
            if (el.topology_bits == Hex.topology_bits)
                return use_pixel_voxel ? VTK_ElementType::VOXEL : VTK_ElementType::HEXAHEDRON;
        }
    }
    throw std::runtime_error(std::format("Unsupported ElementType for VTU export: {}", el.get_friendly_name()));
}

// Internal node order is defined by generate_primitive_mesh():
//   prism step duplicates the base cell:  [b0..bn, b0+e_z..bn+e_z]
//   quad/hex base in "prism order":       (0,0) (1,0) (0,1) (1,1)
// This matches the VTK PIXEL/VOXEL bit order (x fastest), so only the
// elements VTK walks as a ring (QUAD/PYRAMID/HEXAHEDRON) need a permutation.
// All non-identity entries are involutions -> one table for both directions.
std::span<const int> get_vtk_permutation(VTK_ElementType vtk_type)
{
    static constexpr int quad[] = {0, 1, 3, 2};
    static constexpr int pyramid[] = {0, 1, 3, 2, 4};
    static constexpr int hexahedron[] = {0, 1, 3, 2, 4, 5, 7, 6};
    switch (vtk_type)
    {
    case VTK_ElementType::QUAD:
        return quad;
    case VTK_ElementType::PYRAMID:
        return pyramid;
    case VTK_ElementType::HEXAHEDRON:
        return hexahedron;
    default:
        return {}; // VERTEX, LINE, TRIANGLE, TETRA, WEDGE, PIXEL, VOXEL: identity
    }
}

// Types that map 1:1 onto one of our element types (possibly permuted).
// Everything else is a compound type that must be decomposed.
constexpr bool is_direct_vtk_type(VTK_ElementType t)
{
    switch (t)
    {
    case VTK_ElementType::VERTEX:
    case VTK_ElementType::LINE:
    case VTK_ElementType::TRIANGLE:
    case VTK_ElementType::PIXEL:
    case VTK_ElementType::QUAD:
    case VTK_ElementType::TETRA:
    case VTK_ElementType::VOXEL:
    case VTK_ElementType::HEXAHEDRON:
    case VTK_ElementType::WEDGE:
    case VTK_ElementType::PYRAMID:
        return true;
    default:
        return false;
    }
}

// Decomposition of one compound VTK cell into cells of a supported element
// type. Child node indices are 0-based within the parent cell's slice of
// the connectivity array, already in our internal node order.
struct DecomposedCell
{
    ElementType element;
    std::vector<std::vector<int64_t>> children;
};

DecomposedCell decompose_vtk_cell(VTK_ElementType t, size_t n_in)
{
    using namespace elements;
    switch (t)
    {
    case VTK_ElementType::POLY_VERTEX:
    {
        DecomposedCell d{Point, {}};
        d.children.reserve(n_in);
        for (size_t k = 0; k < n_in; ++k)
            d.children.push_back({static_cast<int64_t>(k)});
        return d;
    }
    case VTK_ElementType::POLY_LINE:
    {
        if (n_in < 2)
            throw std::runtime_error("VTK_POLY_LINE needs at least 2 points.");
        DecomposedCell d{Line, {}};
        d.children.reserve(n_in - 1);
        for (size_t k = 0; k + 1 < n_in; ++k)
            d.children.push_back({static_cast<int64_t>(k), static_cast<int64_t>(k + 1)});
        return d;
    }
    case VTK_ElementType::TRIANGLE_STRIP:
    {
        if (n_in < 3)
            throw std::runtime_error("VTK_TRIANGLE_STRIP needs at least 3 points.");
        DecomposedCell d{Triangle, {}};
        d.children.reserve(n_in - 2);
        for (size_t k = 0; k + 2 < n_in; ++k)
        {
            // The first two nodes alternate so all triangles keep the same
            // winding along the strip.
            if (k % 2 == 0)
                d.children.push_back({static_cast<int64_t>(k), static_cast<int64_t>(k + 1),
                                     static_cast<int64_t>(k + 2)});
            else
                d.children.push_back({static_cast<int64_t>(k + 1), static_cast<int64_t>(k),
                                     static_cast<int64_t>(k + 2)});
        }
        return d;
    }
    case VTK_ElementType::PENTAGONAL_PRISM:
    {
        if (n_in != 10)
            throw std::runtime_error("VTK_PENTAGONAL_PRISM must have 10 nodes.");
        // VTK order: base ring 0-4, then top ring 5-9 (same for each node).
        // Fan-triangulate the ring from node 0 -> 3 wedges.
        return {Wedge, {{0, 1, 2, 5, 6, 7}, {0, 2, 3, 5, 7, 8}, {0, 3, 4, 5, 8, 9}}};
    }
    case VTK_ElementType::HEXAGONAL_PRISM:
    {
        if (n_in != 12)
            throw std::runtime_error("VTK_HEXAGONAL_PRISM must have 12 nodes.");
        // VTK order: base ring 0-5, then top ring 6-11.
        // Fan-triangulate the ring from node 0 -> 4 wedges.
        return {Wedge, {{0, 1, 2, 6, 7, 8},
                        {0, 2, 3, 6, 8, 9},
                        {0, 3, 4, 6, 9, 10},
                        {0, 4, 5, 6, 10, 11}}};
    }
    case VTK_ElementType::POLYGON:
        // TODO: fan triangulation + convexity check
        throw std::runtime_error("VTK_POLYGON is not supported yet.");
    default:
        throw std::runtime_error(
            std::format("Unsupported VTK cell type: {}", std::to_underlying(t)));
    }
}

// VTK (vtkXMLWriter) compressed layout:
//   [num_blocks][block_size][uncompressed size of last block][compressed size of each block]
// i.e. 3 + num_blocks header words, with the data chunked at VTK_BLOCK_SIZE bytes.
constexpr uint32_t VTK_BLOCK_SIZE = 32768;   // vtkXMLWriter default
constexpr size_t VTK_COMP_FIXED_WORDS = 3;   // words before the per-block sizes

std::vector<unsigned char> decode_and_decompress(std::string_view base64_str, bool is_compressed)
{
    std::string raw_base64;
    raw_base64.reserve(base64_str.size());
    for (char c : base64_str)
    {
        if (!std::isspace(static_cast<unsigned char>(c)))
            raw_base64.push_back(c);
    }

    std::string decoded = base64_decode(raw_base64);

    if (!is_compressed)
    {
        if (decoded.size() < 4)
            throw std::runtime_error("Invalid uncompressed binary VTU data.");
        uint32_t size = 0;
        std::memcpy(&size, decoded.data(), 4);
        if (decoded.size() < size_t{4} + size)
            throw std::runtime_error("VTU payload truncated.");
        return std::vector<unsigned char>(decoded.begin() + 4, decoded.begin() + 4 + size);
    }

    if (decoded.size() < 4)
        throw std::runtime_error("Decoded VTK data too small for header.");
    uint32_t nb = 0;
    std::memcpy(&nb, decoded.data(), 4);
    const size_t header_bytes = (VTK_COMP_FIXED_WORDS + nb) * sizeof(uint32_t);
    if (decoded.size() < header_bytes)
        throw std::runtime_error("Decoded VTK data too small for header.");

    std::vector<uint32_t> header(VTK_COMP_FIXED_WORDS + nb);
    std::memcpy(header.data(), decoded.data(), header_bytes);
    const uint32_t block_size = header[1], last_size = header[2];

    std::vector<unsigned char> out(nb ? size_t(nb - 1) * block_size + last_size : 0);
    const unsigned char* src = reinterpret_cast<const unsigned char*>(decoded.data()) + header_bytes;
    for (uint32_t b = 0; b < nb; ++b)
    {
        const size_t chunk = (b + 1 == nb) ? last_size : block_size;
        unsigned long dest_len = chunk;
        if (uncompress(out.data() + size_t(b) * block_size, &dest_len, src,
                       header[VTK_COMP_FIXED_WORDS + b]) != Z_OK || dest_len != chunk)
            throw std::runtime_error("ZLib decompression failed.");
        src += header[VTK_COMP_FIXED_WORDS + b];
    }
    return out;
}

std::string compress_and_encode(const unsigned char* data, size_t num_bytes, bool compress_data)
{
    if (!compress_data)
    {
        uint32_t size = static_cast<uint32_t>(num_bytes);
        std::vector<unsigned char> buffer(4 + num_bytes);
        std::memcpy(buffer.data(), &size, 4);
        std::memcpy(buffer.data() + 4, data, num_bytes);
        return base64_encode(buffer.data(), buffer.size());
    }

    const uint32_t nb = num_bytes == 0 ? 0 : uint32_t((num_bytes + VTK_BLOCK_SIZE - 1) / VTK_BLOCK_SIZE);
    std::vector<uint32_t> header(VTK_COMP_FIXED_WORDS + nb);
    header[0] = nb;
    header[1] = VTK_BLOCK_SIZE;
    header[2] = nb == 0 ? 0 : uint32_t(num_bytes - size_t(nb - 1) * VTK_BLOCK_SIZE);

    std::string out;
    for (uint32_t b = 0; b < nb; ++b)
    {
        const size_t chunk = (b + 1 == nb) ? header[2] : size_t{VTK_BLOCK_SIZE};
        unsigned long comp_size = compressBound(chunk);
        std::vector<unsigned char> comp(comp_size);
        if (compress(comp.data(), &comp_size, data + size_t(b) * VTK_BLOCK_SIZE, chunk) != Z_OK)
            throw std::runtime_error("ZLib compression failed.");
        header[VTK_COMP_FIXED_WORDS + b] = uint32_t(comp_size);
        out += base64_encode(comp.data(), comp_size);
    }
    out.insert(0, base64_encode(reinterpret_cast<const unsigned char*>(header.data()),
                                header.size() * sizeof(uint32_t)));
    return out;
}

// -----------------------------------------------------------------------------------------
// NEW ROBUST PARSING LOGIC: Dynamically inspects the VTU string to determine byte size
// -----------------------------------------------------------------------------------------

template <typename TargetType, typename SourceType>
std::vector<TargetType> cast_flat_array(const std::vector<unsigned char>& raw_bytes)
{
    std::vector<TargetType> out;
    size_t num_elements = raw_bytes.size() / sizeof(SourceType);
    out.resize(num_elements);
    const SourceType* src = reinterpret_cast<const SourceType*>(raw_bytes.data());
    for (size_t i = 0; i < num_elements; ++i)
        out[i] = static_cast<TargetType>(src[i]);
    return out;
}

template <typename TargetType>
std::vector<TargetType> extract_flat_array(const std::vector<unsigned char>& raw_bytes, const std::string& vtu_type)
{
    if (vtu_type == "Int8")
        return cast_flat_array<TargetType, int8_t>(raw_bytes);
    if (vtu_type == "UInt8")
        return cast_flat_array<TargetType, uint8_t>(raw_bytes);
    if (vtu_type == "Int16")
        return cast_flat_array<TargetType, int16_t>(raw_bytes);
    if (vtu_type == "UInt16")
        return cast_flat_array<TargetType, uint16_t>(raw_bytes);
    if (vtu_type == "Int32")
        return cast_flat_array<TargetType, int32_t>(raw_bytes);
    if (vtu_type == "UInt32")
        return cast_flat_array<TargetType, uint32_t>(raw_bytes);
    if (vtu_type == "Int64")
        return cast_flat_array<TargetType, int64_t>(raw_bytes);
    if (vtu_type == "UInt64")
        return cast_flat_array<TargetType, uint64_t>(raw_bytes);
    throw std::runtime_error("Unsupported VTU integer type for cells: " + vtu_type);
}

template <typename TargetType> std::vector<TargetType> parse_ascii_flat(const char* text)
{
    std::vector<TargetType> out;
    std::stringstream ss(text);
    // Use int64_t to safely read ascii numbers without triggering char parsing
    int64_t val;
    while (ss >> val)
        out.push_back(static_cast<TargetType>(val));
    return out;
}

template <typename VariantType>
VariantType extract_to_variant(const std::vector<unsigned char>& data, const std::string& type)
{
    VariantType var;
    // Map smaller int types to int32 to keep variant types minimal
    if (type == "Int8" || type == "UInt8" || type == "Int16" || type == "UInt16" || type == "Int32")
    {
        if constexpr (std::is_constructible_v<VariantType, std::vector<int32_t>>)
        {
            var = extract_flat_array<int32_t>(data, type);
        }
        else
            throw std::runtime_error("Int32 not allowed for this field type.");
    }
    else if (type == "UInt32" || type == "Int64" || type == "UInt64")
    {
        if constexpr (std::is_constructible_v<VariantType, std::vector<int64_t>>)
        {
            var = extract_flat_array<int64_t>(data, type);
        }
        else
            throw std::runtime_error("Int64 not allowed for this field type.");
    }
    else if (type == "Float32")
    {
        if constexpr (std::is_constructible_v<VariantType, std::vector<float>>)
        {
            var = cast_flat_array<float, float>(data);
        }
        else
            throw std::runtime_error("Float32 not allowed for this field type.");
    }
    else if (type == "Float64")
    {
        if constexpr (std::is_constructible_v<VariantType, std::vector<double>>)
        {
            var = cast_flat_array<double, double>(data);
        }
        else
            throw std::runtime_error("Float64 not allowed for this field type.");
    }
    else
    {
        throw std::runtime_error(std::format("Unsupported VTK array type: {}", type));
    }
    return var;
}

template <typename VariantType> void parse_ascii_variant(const char* text, const std::string& type, VariantType& var)
{
    if (type == "Int8" || type == "UInt8" || type == "Int16" || type == "UInt16" || type == "Int32")
    {
        if constexpr (std::is_constructible_v<VariantType, std::vector<int32_t>>)
            var = std::vector<int32_t>{};
        else
            throw std::runtime_error("Int32 not allowed.");
    }
    else if (type == "UInt32" || type == "Int64" || type == "UInt64")
    {
        if constexpr (std::is_constructible_v<VariantType, std::vector<int64_t>>)
            var = std::vector<int64_t>{};
        else
            throw std::runtime_error("Int64 not allowed.");
    }
    else if (type == "Float32")
    {
        if constexpr (std::is_constructible_v<VariantType, std::vector<float>>)
            var = std::vector<float>{};
        else
            throw std::runtime_error("Float32 not allowed.");
    }
    else if (type == "Float64")
    {
        if constexpr (std::is_constructible_v<VariantType, std::vector<double>>)
            var = std::vector<double>{};
        else
            throw std::runtime_error("Float64 not allowed.");
    }
    else
    {
        throw std::runtime_error(std::format("Unsupported VTK array type: {}", type));
    }

    std::visit(
        [&text](auto& vec) {
            using T = typename std::decay_t<decltype(vec)>::value_type;
            std::stringstream ss(text);
            // Safely extract without char conversion
            std::conditional_t<std::is_integral_v<T>, int64_t, double> val;
            while (ss >> val)
                vec.push_back(static_cast<T>(val));
        },
        var);
}

// Extract the base64 payload from the global <AppendedData> node
std::string_view get_appended_payload(const pugi::xml_document& doc)
{
    pugi::xml_node app_node = doc.child("VTKFile").child("AppendedData");
    if (!app_node)
        return "";

    std::string encoding = app_node.attribute("encoding").value();
    if (encoding != "base64")
        throw std::runtime_error("Only base64 encoding is supported for AppendedData.");

    std::string_view text = app_node.child_value();

    // Trim leading whitespace and the mandatory VTK '_' marker
    while (!text.empty() && std::isspace(static_cast<unsigned char>(text.front())))
        text.remove_prefix(1);
    if (!text.empty() && text.front() == '_')
        text.remove_prefix(1);

    return text;
}

// The appended payload is one stream of independently base64-encoded segments
// (each a multiple of 4 chars). The decompressor consumes exactly the bytes its
// header declares and ignores the rest, so decoding the whole tail from an
// array's offset is lossless and keeps the reader header-agnostic.
template <typename VariantType>
VariantType process_array(pugi::xml_node array_node, bool is_compressed, std::string_view appended_payload)
{
    std::string type = array_node.attribute("type").value();
    std::string format = array_node.attribute("format").value();

    if (format == "binary")
    {
        auto raw_bytes = decode_and_decompress(array_node.child_value(), is_compressed);
        return extract_to_variant<VariantType>(raw_bytes, type);
    }
    else if (format == "ascii")
    {
        VariantType var;
        parse_ascii_variant(array_node.child_value(), type, var);
        return var;
    }
    else if (format == "appended")
    {
        size_t offset = array_node.attribute("offset").as_ullong();
        if (offset > appended_payload.size())
            throw std::runtime_error("Appended offset is out of bounds.");
        auto raw_bytes = decode_and_decompress(appended_payload.substr(offset), is_compressed);
        return extract_to_variant<VariantType>(raw_bytes, type);
    }
    else
    {
        throw std::runtime_error("Unsupported VTU format: " + format);
    }
}

// Concatenate variants into one flat array. All parts must hold the same
// alternative; used for merging per-piece / per-block data.
template <typename VariantType>
VariantType concat_variants(const std::vector<const VariantType*>& parts)
{
    if (parts.empty())
        throw std::runtime_error("Cannot concatenate zero data arrays.");
    for (const auto* p : parts)
        if (p->index() != parts.front()->index())
            throw std::runtime_error("Cannot concatenate data arrays of different types.");

    return std::visit(
        [&parts](const auto& first) -> VariantType {
            using T = typename std::decay_t<decltype(first)>::value_type;
            std::vector<T> out;
            size_t total = 0;
            for (const auto* p : parts)
                total += std::get<std::vector<T>>(*p).size();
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
} // namespace

// ========================================================================
// PUBLIC API: READ
// ========================================================================
DynamicMesh read_vtu(const std::string& path, const IOArgs& args)
{
    DynamicMesh mesh;
    pugi::xml_document doc;
    if (!doc.load_file(path.c_str()))
        throw std::runtime_error(std::format("Failed to parse XML: {}", path));

    pugi::xml_node vtk_file_node = doc.child("VTKFile");
    std::string header_type = vtk_file_node.attribute("header_type").value();
    if (!header_type.empty() && header_type != "UInt32")
        throw std::runtime_error(std::format("Unsupported VTU header_type '{}': only UInt32 is supported.",
                                            header_type));
    bool is_compressed = std::string(vtk_file_node.attribute("compressor").value()) != "";

    pugi::xml_node grid = vtk_file_node.child("UnstructuredGrid");
    if (!grid.child("Piece"))
        throw std::runtime_error("Invalid VTU format: missing Piece.");

    // Extract the global appended payload once
    std::string_view appended_payload = get_appended_payload(doc);

    // A VTU file may contain multiple <Piece> entries. Each piece has its own
    // point array and its cells reference points with piece-local indices, so
    // we merge all pieces into one mesh while tracking a point offset and a
    // global cell-id base per piece.
    std::vector<CoordsVariant> point_parts;
    std::unordered_map<std::string, std::vector<DataVariant>> point_data_parts;
    std::unordered_map<std::string, size_t> point_data_comps;
    std::unordered_map<std::string, std::vector<DataVariant>> cell_data_parts;
    std::unordered_map<std::string, size_t> cell_data_comps;
    // Per block: the global cell ids (in merged order) that landed in it.
    std::vector<std::vector<int64_t>> block_cell_ids;

    int64_t point_offset = 0;
    int64_t cell_base = 0;
    size_t piece_count = 0;

    for (pugi::xml_node piece = grid.child("Piece"); piece; piece = piece.next_sibling("Piece"))
    {
        ++piece_count;

        // ---- Points ----
        pugi::xml_node points_arr = piece.child("Points").child("DataArray");
        if (!points_arr)
            throw std::runtime_error("Invalid VTU format: Piece is missing its Points DataArray.");
        point_parts.push_back(process_array<CoordsVariant>(points_arr, is_compressed, appended_payload));
        const int64_t piece_points = static_cast<int64_t>(
            std::visit([](const auto& v) { return v.size(); }, point_parts.back()) / 3);

        // ---- Cells ----
        std::vector<int64_t> flat_connectivity;
        std::vector<int64_t> flat_offsets;
        std::vector<uint8_t> flat_types;

        for (pugi::xml_node arr = piece.child("Cells").child("DataArray"); arr; arr = arr.next_sibling("DataArray"))
        {
            std::string name = arr.attribute("Name").value();
            std::string type = arr.attribute("type").value();
            std::string format = arr.attribute("format").value();

            if (format == "binary" || format == "appended")
            {
                std::vector<unsigned char> raw;
                if (format == "binary")
                {
                    raw = decode_and_decompress(arr.child_value(), is_compressed);
                }
                else
                {
                    size_t offset = arr.attribute("offset").as_ullong();
                    if (offset > appended_payload.size())
                        throw std::runtime_error("Appended offset is out of bounds.");
                    raw = decode_and_decompress(appended_payload.substr(offset), is_compressed);
                }

                if (name == "types")
                    flat_types = extract_flat_array<uint8_t>(raw, type);
                else if (name == "connectivity")
                    flat_connectivity = extract_flat_array<int64_t>(raw, type);
                else if (name == "offsets")
                    flat_offsets = extract_flat_array<int64_t>(raw, type);
            }
            else if (format == "ascii")
            {
                if (name == "types")
                    flat_types = parse_ascii_flat<uint8_t>(arr.child_value());
                else if (name == "connectivity")
                    flat_connectivity = parse_ascii_flat<int64_t>(arr.child_value());
                else if (name == "offsets")
                    flat_offsets = parse_ascii_flat<int64_t>(arr.child_value());
            }
        }

        // ---- Reconstruct CellBlocks ----
        auto get_block_index = [&](const ElementType& el_type) -> size_t {
            auto it = std::ranges::find(mesh.cell_blocks, el_type, &DynamicMesh::CellBlock::element_type);
            if (it == mesh.cell_blocks.end())
            {
                DynamicMesh::CellBlock new_block;
                new_block.name = el_type.get_friendly_name() + "_block";
                new_block.element_type = el_type;
                new_block.connectivity = std::vector<int64_t>{};
                mesh.cell_blocks.push_back(std::move(new_block));
                block_cell_ids.emplace_back();
                return mesh.cell_blocks.size() - 1;
            }
            return size_t(std::distance(mesh.cell_blocks.begin(), it));
        };

        int64_t current_offset = 0;
        for (size_t i = 0; i < flat_types.size(); ++i)
        {
            std::optional<VTK_ElementType> vtk_type = to_vtk_element_type(flat_types[i]);
            // Throw instead of skipping: a skipped cell does not consume its
            // connectivity, so every following block would read shifted data.
            if (!vtk_type)
                throw std::runtime_error(std::format("Unsupported VTK cell type: {}", flat_types[i]));

            const int64_t cell_end = flat_offsets[i];
            if (cell_end < current_offset)
                throw std::runtime_error("VTU cell offsets are not monotonically increasing.");
            const int64_t n_in = cell_end - current_offset;
            const int64_t global_cell_id = cell_base + static_cast<int64_t>(i);

            if (is_direct_vtk_type(*vtk_type))
            {
                ElementType el_type = vtk_to_element(*vtk_type);
                if (n_in != el_type.num_linear_nodes)
                    throw std::runtime_error(std::format("VTU cell {} (type {}) references {} nodes, expected {}.",
                                                        global_cell_id, flat_types[i], n_in,
                                                        el_type.num_linear_nodes));

                const size_t block_index = get_block_index(el_type);
                auto& conn_vec = std::get<std::vector<int64_t>>(mesh.cell_blocks[block_index].connectivity);
                std::span<const int> permutation = get_vtk_permutation(*vtk_type);

                for (int64_t n = 0; n < n_in; ++n)
                {
                    int64_t read_idx = permutation.empty() ? n : permutation[n];
                    conn_vec.push_back(flat_connectivity[current_offset + read_idx] + point_offset);
                }
                block_cell_ids[block_index].push_back(global_cell_id);
            }
            else
            {
                // Compound types are decomposed into supported primitives.
                DecomposedCell decomp = decompose_vtk_cell(*vtk_type, static_cast<size_t>(n_in));
                const size_t block_index = get_block_index(decomp.element);
                auto& conn_vec = std::get<std::vector<int64_t>>(mesh.cell_blocks[block_index].connectivity);
                for (const auto& child : decomp.children)
                {
                    for (int64_t idx : child)
                        conn_vec.push_back(flat_connectivity[current_offset + idx] + point_offset);
                    // Children inherit the parent cell's CellData value.
                    block_cell_ids[block_index].push_back(global_cell_id);
                }
            }
            current_offset = cell_end;
        }

        // ---- PointData ----
        for (pugi::xml_node arr = piece.child("PointData").child("DataArray"); arr; arr = arr.next_sibling("DataArray"))
        {
            std::string name = arr.attribute("Name").value();
            size_t comps = arr.attribute("NumberOfComponents").as_uint(1);
            auto [it, inserted] = point_data_comps.try_emplace(name, comps);
            if (!inserted && it->second != comps)
                throw std::runtime_error(
                    std::format("PointData '{}' has inconsistent NumberOfComponents across pieces.", name));
            point_data_parts[name].push_back(process_array<DataVariant>(arr, is_compressed, appended_payload));
        }

        // ---- CellData ----
        for (pugi::xml_node arr = piece.child("CellData").child("DataArray"); arr; arr = arr.next_sibling("DataArray"))
        {
            std::string name = arr.attribute("Name").value();
            size_t comps = arr.attribute("NumberOfComponents").as_uint(1);
            auto [it, inserted] = cell_data_comps.try_emplace(name, comps);
            if (!inserted && it->second != comps)
                throw std::runtime_error(
                    std::format("CellData '{}' has inconsistent NumberOfComponents across pieces.", name));
            cell_data_parts[name].push_back(process_array<DataVariant>(arr, is_compressed, appended_payload));
        }

        point_offset += piece_points;
        cell_base += static_cast<int64_t>(flat_types.size());
    }

    // ---- Merge the per-piece point arrays ----
    {
        std::vector<const CoordsVariant*> parts;
        parts.reserve(point_parts.size());
        for (const auto& p : point_parts)
            parts.push_back(&p);
        mesh.points = concat_variants<CoordsVariant>(parts);
    }

    // ---- Merge PointData (a field must be present in every piece) ----
    for (const auto& [name, comps] : point_data_comps)
    {
        const auto& parts = point_data_parts.at(name);
        if (parts.size() != piece_count)
            throw std::runtime_error(std::format("PointData '{}' is missing in some pieces.", name));
        std::vector<const DataVariant*> ptrs;
        ptrs.reserve(parts.size());
        for (const auto& p : parts)
            ptrs.push_back(&p);

        Field field;
        field.name = name;
        field.num_components = comps;
        field.data = concat_variants<DataVariant>(ptrs);
        mesh.point_data[name] = std::move(field);
    }

    // ---- Slice the merged CellData into the blocks ----
    for (const auto& [name, comps] : cell_data_comps)
    {
        if (mesh.cell_blocks.empty())
            break;
        const auto& parts = cell_data_parts.at(name);
        if (parts.size() != piece_count)
            throw std::runtime_error(std::format("CellData '{}' is missing in some pieces.", name));
        std::vector<const DataVariant*> ptrs;
        ptrs.reserve(parts.size());
        for (const auto& p : parts)
            ptrs.push_back(&p);
        DataVariant data = concat_variants<DataVariant>(ptrs);

        const size_t k = comps;
        size_t b = 0;
        for (auto& block : mesh.cell_blocks)
        {
            Field slice;
            slice.name = name;
            slice.num_components = k;
            const auto& ids = block_cell_ids[b];
            slice.data = std::visit(
                [&ids, k](const auto& vec) -> DataVariant {
                    using T = typename std::decay_t<decltype(vec)>::value_type;
                    std::vector<T> out;
                    out.reserve(ids.size() * k);
                    for (int64_t cell : ids)
                        for (size_t c = 0; c < k; ++c)
                            out.push_back(vec[size_t(cell) * k + c]);
                    return DataVariant{std::move(out)};
                },
                data);
            block.cell_data[slice.name] = std::move(slice);
            ++b;
        }
    }

    // ---- Merge _real/_imag pairs back into complex fields if requested ----
    const auto merge_it = args.find("merge_complex");
    if (merge_it != args.end() && std::get<bool>(merge_it->second))
        mesh.merge_complex();

    return mesh;
}

// ========================================================================
// PUBLIC API: WRITE
// ========================================================================
void write_vtu(const DynamicMesh& mesh, const std::string& path, const IOArgs& args)
{
    // Parse formatting arguments
    std::string format = "binary"; // Default format
    bool compress = false;         // Default to uncompressed

    if (args.count("format"))
        format = std::get<std::string>(args.at("format"));
    if (args.count("compress"))
        compress = std::get<bool>(args.at("compress"));

    bool is_appended = (format == "appended");
    bool is_binary = (format == "binary");
    bool is_ascii = (format == "ascii");

    if (!is_appended && !is_binary && !is_ascii)
        throw std::invalid_argument("Invalid VTU format: must be 'ascii', 'binary', or 'appended'");

    bool use_pixel_voxel = false;
    if (args.count("use_pixel_voxel"))
        use_pixel_voxel = std::get<bool>(args.at("use_pixel_voxel"));

    pugi::xml_document doc;
    pugi::xml_node decl = doc.append_child(pugi::node_declaration);
    decl.append_attribute("version") = "1.0";

    pugi::xml_node vtk_file = doc.append_child("VTKFile");
    vtk_file.append_attribute("type") = "UnstructuredGrid";
    vtk_file.append_attribute("version") = "0.1";
    vtk_file.append_attribute("byte_order") = "LittleEndian";
    vtk_file.append_attribute("header_type") = "UInt32";

    // Compression only applies to binary and appended formats
    if (compress && (is_binary || is_appended))
        vtk_file.append_attribute("compressor") = "vtkZLibDataCompressor";

    pugi::xml_node piece = vtk_file.append_child("UnstructuredGrid").append_child("Piece");

    IndexVariant final_connectivity;
    std::vector<int64_t> offsets;
    std::vector<uint8_t> types;
    size_t num_cells = 0;
    int64_t current_offset = 0;

    if (!mesh.cell_blocks.empty())
    {
        std::visit(
            [&](const auto& first_conn) {
                using IndexType = typename std::decay_t<decltype(first_conn)>::value_type;
                std::vector<IndexType> flat_conn;

                for (const auto& block : mesh.cell_blocks)
                {
                    VTK_ElementType target_vtk_type = element_to_vtk(block.element_type, use_pixel_voxel);
                    int64_t nodes_per_cell = block.element_type.num_linear_nodes;

                    std::span<const int> permutation = get_vtk_permutation(target_vtk_type);

                    std::visit(
                        [&](const auto& vec) {
                            size_t block_cells = vec.size() / nodes_per_cell;
                            num_cells += block_cells;

                            for (size_t c = 0; c < block_cells; ++c)
                            {
                                for (int64_t n = 0; n < nodes_per_cell; ++n)
                                {
                                    int64_t write_idx = permutation.empty() ? n : permutation[n];
                                    flat_conn.push_back(static_cast<IndexType>(vec[c * nodes_per_cell + write_idx]));
                                }
                                current_offset += nodes_per_cell;
                                offsets.push_back(current_offset);
                                types.push_back(std::to_underlying(target_vtk_type));
                            }
                        },
                        block.connectivity);
                }
                final_connectivity = std::move(flat_conn);
            },
            mesh.cell_blocks[0].connectivity);
    }

    size_t num_points = std::visit([](const auto& vec) { return vec.size() / 3; }, mesh.points);
    piece.append_attribute("NumberOfPoints") = std::to_string(num_points).c_str();
    piece.append_attribute("NumberOfCells") = std::to_string(num_cells).c_str();

    // Appended mode accumulator
    std::string appended_payload = "_";
    size_t appended_offset = 0;

    auto append_data = [&](pugi::xml_node parent_node, const std::string& name, const auto& variant_data,
                           size_t comps) {
        // VTU stores data as one flat array of NumberOfComponents-wide tuples;
        // anything that does not fit that pattern (e.g. ragged data) is an error.
        const size_t flat_size = std::visit([](const auto& vec) { return vec.size(); }, variant_data);
        if (comps == 0 || flat_size % comps != 0)
            throw std::runtime_error(std::format("DataArray '{}': data size {} is not divisible by NumberOfComponents {}.",
                                                name, flat_size, comps));

        auto arr = parent_node.append_child("DataArray");
        arr.append_attribute("Name") = name.c_str();
        arr.append_attribute("NumberOfComponents") = std::to_string(comps).c_str();
        arr.append_attribute("format") = format.c_str();

        std::visit(
            [&](const auto& vec) {
                using T = typename std::decay_t<decltype(vec)>::value_type;
                arr.append_attribute("type") = vtu_type_str<T>();

                if (is_binary || is_appended)
                {
                    const unsigned char* raw = reinterpret_cast<const unsigned char*>(vec.data());
                    size_t bytes = vec.size() * sizeof(T);
                    std::string b64 = compress_and_encode(raw, bytes, compress);

                    if (is_appended)
                    {
                        arr.append_attribute("offset") = std::to_string(appended_offset).c_str();
                        appended_payload += b64;
                        appended_offset += b64.size();
                    }
                    else // Inline Binary
                    {
                        arr.append_child(pugi::node_pcdata).set_value(("\n" + b64 + "\n").c_str());
                    }
                }
                else // ASCII
                {
                    std::stringstream ss;
                    if constexpr (std::is_floating_point_v<T>)
                        ss.precision(std::numeric_limits<T>::max_digits10);
                    for (const auto& val : vec)
                    {
                        if constexpr (std::is_same_v<T, uint8_t> || std::is_same_v<T, int8_t>)
                        {
                            ss << static_cast<int>(val) << " ";
                        }
                        else
                        {
                            ss << val << " ";
                        }
                    }
                    arr.append_child(pugi::node_pcdata).set_value(ss.str().c_str());
                }
            },
            variant_data);
    };

    // VTU has no complex type: complex fields are written as two separate
    // '<name>_real' / '<name>_imag' arrays (merge_complex() merges them back).
    auto append_field = [&](pugi::xml_node parent_node, const std::string& name, const Field& field) {
        if (const auto* complex_vec = std::get_if<std::vector<std::complex<double>>>(&field.data))
        {
            std::vector<double> re;
            std::vector<double> im;
            re.reserve(complex_vec->size());
            im.reserve(complex_vec->size());
            for (const auto& z : *complex_vec)
            {
                re.push_back(z.real());
                im.push_back(z.imag());
            }
            append_data(parent_node, name + "_real", DataVariant{std::move(re)}, field.num_components);
            append_data(parent_node, name + "_imag", DataVariant{std::move(im)}, field.num_components);
        }
        else
        {
            append_data(parent_node, name, field.data, field.num_components);
        }
    };

    pugi::xml_node points_node = piece.append_child("Points");
    append_data(points_node, "Points", mesh.points, 3);

    pugi::xml_node cells_node = piece.append_child("Cells");
    append_data(cells_node, "connectivity", final_connectivity, 1);
    append_data(cells_node, "offsets", IndexVariant{offsets}, 1);

    // std::vector<int32_t> types_i32(types.begin(), types.end());
    append_data(cells_node, "types", DataVariant{std::move(types)}, 1);

    if (!mesh.point_data.empty())
    {
        pugi::xml_node pt_data_node = piece.append_child("PointData");
        for (const auto& [name, field] : mesh.point_data)
        {
            append_field(pt_data_node, name, field);
        }
    }

    // Write CellData: a field is only written if EVERY block has it.
    // Order = block order x in-block cell order = exactly the connectivity order above.
    if (!mesh.cell_blocks.empty())
    {
        std::vector<std::string> common_fields;
        for (const auto& [name, field] : mesh.cell_blocks.front().cell_data)
        {
            if (std::ranges::all_of(mesh.cell_blocks,
                                    [&name](const auto& b) { return b.cell_data.count(name) > 0; }))
                common_fields.push_back(name);
        }

        if (!common_fields.empty())
        {
            pugi::xml_node cell_data_node = piece.append_child("CellData");
            for (const auto& name : common_fields)
            {
                const Field& first = mesh.cell_blocks.front().cell_data.at(name);
                std::vector<const DataVariant*> parts;
                parts.reserve(mesh.cell_blocks.size());
                for (const auto& block : mesh.cell_blocks)
                    parts.push_back(&block.cell_data.at(name).data);
                Field merged;
                merged.name = name;
                merged.num_components = first.num_components;
                merged.data = concat_variants(parts);
                append_field(cell_data_node, name, merged);
            }
        }
    }

    if (is_appended)
    {
        pugi::xml_node app_data_node = vtk_file.append_child("AppendedData");
        app_data_node.append_attribute("encoding") = "base64";
        app_data_node.append_child(pugi::node_pcdata).set_value(appended_payload.c_str());
    }

    if (!doc.save_file(path.c_str(), "  "))
        throw std::runtime_error(std::format("Failed to write XML: {}", path));
}

void register_format()
{
    FormatRegistry::readers()["vtu"] = read_vtu;
    FormatRegistry::writers()["vtu"] = write_vtu;
}

} // namespace mesh_tools::io::vtu
