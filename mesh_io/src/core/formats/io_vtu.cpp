#include <formats/io_vtu.hpp>
#include <iostream>
#include <mesh.hpp>
#include <mesh_io.hpp>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <format>
#include <sstream>
#include <stdexcept>
#include <string>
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

// Define the Reordering Lookups (VTK layout -> Your internal layout)
std::span<const int> get_vtk_to_mesh_order(VTK_ElementType vtk_type)
{
    static constexpr int pixel_inv[] = {0, 1, 2, 3};
    static constexpr int voxel_inv[] = {2, 3, 6, 7, 0, 1, 4, 5};
    static constexpr int quad_inv[] = {0, 1, 3, 2};
    static constexpr int hex_inv[] = {3, 2, 7, 6, 0, 1, 4, 5};
    static constexpr int pyramid_inv[] = {0, 1, 3, 2, 4};
    static constexpr int wedge_inv[] = {1, 0, 2, 4, 3, 5};

    switch (vtk_type)
    {
    case VTK_ElementType::PIXEL:
        return pixel_inv;
    case VTK_ElementType::VOXEL:
        return voxel_inv;
    case VTK_ElementType::QUAD:
        return quad_inv;
    case VTK_ElementType::HEXAHEDRON:
        return hex_inv;
    case VTK_ElementType::PYRAMID:
        return pyramid_inv;
    case VTK_ElementType::WEDGE:
        return wedge_inv;
    default:
        return {}; // Empty span means "Identity" (no reordering needed)
    }
}

// Define the Inverse Reordering Lookups (Your internal layout -> VTK layout)
std::span<const int> get_mesh_to_vtk_order(VTK_ElementType target_vtk_type)
{
    static constexpr int pixel[] = {0, 1, 2, 3};
    static constexpr int voxel[] = {4, 5, 0, 1, 6, 7, 2, 3};
    static constexpr int quad[] = {0, 1, 3, 2};
    static constexpr int hex[] = {4, 5, 1, 0, 6, 7, 3, 2};
    static constexpr int pyramid[] = {0, 1, 3, 2, 4};
    static constexpr int wedge[] = {1, 0, 2, 4, 3, 5};

    switch (target_vtk_type)
    {
    case VTK_ElementType::PIXEL:
        return pixel;
    case VTK_ElementType::VOXEL:
        return voxel;
    case VTK_ElementType::QUAD:
        return quad;
    case VTK_ElementType::HEXAHEDRON:
        return hex;
    case VTK_ElementType::PYRAMID:
        return pyramid;
    case VTK_ElementType::WEDGE:
        return wedge;
    default:
        return {};
    }
}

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
        return std::vector<unsigned char>(decoded.begin() + 4, decoded.begin() + 4 + size);
    }

    if (decoded.size() < 16)
        throw std::runtime_error("Decoded VTK data too small for header.");

    uint32_t header[4];
    std::memcpy(header, decoded.data(), 16);
    uint32_t uncompressed_size = header[2];
    uint32_t compressed_size = header[3];

    std::vector<unsigned char> uncompressed_data(uncompressed_size);
    unsigned long destLen = uncompressed_size;
    const unsigned char* comp_data = reinterpret_cast<const unsigned char*>(decoded.data() + 16);

    if (uncompress(uncompressed_data.data(), &destLen, comp_data, compressed_size) != Z_OK)
        throw std::runtime_error("ZLib decompression failed.");

    return uncompressed_data;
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

    unsigned long max_comp_size = compressBound(num_bytes);
    std::vector<unsigned char> comp_buffer(max_comp_size);
    unsigned long actual_comp_size = max_comp_size;

    if (compress(comp_buffer.data(), &actual_comp_size, data, num_bytes) != Z_OK)
        throw std::runtime_error("ZLib compression failed.");

    uint32_t header[4] = {1, 32768, static_cast<uint32_t>(num_bytes), static_cast<uint32_t>(actual_comp_size)};
    std::string header_b64 = base64_encode(reinterpret_cast<const unsigned char*>(header), 16);
    std::string data_b64 = base64_encode(comp_buffer.data(), actual_comp_size);

    return header_b64 + data_b64;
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

// Slice the exact base64 string needed for a single array based on its offset and header
std::string_view get_appended_chunk(std::string_view appended_data, size_t offset, bool is_compressed)
{
    if (offset >= appended_data.size())
        throw std::runtime_error("Appended offset is out of bounds.");

    std::string_view chunk = appended_data.substr(offset);

    // VTU base64 encodes the 4-byte or 16-byte header independently of the data.
    // 4 bytes -> 8 base64 chars. 16 bytes -> 24 base64 chars.
    size_t header_b64_len = is_compressed ? 24 : 8;
    if (chunk.size() < header_b64_len)
        throw std::runtime_error("Appended data chunk too small to contain header.");

    std::string decoded_header = base64_decode(std::string(chunk.substr(0, header_b64_len)));

    size_t data_size = 0;
    if (is_compressed)
    {
        uint32_t header[4];
        std::memcpy(header, decoded_header.data(), 16);
        data_size = header[3]; // compressed_size
    }
    else
    {
        uint32_t size = 0;
        std::memcpy(&size, decoded_header.data(), 4);
        data_size = size;
    }

    // Base64 string length calculation for the data payload
    size_t data_b64_len = ((data_size + 2) / 3) * 4;

    return chunk.substr(0, header_b64_len + data_b64_len);
}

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
        auto chunk = get_appended_chunk(appended_payload, offset, is_compressed);
        auto raw_bytes = decode_and_decompress(chunk, is_compressed);
        return extract_to_variant<VariantType>(raw_bytes, type);
    }
    else
    {
        throw std::runtime_error("Unsupported VTU format: " + format);
    }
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

    pugi::xml_node grid = doc.child("VTKFile").child("UnstructuredGrid");
    bool is_compressed = std::string(doc.child("VTKFile").attribute("compressor").value()) != "";

    pugi::xml_node piece = grid.child("Piece");
    if (!piece)
        throw std::runtime_error("Invalid VTU format: missing Piece.");

    // Extract the global appended payload once
    std::string_view appended_payload = get_appended_payload(doc);

    std::vector<int64_t> flat_connectivity;
    std::vector<int64_t> flat_offsets;
    std::vector<uint8_t> flat_types;

    // Process Points
    pugi::xml_node points_arr = piece.child("Points").child("DataArray");
    if (points_arr)
    {
        mesh.points = process_array<CoordsVariant>(points_arr, is_compressed, appended_payload);
    }

    // Process Cells safely using the dynamic string extraction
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
                auto chunk = get_appended_chunk(appended_payload, offset, is_compressed);
                raw = decode_and_decompress(chunk, is_compressed);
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

    // Reconstruct CellBlocks
    int64_t current_offset = 0;
    for (size_t i = 0; i < flat_types.size(); ++i)
    {
        std::optional<VTK_ElementType> vtk_type = to_vtk_element_type(flat_types[i]);
        if (!vtk_type)
        {
            std::println(std::cerr, "Unknown VTK type: {} skipping block", flat_types[i]);
            continue;
        }

        // TODO: special handling for POLY_VERTEX, POLY_LINE, TRIANGLE_STRIP, POLYGON, PENTAGONAL_PRISM, HEXAGONAL_PRISM
        //       they must be decomposed in available primitives
        //       i also have to think about cell_data since we create new cells, both children should have the value of
        //       the parent cell

        ElementType el_type = vtk_to_element(vtk_type.value());
        int64_t offset = flat_offsets[i];
        int64_t nodes_per_cell = el_type.num_linear_nodes;

        auto it = std::ranges::find(mesh.cell_blocks, el_type, &DynamicMesh::CellBlock::element_type);

        if (it == mesh.cell_blocks.end())
        {
            DynamicMesh::CellBlock new_block;
            new_block.name = el_type.get_friendly_name() + "_block";
            new_block.element_type = el_type;
            new_block.connectivity = std::vector<int64_t>{};
            mesh.cell_blocks.push_back(std::move(new_block));
            it = std::prev(mesh.cell_blocks.end());
        }

        auto& conn_vec = std::get<std::vector<int64_t>>(it->connectivity);

        std::span<const int> permutation = get_vtk_to_mesh_order(vtk_type.value());

        for (int64_t j = current_offset; j < offset; j += nodes_per_cell)
        {
            for (int64_t n = 0; n < nodes_per_cell; ++n)
            {
                int64_t read_idx = permutation.empty() ? n : permutation[n];
                conn_vec.push_back(flat_connectivity[j + read_idx]);
            }
        }
        current_offset = offset;
    }

    // Process PointData & CellData
    for (pugi::xml_node arr = piece.child("PointData").child("DataArray"); arr; arr = arr.next_sibling("DataArray"))
    {
        Field field;
        field.name = arr.attribute("Name").value();
        field.num_components = arr.attribute("NumberOfComponents").as_uint(1);
        field.data = process_array<DataVariant>(arr, is_compressed, appended_payload);
        mesh.point_data[field.name] = std::move(field);
    }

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

                    std::span<const int> permutation = get_mesh_to_vtk_order(target_vtk_type);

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
            append_data(pt_data_node, name, field.data, field.num_components);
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
