#include "io_vtu.hpp"
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

// Dependencies
#include <base64.h>
#include <pugixml.hpp>
#include <zlib.h>

namespace mesh_tools::io::vtu
{

namespace
{

// ========================================================================
// HELPER: Type Mapping (C++ Types to VTK String Types)
// ========================================================================
template <typename T> std::string get_vtk_type_string()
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
    throw std::runtime_error("Unsupported type for VTK mapping");
}

// ========================================================================
// HELPER: Element Mapping (VTK IDs <-> mesh_tools::ElementType)
// ========================================================================
ElementType vtk_to_element(int vtk_type)
{
    switch (vtk_type)
    {
    case 1:
        return elements::Point; // VTK_VERTEX
    case 3:
        return elements::Line; // VTK_LINE
    case 5:
        return elements::Triangle; // VTK_TRIANGLE
    case 9:
        return elements::Quad; // VTK_QUAD
    case 10:
        return elements::Tet; // VTK_TETRA
    case 12:
        return elements::Hex; // VTK_HEXAHEDRON
    case 13:
        return elements::Wedge; // VTK_WEDGE
    case 14:
        return elements::Pyramid; // VTK_PYRAMID
    default:
        throw std::runtime_error(std::format("Unsupported VTK cell type: {}", vtk_type));
    }
}

int element_to_vtk(const ElementType& el)
{
    if (el.order == 1)
    {
        if (el.dim == 0)
            return 1; // VTK_VERTEX
        if (el.dim == 1)
            return 3; // VTK_LINE
        if (el.dim == 2)
        {
            if (el.topology_bits == elements::Triangle.topology_bits)
                return 5;
            if (el.topology_bits == elements::Quad.topology_bits)
                return 9;
        }
        if (el.dim == 3)
        {
            if (el.topology_bits == elements::Tet.topology_bits)
                return 10;
            if (el.topology_bits == elements::Pyramid.topology_bits)
                return 14;
            if (el.topology_bits == elements::Wedge.topology_bits)
                return 13;
            if (el.topology_bits == elements::Hex.topology_bits)
                return 12;
        }
    }
    throw std::runtime_error(std::format("Unsupported ElementType for VTU export: {}", el.get_canonical_name()));
}

// ========================================================================
// HELPER: ZLib & Base64 Compression / Decompression
// ========================================================================
std::vector<unsigned char> decode_and_decompress(std::string_view base64_str)
{
    // 1. Strip whitespace
    std::string raw_base64;
    raw_base64.reserve(base64_str.size());
    for (char c : base64_str)
    {
        if (!std::isspace(static_cast<unsigned char>(c)))
            raw_base64.push_back(c);
    }

    // 2. Decode base64
    std::string decoded = base64_decode(raw_base64);
    if (decoded.size() < 16)
        throw std::runtime_error("Decoded VTK data is too small to contain a header.");

    // 3. Read 16-byte header
    uint32_t header[4];
    std::memcpy(header, decoded.data(), 16);
    uint32_t uncompressed_size = header[2]; // Using last_block_size
    uint32_t compressed_size = header[3];

    // 4. Decompress
    std::vector<unsigned char> uncompressed_data(uncompressed_size);
    unsigned long destLen = uncompressed_size;
    const unsigned char* comp_data = reinterpret_cast<const unsigned char*>(decoded.data() + 16);

    if (uncompress(uncompressed_data.data(), &destLen, comp_data, compressed_size) != Z_OK)
    {
        throw std::runtime_error("ZLib decompression failed.");
    }

    return uncompressed_data;
}

std::string compress_and_encode(const unsigned char* data, size_t num_bytes)
{
    // 1. Compress with ZLib
    unsigned long max_comp_size = compressBound(num_bytes);
    std::vector<unsigned char> comp_buffer(max_comp_size);
    unsigned long actual_comp_size = max_comp_size;

    if (compress(comp_buffer.data(), &actual_comp_size, data, num_bytes) != Z_OK)
    {
        throw std::runtime_error("ZLib compression failed.");
    }

    // 2. Build 16-byte VTK Header
    // VTK standardizes the uncompressed block size to 32768 (32 KB)
    uint32_t header[4] = {
        1,                                      // num_blocks
        32768,                                  // uncompressed_block_size
        static_cast<uint32_t>(num_bytes),       // uncompressed_last_block_size
        static_cast<uint32_t>(actual_comp_size) // compressed_block_size
    };

    // 3. Encode Header and Data SEPARATELY
    // This creates the padding (==) after the header that VTK expects.
    const unsigned char* header_bytes = reinterpret_cast<const unsigned char*>(header);
    std::string header_b64 = base64_encode(header_bytes, 16);
    std::string data_b64 = base64_encode(comp_buffer.data(), actual_comp_size);

    return header_b64 + data_b64;
}

// ========================================================================
// HELPER: Casting utilities
// ========================================================================
template <typename TargetType, typename SourceType>
void cast_and_copy(const std::vector<unsigned char>& source_bytes, std::vector<TargetType>& target_vec)
{
    size_t num_elements = source_bytes.size() / sizeof(SourceType);
    target_vec.resize(num_elements);
    const SourceType* source_data = reinterpret_cast<const SourceType*>(source_bytes.data());
    for (size_t i = 0; i < num_elements; ++i)
    {
        target_vec[i] = static_cast<TargetType>(source_data[i]);
    }
}

template <typename TargetType>
std::vector<TargetType> extract_array(const std::vector<unsigned char>& uncompressed_data, const std::string& vtk_type)
{
    std::vector<TargetType> result;
    if (vtk_type == "Int8")
        cast_and_copy<TargetType, int8_t>(uncompressed_data, result);
    else if (vtk_type == "UInt8")
        cast_and_copy<TargetType, uint8_t>(uncompressed_data, result);
    else if (vtk_type == "Int32")
        cast_and_copy<TargetType, int32_t>(uncompressed_data, result);
    else if (vtk_type == "Int64")
        cast_and_copy<TargetType, int64_t>(uncompressed_data, result);
    else if (vtk_type == "Float32")
        cast_and_copy<TargetType, float>(uncompressed_data, result);
    else if (vtk_type == "Float64")
        cast_and_copy<TargetType, double>(uncompressed_data, result);
    else
        throw std::runtime_error(std::format("Unsupported VTK array type: {}", vtk_type));
    return result;
}

template <typename T> std::string encode_vector(const std::vector<T>& vec)
{
    const unsigned char* raw_data = reinterpret_cast<const unsigned char*>(vec.data());
    size_t num_bytes = vec.size() * sizeof(T);
    return compress_and_encode(raw_data, num_bytes);
}

} // namespace

// ========================================================================
// PUBLIC API: READ
// ========================================================================
template <typename T_INDEX, typename T_COORDS, typename T_DATA>
Mesh<T_INDEX, T_COORDS, T_DATA> read(const std::filesystem::path& path)
{
    Mesh<T_INDEX, T_COORDS, T_DATA> mesh;
    pugi::xml_document doc;
    if (!doc.load_file(path.c_str()))
    {
        throw std::runtime_error(std::format("Failed to parse XML: {}", path.string()));
    }

    pugi::xml_node piece = doc.child("VTKFile").child("UnstructuredGrid").child("Piece");
    if (!piece)
        throw std::runtime_error("Invalid VTU format: missing UnstructuredGrid/Piece.");

    std::vector<T_INDEX> flat_connectivity;
    std::vector<T_INDEX> flat_offsets;
    std::vector<uint8_t> flat_types;

    // Find and extract arrays using xpath_node to satisfy pugixml's API
    for (pugi::xpath_node xpath_node : piece.select_nodes(".//DataArray"))
    {
        pugi::xml_node array = xpath_node.node();

        std::string name = array.attribute("Name").value();
        std::string type = array.attribute("type").value();
        std::string format = array.attribute("format").value();

        if (format != "binary")
            throw std::runtime_error("Only binary format is supported");

        auto raw_bytes = decode_and_decompress(array.child_value());

        if (name == "Points")
        {
            mesh.points = extract_array<T_COORDS>(raw_bytes, type);
        }
        else if (name == "connectivity")
        {
            flat_connectivity = extract_array<T_INDEX>(raw_bytes, type);
        }
        else if (name == "offsets")
        {
            flat_offsets = extract_array<T_INDEX>(raw_bytes, type);
        }
        else if (name == "types")
        {
            flat_types = extract_array<uint8_t>(raw_bytes, type);
        }
    }

    // Reconstruct blocks
    T_INDEX current_offset = 0;
    for (size_t i = 0; i < flat_types.size(); ++i)
    {
        ElementType el_type = vtk_to_element(flat_types[i]);
        T_INDEX offset = flat_offsets[i];

        auto it = std::find_if(mesh.cell_blocks.begin(), mesh.cell_blocks.end(), [&](const auto& b) {
            return b.element_type.topology_bits == el_type.topology_bits && b.element_type.dim == el_type.dim;
        });

        if (it == mesh.cell_blocks.end())
        {
            // Use designated initializers to bypass the missing default constructor
            CellBlock<T_INDEX> new_block{
                .name = el_type.get_canonical_name() + "_block", .element_type = el_type, .connectivity = {}};
            mesh.cell_blocks.push_back(std::move(new_block));
            it = std::prev(mesh.cell_blocks.end());
        }

        for (T_INDEX j = current_offset; j < offset; ++j)
        {
            it->connectivity.push_back(flat_connectivity[j]);
        }
        current_offset = offset;
    }

    return mesh;
}

// ========================================================================
// PUBLIC API: WRITE
// ========================================================================
template <typename T_INDEX, typename T_COORDS, typename T_DATA>
void write(const Mesh<T_INDEX, T_COORDS, T_DATA>& mesh, const std::filesystem::path& path)
{
    pugi::xml_document doc;

    // Add XML Declaration
    pugi::xml_node decl = doc.append_child(pugi::node_declaration);
    decl.append_attribute("version") = "1.0";

    // VTKFile Root
    pugi::xml_node vtk_file = doc.append_child("VTKFile");
    vtk_file.append_attribute("type") = "UnstructuredGrid";
    vtk_file.append_attribute("version") = "0.1";
    vtk_file.append_attribute("byte_order") = "LittleEndian";
    vtk_file.append_attribute("header_type") = "UInt32";
    vtk_file.append_attribute("compressor") = "vtkZLibDataCompressor";

    pugi::xml_node grid = vtk_file.append_child("UnstructuredGrid");
    pugi::xml_node piece = grid.append_child("Piece");

    // Flatten cell blocks for VTK
    std::vector<T_INDEX> connectivity;
    std::vector<T_INDEX> offsets;
    std::vector<uint8_t> types;

    size_t num_cells = 0;
    T_INDEX current_offset = 0;

    for (const auto& block : mesh.cell_blocks)
    {
        int vtk_type_id = element_to_vtk(block.element_type);
        T_INDEX nodes_per_cell = block.element_type.num_linear_nodes;

        if (block.connectivity.size() % nodes_per_cell != 0)
        {
            throw std::runtime_error(
                std::format("Block {} connectivity length not divisible by node count", block.name));
        }

        size_t block_cells = block.connectivity.size() / nodes_per_cell;
        num_cells += block_cells;

        for (size_t c = 0; c < block_cells; ++c)
        {
            for (T_INDEX n = 0; n < nodes_per_cell; ++n)
            {
                connectivity.push_back(block.connectivity[c * nodes_per_cell + n]);
            }
            current_offset += nodes_per_cell;
            offsets.push_back(current_offset);
            types.push_back(static_cast<uint8_t>(vtk_type_id));
        }
    }

    piece.append_attribute("NumberOfPoints") = std::to_string(mesh.points.size() / 3).c_str(); // Assuming 3D points
    piece.append_attribute("NumberOfCells") = std::to_string(num_cells).c_str();

    // Write Points
    pugi::xml_node points_node = piece.append_child("Points");
    pugi::xml_node pt_array = points_node.append_child("DataArray");
    pt_array.append_attribute("type") = get_vtk_type_string<T_COORDS>().c_str();
    pt_array.append_attribute("Name") = "Points";
    pt_array.append_attribute("NumberOfComponents") = "3";
    pt_array.append_attribute("format") = "binary";

    std::string b64_pts = encode_vector(mesh.points);
    pt_array.append_child(pugi::node_pcdata).set_value(("\n" + b64_pts + "\n").c_str());

    // Write Cells
    pugi::xml_node cells_node = piece.append_child("Cells");

    auto add_array = [&](const char* name, const auto& vec, const std::string& type_str) {
        pugi::xml_node arr = cells_node.append_child("DataArray");
        arr.append_attribute("type") = type_str.c_str();
        arr.append_attribute("Name") = name;
        arr.append_attribute("format") = "binary";
        std::string b64 = encode_vector(vec);
        arr.append_child(pugi::node_pcdata).set_value(("\n" + b64 + "\n").c_str());
    };

    add_array("connectivity", connectivity, get_vtk_type_string<T_INDEX>());
    add_array("offsets", offsets, get_vtk_type_string<T_INDEX>());
    add_array("types", types, "UInt8");

    if (!doc.save_file(path.c_str(), "  "))
    {
        throw std::runtime_error(std::format("Failed to write XML: {}", path.string()));
    }
}

// ==============================================================================
// EXPLICIT TEMPLATE INSTANTIATIONS
// ==============================================================================
template Mesh<int64_t, double, double> read(const std::filesystem::path&);
template void write(const Mesh<int64_t, double, double>&, const std::filesystem::path&);
template void register_format<int64_t, double, double>();

} // namespace mesh_tools::io::vtu
