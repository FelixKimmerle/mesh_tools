// Writing VTU files (VTK XML UnstructuredGrid): write_vtu().
//
// The mesh is written as one <Piece>: the cell blocks one after another as VTK
// cells (connectivity / offsets / types), point, cell and field data as
// DataArrays in one of three encodings (ascii, inline base64 "binary", or
// "appended" base64 after the XML), optionally zlib compressed.
#include <formats/io_vtu.hpp>

#include "vtu/vtk_cells.hpp"
#include "vtu/vtu_arrays.hpp"

#include <mesh.hpp>
#include <pugixml.hpp>

#include <algorithm>
#include <charconv>
#include <complex>
#include <format>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace mesh_tools::io::vtu
{

using namespace detail;

namespace
{

// The `args` of write_vtu().
struct WriteOptions
{
    std::string format = "binary"; // "ascii", "binary" (inline base64) or "appended"
    bool compress = false;         // zlib, binary / appended only
    size_t header_bytes = 4;       // 4: UInt32 headers, 8: UInt64
    bool use_pixel_voxel = false;  // write quads / hexes as VTK_PIXEL / VTK_VOXEL

    bool ascii() const
    {
        return format == "ascii";
    }
    bool appended() const
    {
        return format == "appended";
    }
};

WriteOptions parse_write_options(const IOArgs& args)
{
    WriteOptions o;
    if (args.count("binary"))
    {
        o.format = std::get<bool>(args.at("binary")) ? "binary" : "ascii";
    }
    if (args.count("format"))
    {
        o.format = std::get<std::string>(args.at("format"));
    }
    if (args.count("compression"))
    {
        const auto& val = args.at("compression");
        if (const auto* b = std::get_if<bool>(&val))
        {
            o.compress = *b;
        }
        else if (const auto* s = std::get_if<std::string>(&val))
        {
            if (s->empty() || *s == "none")
            {
                o.compress = false;
            }
            else if (*s == "zlib")
            {
                o.compress = true;
            }
            else
            {
                throw std::invalid_argument("Unsupported VTU compression '" + *s + "' (only 'zlib' is supported)");
            }
        }
    }
    if (args.count("compress"))
    {
        o.compress = std::get<bool>(args.at("compress"));
    }
    if (o.format != "appended" && o.format != "binary" && o.format != "ascii")
    {
        throw std::invalid_argument("Invalid VTU format: must be 'ascii', 'binary', or 'appended'");
    }
    if (args.count("header_type"))
    {
        const std::string& ht = std::get<std::string>(args.at("header_type"));
        if (ht == "UInt64")
        {
            o.header_bytes = 8;
        }
        else if (ht != "UInt32")
        {
            throw std::invalid_argument("Invalid VTU header_type: must be 'UInt32' or 'UInt64'");
        }
    }
    if (args.count("use_pixel_voxel"))
    {
        o.use_pixel_voxel = std::get<bool>(args.at("use_pixel_voxel"));
    }
    return o;
}

// The cell blocks as VTK cell arrays: all blocks one after another, nodes in VTK
// order. Connectivity keeps the index type of the first block.
struct VtuCells
{
    IndexVariant connectivity;
    std::vector<int64_t> offsets;
    std::vector<uint8_t> types;
    size_t count = 0;
};

VtuCells flatten_cells(const DynamicMesh& mesh, bool use_pixel_voxel)
{
    VtuCells cells;
    if (mesh.cell_blocks.empty())
    {
        return cells;
    }
    int64_t offset = 0;
    std::visit(
        [&](const auto& first_conn) {
            using IndexType = typename std::decay_t<decltype(first_conn)>::value_type;
            std::vector<IndexType> flat;
            for (const auto& block : mesh.cell_blocks)
            {
                const VTK_ElementType vtk_type = element_to_vtk(block.element_type, use_pixel_voxel);
                const int64_t nodes_per_cell = block.element_type.num_linear_nodes;
                const std::span<const int> permutation = get_vtk_permutation(vtk_type);
                std::visit(
                    [&](const auto& vec) {
                        const size_t block_cells = vec.size() / nodes_per_cell;
                        cells.count += block_cells;
                        for (size_t c = 0; c < block_cells; ++c)
                        {
                            for (int64_t n = 0; n < nodes_per_cell; ++n)
                            {
                                const int64_t read = permutation.empty() ? n : permutation[n];
                                flat.push_back(static_cast<IndexType>(vec[c * nodes_per_cell + read]));
                            }
                            offset += nodes_per_cell;
                            cells.offsets.push_back(offset);
                            cells.types.push_back(std::to_underlying(vtk_type));
                        }
                    },
                    block.connectivity);
            }
            cells.connectivity = std::move(flat);
        },
        mesh.cell_blocks[0].connectivity);
    return cells;
}

// Writes DataArrays in the chosen encoding. Appended arrays only get an offset;
// their data is collected and written as <AppendedData> by finish().
class DataArrayWriter
{
  public:
    explicit DataArrayWriter(const WriteOptions& options) : m_options(options)
    {
    }

    // One array of `comps`-wide tuples (VTU stores data as one flat array; anything
    // else, e.g. ragged data, is an error).
    template <typename Variant>
    void write(pugi::xml_node parent, const std::string& name, const Variant& data, size_t comps)
    {
        const size_t flat_size = std::visit([](const auto& vec) { return vec.size(); }, data);
        if (comps == 0 || flat_size % comps != 0)
        {
            throw std::runtime_error(std::format(
                "DataArray '{}': data size {} is not divisible by NumberOfComponents {}.", name, flat_size, comps));
        }

        auto arr = parent.append_child("DataArray");
        arr.append_attribute("Name") = name.c_str();
        if (comps > 1)
        {
            arr.append_attribute("NumberOfComponents") = std::to_string(comps).c_str();
        }
        arr.append_attribute("format") = m_options.format.c_str();
        std::visit(
            [&](const auto& vec) {
                using T = typename std::decay_t<decltype(vec)>::value_type;
                arr.append_attribute("type") = vtu_type_str<T>();
                if (m_options.ascii())
                {
                    arr.append_child(pugi::node_pcdata).set_value(ascii_text(vec).c_str());
                }
                else
                {
                    write_binary(arr, reinterpret_cast<const unsigned char*>(vec.data()), vec.size() * sizeof(T));
                }
            },
            data);
    }

    // A field; VTU has no complex type, so complex fields become two arrays
    // '<name>_real' / '<name>_imag' (read_vtu's merge_complex merges them back).
    void write_field(pugi::xml_node parent, const std::string& name, const Field& field)
    {
        const auto* complex_vec = std::get_if<std::vector<std::complex<double>>>(&field.data);
        if (!complex_vec)
        {
            write(parent, name, field.data, field.num_components);
            return;
        }
        std::vector<double> re;
        std::vector<double> im;
        re.reserve(complex_vec->size());
        im.reserve(complex_vec->size());
        for (const auto& z : *complex_vec)
        {
            re.push_back(z.real());
            im.push_back(z.imag());
        }
        write(parent, name + "_real", DataVariant{std::move(re)}, field.num_components);
        write(parent, name + "_imag", DataVariant{std::move(im)}, field.num_components);
    }

    // The <AppendedData> section (appended format only).
    void finish(pugi::xml_node vtk_file)
    {
        if (!m_options.appended())
        {
            return;
        }
        pugi::xml_node node = vtk_file.append_child("AppendedData");
        node.append_attribute("encoding") = "base64";
        node.append_child(pugi::node_pcdata).set_value(m_appended.c_str());
    }

  private:
    void write_binary(pugi::xml_node arr, const unsigned char* bytes, size_t size)
    {
        const std::string b64 = compress_and_encode(bytes, size, m_options.compress, m_options.header_bytes);
        if (m_options.appended())
        {
            arr.append_attribute("offset") = std::to_string(m_appended.size() - 1).c_str(); // after the '_'
            m_appended += b64;
        }
        else
        {
            arr.append_child(pugi::node_pcdata).set_value(("\n" + b64 + "\n").c_str());
        }
    }

    template <typename T> static std::string ascii_text(const std::vector<T>& values)
    {
        if constexpr (!std::is_arithmetic_v<T>)
        {
            throw std::logic_error("Complex data must be split into real/imag before VTU serialization.");
        }
        else
        {
            std::string out;
            out.reserve(values.size() * (std::is_floating_point_v<T> ? 16 : 6));
            char buf[64];
            for (const auto& val : values)
            {
                std::to_chars_result res{};
                if constexpr (std::is_same_v<T, uint8_t> || std::is_same_v<T, int8_t>)
                {
                    res = std::to_chars(buf, buf + sizeof(buf), static_cast<int>(val));
                }
                else
                {
                    res = std::to_chars(buf, buf + sizeof(buf), val);
                }
                out.append(buf, res.ptr);
                out.push_back(' ');
            }
            return out;
        }
    }

    const WriteOptions& m_options;
    std::string m_appended = "_"; // the '_' marks the start of the data
};

// Cell data is written per file cell, so only fields that every block has.
std::vector<std::string> common_cell_fields(const DynamicMesh& mesh)
{
    std::vector<std::string> names;
    if (mesh.cell_blocks.empty())
    {
        return names;
    }
    for (const auto& [name, field] : mesh.cell_blocks.front().cell_data)
    {
        if (std::ranges::all_of(mesh.cell_blocks, [&name](const auto& b) { return b.cell_data.count(name) > 0; }))
        {
            names.push_back(name);
        }
    }
    return names;
}

// A cell data field of all blocks, in block order (= the order of the written cells).
Field merged_cell_field(const DynamicMesh& mesh, const std::string& name)
{
    std::vector<const DataVariant*> parts;
    parts.reserve(mesh.cell_blocks.size());
    for (const auto& block : mesh.cell_blocks)
    {
        parts.push_back(&block.cell_data.at(name).data);
    }
    return Field{name, mesh.cell_blocks.front().cell_data.at(name).num_components, concat_variants(parts)};
}

} // namespace

void write_vtu(const DynamicMesh& mesh, const std::string& path, const IOArgs& args)
{
    const WriteOptions options = parse_write_options(args);

    pugi::xml_document doc;
    pugi::xml_node decl = doc.append_child(pugi::node_declaration);
    decl.append_attribute("version") = "1.0";
    pugi::xml_node vtk_file = doc.append_child("VTKFile");
    vtk_file.append_attribute("type") = "UnstructuredGrid";
    vtk_file.append_attribute("version") = "0.1";
    vtk_file.append_attribute("byte_order") = "LittleEndian";
    vtk_file.append_attribute("header_type") = options.header_bytes == 8 ? "UInt64" : "UInt32";
    if (options.compress && !options.ascii())
    {
        vtk_file.append_attribute("compressor") = "vtkZLibDataCompressor";
    }

    pugi::xml_node grid = vtk_file.append_child("UnstructuredGrid");
    pugi::xml_node field_data_node; // must precede <Piece>
    if (!mesh.field_data.empty())
    {
        field_data_node = grid.append_child("FieldData");
    }
    pugi::xml_node piece = grid.append_child("Piece");

    VtuCells cells = flatten_cells(mesh, options.use_pixel_voxel);
    const size_t num_points = std::visit([](const auto& vec) { return vec.size() / 3; }, mesh.points);
    piece.append_attribute("NumberOfPoints") = std::to_string(num_points).c_str();
    piece.append_attribute("NumberOfCells") = std::to_string(cells.count).c_str();

    // Arrays in file order (appended offsets follow it).
    DataArrayWriter writer(options);
    for (const auto& [name, field] : mesh.field_data)
    {
        writer.write_field(field_data_node, name, field);
    }

    writer.write(piece.append_child("Points"), "Points", mesh.points, 3);

    pugi::xml_node cells_node = piece.append_child("Cells");
    writer.write(cells_node, "connectivity", cells.connectivity, 1);
    writer.write(cells_node, "offsets", IndexVariant{std::move(cells.offsets)}, 1);
    writer.write(cells_node, "types", DataVariant{std::move(cells.types)}, 1);

    if (!mesh.point_data.empty())
    {
        pugi::xml_node point_data = piece.append_child("PointData");
        for (const auto& [name, field] : mesh.point_data)
        {
            writer.write_field(point_data, name, field);
        }
    }

    const std::vector<std::string> cell_fields = common_cell_fields(mesh);
    if (!cell_fields.empty())
    {
        pugi::xml_node cell_data = piece.append_child("CellData");
        for (const auto& name : cell_fields)
        {
            writer.write_field(cell_data, name, merged_cell_field(mesh, name));
        }
    }

    writer.finish(vtk_file);
    if (!doc.save_file(path.c_str(), "  "))
    {
        throw std::runtime_error(std::format("Failed to write XML: {}", path));
    }
}

} // namespace mesh_tools::io::vtu
