// Reading VTU files (VTK XML UnstructuredGrid): read_vtu().
//
// A file is a <VTKFile> header (encoding), optional <FieldData> and any number of
// <Piece>s. Each piece has its own points, cells referencing them with piece-local
// ids, and point / cell data. All pieces are merged into one mesh: cells go into
// one block per element type, compound VTK cells are decomposed into supported
// elements, and cell data is sliced into the blocks at the end.
#include <formats/io_vtu.hpp>

#include "vtu/vtk_cells.hpp"
#include "vtu/vtu_arrays.hpp"

#include <io_log.hpp>
#include <mesh.hpp>
#include <pugixml.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <format>
#include <fstream>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

namespace mesh_tools::io::vtu
{

using namespace detail;

namespace
{

// ---------------------------------------------------------------------------
// The file and its encoding
// ---------------------------------------------------------------------------

// The file contents, prepared for pugixml. Raw appended data (binary bytes that
// are not valid XML) is cut out of the text before parsing and kept separately.
struct LoadedFile
{
    std::string xml;
    std::string raw_appended;
    bool has_raw_appended = false;
};

LoadedFile load_vtu_file(const std::string& path)
{
    std::ifstream in(path, std::ios::binary);
    if (!in)
    {
        throw std::runtime_error(std::format("Cannot open file: {}", path));
    }
    LoadedFile f;
    in.seekg(0, std::ios::end);
    const std::streamoff end_pos = in.tellg();
    if (end_pos < 0)
    {
        throw std::runtime_error(std::format("Cannot determine size of VTU file: {}", path));
    }
    f.xml.resize(static_cast<size_t>(end_pos));
    in.seekg(0, std::ios::beg);
    if (!f.xml.empty() && !in.read(f.xml.data(), static_cast<std::streamsize>(f.xml.size())))
    {
        throw std::runtime_error(std::format("Failed reading VTU file: {}", path));
    }

    const size_t tag = f.xml.find("<AppendedData");
    if (tag == std::string::npos)
    {
        return f;
    }
    const size_t tag_end = f.xml.find('>', tag);
    if (tag_end == std::string::npos)
    {
        return f;
    }
    const std::string_view tag_text = std::string_view(f.xml).substr(tag, tag_end - tag);
    if (tag_text.find("\"raw\"") == std::string_view::npos && tag_text.find("'raw'") == std::string_view::npos)
    {
        return f; // base64: valid XML, handled by pugixml
    }

    const size_t marker = f.xml.find('_', tag_end);
    const size_t close = f.xml.rfind("</AppendedData>");
    if (marker == std::string::npos || close == std::string::npos || close < marker)
    {
        throw std::runtime_error("Malformed raw <AppendedData> section.");
    }
    f.raw_appended = f.xml.substr(marker + 1, close - marker - 1);
    f.xml.erase(marker + 1, close - marker - 1);
    f.has_raw_appended = true;
    return f;
}

std::string_view get_appended_base64(const pugi::xml_document& doc)
{
    pugi::xml_node app_node = doc.child("VTKFile").child("AppendedData");
    if (!app_node)
    {
        return {};
    }
    std::string_view text = app_node.child_value();
    while (!text.empty() && std::isspace(static_cast<unsigned char>(text.front())))
    {
        text.remove_prefix(1);
    }
    if (!text.empty() && text.front() == '_')
    {
        text.remove_prefix(1);
    }
    return text;
}

// How the DataArrays of the file are encoded: header word size, byte order,
// compression (the <VTKFile> attributes), and where the appended data is.
ReadContext read_encoding(const pugi::xml_document& doc, const LoadedFile& file)
{
    const pugi::xml_node vtk_file_node = doc.child("VTKFile");
    ReadContext ctx;
    const std::string_view header_type = vtk_file_node.attribute("header_type").value();
    if (header_type.empty() || header_type == "UInt32")
    {
        ctx.layout.header_bytes = 4;
    }
    else if (header_type == "UInt64")
    {
        ctx.layout.header_bytes = 8;
    }
    else
    {
        throw std::runtime_error(std::format("Unsupported VTU header_type '{}'.", header_type));
    }

    const std::string_view byte_order = vtk_file_node.attribute("byte_order").value();
    ctx.layout.big_endian = byte_order == "BigEndian";

    const std::string_view compressor = vtk_file_node.attribute("compressor").value();
    if (!compressor.empty() && compressor != "vtkZLibDataCompressor")
    {
        throw std::runtime_error(std::format("Unsupported VTU compressor '{}' (only zlib is supported).", compressor));
    }
    ctx.layout.compressed = !compressor.empty();

    if (file.has_raw_appended)
    {
        ctx.appended_raw = file.raw_appended;
    }
    else
    {
        ctx.appended_base64 = get_appended_base64(doc);
    }
    return ctx;
}

// A data array (point / cell / field data), or nullopt with a warning for
// non-numeric arrays (String, ...), which carry metadata we cannot represent.
std::optional<DataVariant> read_data_array(pugi::xml_node arr, const ReadContext& ctx, const std::string& path)
{
    const std::string_view type = arr.attribute("type").value();
    if (!visit_vtu_type(type, [](auto) {}))
    {
        io_log.warning("{}: skipping {} (unsupported data type).", path, describe_array(arr));
        return std::nullopt;
    }
    return read_array<DataVariant>(arr, ctx);
}

// <FieldData>: arrays that belong to the whole mesh.
void read_field_data(pugi::xml_node grid, const ReadContext& ctx, const std::string& path, DynamicMesh& mesh)
{
    for (pugi::xml_node arr = grid.child("FieldData").child("DataArray"); arr; arr = arr.next_sibling("DataArray"))
    {
        auto data = read_data_array(arr, ctx, path);
        if (!data)
        {
            continue;
        }
        Field field;
        field.name = arr.attribute("Name").value();
        field.num_components = arr.attribute("NumberOfComponents").as_uint(1);
        field.data = std::move(*data);
        mesh.field_data[field.name] = std::move(field);
    }
}

// The three cell arrays of a piece, as stored in the file.
struct PieceCells
{
    std::vector<int64_t> connectivity; // piece-local point ids, VTK node order
    std::vector<int64_t> offsets;      // end of each cell in `connectivity`
    std::vector<uint8_t> types;        // VTK cell type per cell
};

PieceCells read_piece_cells(pugi::xml_node piece, const ReadContext& ctx)
{
    PieceCells cells;
    for (pugi::xml_node arr = piece.child("Cells").child("DataArray"); arr; arr = arr.next_sibling("DataArray"))
    {
        const std::string_view name = arr.attribute("Name").value();
        if (name == "types")
        {
            cells.types = read_int_array<uint8_t>(arr, ctx);
        }
        else if (name == "connectivity")
        {
            cells.connectivity = read_int_array<int64_t>(arr, ctx);
        }
        else if (name == "offsets")
        {
            cells.offsets = read_int_array<int64_t>(arr, ctx);
        }
        // "faces" / "faceoffsets" (polyhedra) are ignored: polyhedra are not supported.
    }
    if (cells.offsets.size() != cells.types.size())
    {
        throw std::runtime_error("VTU cell 'offsets' and 'types' arrays differ in length.");
    }
    return cells;
}

// The arrays of one data section (<PointData> or <CellData>) of all pieces, per
// name; merged once all pieces are read. A name must have the same number of
// components in every piece.
struct DataParts
{
    const char* section = ""; // "PointData" / "CellData" (also for messages)
    std::unordered_map<std::string, std::vector<DataVariant>> parts;
    std::unordered_map<std::string, size_t> components;

    void add_piece(pugi::xml_node piece, const ReadContext& ctx, const std::string& path)
    {
        for (pugi::xml_node arr = piece.child(section).child("DataArray"); arr; arr = arr.next_sibling("DataArray"))
        {
            std::string name = arr.attribute("Name").value();
            auto data = read_data_array(arr, ctx, path);
            if (!data)
            {
                continue;
            }
            size_t comps = arr.attribute("NumberOfComponents").as_uint(1);
            auto [it, inserted] = components.try_emplace(name, comps);
            if (!inserted && it->second != comps)
            {
                throw std::runtime_error(
                    std::format("{} '{}' has inconsistent NumberOfComponents across pieces.", section, name));
            }
            parts[name].push_back(std::move(*data));
        }
    }

    // All pieces' parts of one array, concatenated (it must be in every piece).
    DataVariant merged(const std::string& name, size_t piece_count) const
    {
        const auto& p = parts.at(name);
        if (p.size() != piece_count)
        {
            throw std::runtime_error(std::format("{} '{}' is missing in some pieces.", section, name));
        }
        return concat_variants(p);
    }
};

// ---------------------------------------------------------------------------
// Merging the pieces
// ---------------------------------------------------------------------------

// Builds one mesh from the pieces of a file. Each piece's points are appended to
// the mesh points, so its cells' point ids are shifted by `m_point_offset`; its
// cells get global ids (`m_cell_base` + index in the piece), which tell at the end
// which cell data value belongs to which cell of which block.
class PieceMerger
{
  public:
    PieceMerger(DynamicMesh& mesh, const ReadContext& ctx, const std::string& path, bool skip_unsupported_cells)
        : m_mesh(mesh), m_ctx(ctx), m_path(path), m_skip_unsupported(skip_unsupported_cells)
    {
    }

    void add_piece(pugi::xml_node piece)
    {
        ++m_piece_count;
        const CoordsVariant* points = read_points(piece);
        add_cells(read_piece_cells(piece, m_ctx), points);
        m_point_data.add_piece(piece, m_ctx, m_path);
        m_cell_data.add_piece(piece, m_ctx, m_path);
        m_cell_base += m_piece_cell_count;
    }

    // Merges the collected points and data into the mesh.
    void finish()
    {
        if (m_empty_cells > 0)
        {
            io_log.info("{}: dropped {} empty cell(s) (VTK_EMPTY_CELL).", m_path, m_empty_cells);
        }
        for (const auto& [type, count] : m_skipped_cells)
        {
            io_log.warning("{}: skipped {} cell(s) of unsupported type {}.", m_path, count, vtk_cell_type_name(type));
        }

        m_mesh.points = m_point_parts.empty() ? CoordsVariant{std::vector<double>{}} : concat_variants(m_point_parts);
        for (const auto& [name, comps] : m_point_data.components)
        {
            m_mesh.point_data[name] = Field{name, comps, m_point_data.merged(name, m_piece_count)};
        }
        slice_cell_data_into_blocks();
    }

  private:
    // The piece's points (appended to the mesh points), or nullptr without points.
    const CoordsVariant* read_points(pugi::xml_node piece)
    {
        m_point_offset += m_piece_point_count;
        m_piece_point_count = 0;
        pugi::xml_node points_arr = piece.child("Points").child("DataArray");
        if (!points_arr)
        {
            if (piece.attribute("NumberOfPoints").as_ullong() != 0)
            {
                throw std::runtime_error("Invalid VTU format: Piece is missing its Points DataArray.");
            }
            return nullptr;
        }
        m_point_parts.push_back(read_array<CoordsVariant>(points_arr, m_ctx));
        m_piece_point_count =
            static_cast<int64_t>(std::visit([](const auto& v) { return v.size(); }, m_point_parts.back()) / 3);
        return &m_point_parts.back();
    }

    // Sorts the piece's cells into the blocks: cells of a type that maps 1:1 onto an
    // element type are copied (node order permuted), compound cells are decomposed.
    void add_cells(const PieceCells& cells, const CoordsVariant* points)
    {
        m_piece_cell_count = static_cast<int64_t>(cells.types.size());
        int64_t begin = 0;
        for (size_t i = 0; i < cells.types.size(); ++i)
        {
            const int64_t end = cells.offsets[i];
            if (end < begin)
            {
                throw std::runtime_error("VTU cell offsets are not monotonically increasing.");
            }
            add_cell(cells, cells.types[i], begin, end, m_cell_base + static_cast<int64_t>(i), points);
            begin = end;
        }
    }

    // One cell: nodes [begin, end) of the piece's connectivity.
    void add_cell(const PieceCells& cells, uint8_t type, int64_t begin, int64_t end, int64_t global_cell_id,
                  const CoordsVariant* points)
    {
        if (type == 0) // VTK_EMPTY_CELL: no nodes, nothing to keep
        {
            ++m_empty_cells;
            return;
        }
        const std::optional<VTK_ElementType> vtk_type = to_vtk_element_type(type);
        if (!vtk_type)
        {
            // Offsets tell us where the next cell starts, so skipping is safe.
            if (!m_skip_unsupported)
            {
                throw std::runtime_error(
                    std::format("Unsupported VTK cell type: {} (cell {}). Pass skip_unsupported_cells=true "
                                "to ignore such cells.",
                                vtk_cell_type_name(type), global_cell_id));
            }
            ++m_skipped_cells[type];
            return;
        }
        if (is_direct_vtk_type(*vtk_type))
        {
            add_direct_cell(cells, type, *vtk_type, begin, end, global_cell_id);
        }
        else
        {
            add_decomposed_cell(cells, *vtk_type, begin, end, global_cell_id, points);
        }
    }

    // A cell of a type that maps 1:1 onto an element type.
    void add_direct_cell(const PieceCells& cells, uint8_t type, VTK_ElementType vtk_type, int64_t begin, int64_t end,
                         int64_t global_cell_id)
    {
        // Per VTK type: target block, node count and permutation (looked up once).
        DirectType& direct = m_direct_types[type];
        if (!direct.valid)
        {
            const ElementType el_type = vtk_to_element(vtk_type);
            direct = {true, block_for(el_type), static_cast<int64_t>(el_type.num_linear_nodes),
                      get_vtk_permutation(vtk_type)};
        }
        const int64_t n_in = end - begin;
        if (n_in != direct.num_nodes)
        {
            throw std::runtime_error(std::format("VTU cell {} (type {}) references {} nodes, expected {}.",
                                                 global_cell_id, type, n_in, direct.num_nodes));
        }
        if (end > static_cast<int64_t>(cells.connectivity.size()))
        {
            throw std::runtime_error("VTU cell offsets exceed the connectivity array.");
        }

        auto& conn_vec = std::get<std::vector<int64_t>>(m_mesh.cell_blocks[direct.block].connectivity);
        const int64_t* cell = cells.connectivity.data() + begin;
        for (int64_t n = 0; n < n_in; ++n)
        {
            conn_vec.push_back(cell[direct.permutation.empty() ? n : direct.permutation[n]] + m_point_offset);
        }
        m_block_cell_ids[direct.block].push_back(global_cell_id);
    }

    // A compound cell, decomposed into supported elements (polygons need the node
    // coordinates for the triangulation). The parts share the cell's cell data.
    void add_decomposed_cell(const PieceCells& cells, VTK_ElementType vtk_type, int64_t begin, int64_t end,
                             int64_t global_cell_id, const CoordsVariant* points)
    {
        const size_t n_in = static_cast<size_t>(end - begin);
        auto node_at = [&](int64_t index) -> int64_t {
            if (index < 0 || size_t(index) >= cells.connectivity.size())
            {
                throw std::runtime_error("VTU cell offsets exceed the connectivity array.");
            }
            return cells.connectivity[size_t(index)];
        };

        DecomposedCell decomp;
        if (vtk_type == VTK_ElementType::POLYGON)
        {
            decomp = decompose_polygon(n_in, [&](size_t k) {
                const int64_t local = node_at(begin + static_cast<int64_t>(k));
                if (!points)
                {
                    throw std::runtime_error("VTU polygon references a node out of range.");
                }
                return std::visit(
                    [&](const auto& pts) {
                        if (local < 0 || size_t(3 * local + 2) >= pts.size())
                        {
                            throw std::runtime_error("VTU polygon references a node out of range.");
                        }
                        return std::array<double, 3>{double(pts[3 * local]), double(pts[3 * local + 1]),
                                                     double(pts[3 * local + 2])};
                    },
                    *points);
            });
        }
        else
        {
            decomp = decompose_vtk_cell(vtk_type, n_in);
        }

        const size_t block = block_for(decomp.element);
        auto& conn_vec = std::get<std::vector<int64_t>>(m_mesh.cell_blocks[block].connectivity);
        for (const auto& child : decomp.children)
        {
            for (int64_t idx : child)
            {
                conn_vec.push_back(node_at(begin + idx) + m_point_offset);
            }
            m_block_cell_ids[block].push_back(global_cell_id);
        }
    }

    // The block of an element type (created on first use).
    size_t block_for(const ElementType& el_type)
    {
        auto it = std::ranges::find(m_mesh.cell_blocks, el_type, &DynamicMesh::CellBlock::element_type);
        if (it != m_mesh.cell_blocks.end())
        {
            return size_t(std::distance(m_mesh.cell_blocks.begin(), it));
        }
        DynamicMesh::CellBlock block;
        block.name = el_type.get_friendly_name() + "_block";
        block.element_type = el_type;
        block.connectivity = std::vector<int64_t>{};
        m_mesh.cell_blocks.push_back(std::move(block));
        m_block_cell_ids.emplace_back();
        return m_mesh.cell_blocks.size() - 1;
    }

    // Cell data is per file cell; every block gets the values of its cells (decomposed
    // parts repeat their parent's value).
    void slice_cell_data_into_blocks()
    {
        if (m_mesh.cell_blocks.empty())
        {
            return;
        }
        // Fast path: 1 cell block with identity 0..N-1 order -> move directly without copying.
        bool identity_single_block = (m_mesh.cell_blocks.size() == 1);
        if (identity_single_block)
        {
            const auto& ids = m_block_cell_ids[0];
            for (size_t i = 0; i < ids.size(); ++i)
            {
                if (ids[i] != static_cast<int64_t>(i))
                {
                    identity_single_block = false;
                    break;
                }
            }
        }
        for (const auto& [name, comps] : m_cell_data.components)
        {
            DataVariant data = m_cell_data.merged(name, m_piece_count);
            const size_t k = comps;
            if (identity_single_block)
            {
                const size_t expected = m_block_cell_ids[0].size() * k;
                const size_t actual = std::visit([](const auto& vec) { return vec.size(); }, data);
                if (actual == expected)
                {
                    m_mesh.cell_blocks[0].cell_data[name] = Field{name, k, std::move(data)};
                    continue;
                }
            }
            for (size_t b = 0; b < m_mesh.cell_blocks.size(); ++b)
            {
                const auto& ids = m_block_cell_ids[b];
                DataVariant slice = std::visit(
                    [&ids, k, &name](const auto& vec) -> DataVariant {
                        using T = typename std::decay_t<decltype(vec)>::value_type;
                        std::vector<T> out;
                        out.reserve(ids.size() * k);
                        for (int64_t cell : ids)
                        {
                            if ((size_t(cell) + 1) * k > vec.size())
                            {
                                throw std::runtime_error(
                                    std::format("CellData '{}' is shorter than the cell count.", name));
                            }
                            for (size_t c = 0; c < k; ++c)
                            {
                                out.push_back(vec[size_t(cell) * k + c]);
                            }
                        }
                        return DataVariant{std::move(out)};
                    },
                    data);
                m_mesh.cell_blocks[b].cell_data[name] = Field{name, k, std::move(slice)};
            }
        }
    }

    struct DirectType
    {
        bool valid = false;
        size_t block = 0;
        int64_t num_nodes = 0;
        std::span<const int> permutation;
    };

    DynamicMesh& m_mesh;
    const ReadContext& m_ctx;
    const std::string& m_path;
    bool m_skip_unsupported = false;

    std::vector<CoordsVariant> m_point_parts; // per piece
    DataParts m_point_data{"PointData"};
    DataParts m_cell_data{"CellData"};
    std::vector<std::vector<int64_t>> m_block_cell_ids; // per block: global ids of its cells, in order
    std::array<DirectType, 256> m_direct_types{};       // per VTK type id
    std::map<uint8_t, size_t> m_skipped_cells;          // unsupported cells per VTK type id
    size_t m_empty_cells = 0;

    size_t m_piece_count = 0;
    int64_t m_point_offset = 0;      // points of the pieces before the current one
    int64_t m_piece_point_count = 0; // points of the current piece
    int64_t m_cell_base = 0;         // cells of the pieces before the current one
    int64_t m_piece_cell_count = 0;  // cells of the current piece
};

} // namespace

DynamicMesh read_vtu(const std::string& path, const IOArgs& args)
{
    auto bool_arg = [&args](const char* key, bool fallback) {
        const auto it = args.find(key);
        return it == args.end() ? fallback : std::get<bool>(it->second);
    };

    const LoadedFile file = load_vtu_file(path);
    pugi::xml_document doc;
    if (!doc.load_buffer(file.xml.data(), file.xml.size()))
    {
        throw std::runtime_error(std::format("Failed to parse XML: {}", path));
    }
    if (std::string_view(doc.child("VTKFile").attribute("type").value()) != "UnstructuredGrid")
    {
        throw std::runtime_error(std::format("Not a VTU (UnstructuredGrid) file: {}", path));
    }
    const ReadContext ctx = read_encoding(doc, file);

    const pugi::xml_node grid = doc.child("VTKFile").child("UnstructuredGrid");
    if (!grid.child("Piece"))
    {
        throw std::runtime_error("Invalid VTU format: missing Piece.");
    }

    DynamicMesh mesh;
    read_field_data(grid, ctx, path, mesh);

    PieceMerger merger(mesh, ctx, path, bool_arg("skip_unsupported_cells", false));
    for (pugi::xml_node piece = grid.child("Piece"); piece; piece = piece.next_sibling("Piece"))
    {
        merger.add_piece(piece);
    }
    merger.finish();

    // Complex fields are stored as '<name>_real' / '<name>_imag' pairs (VTU has no complex type).
    if (bool_arg("merge_complex", false))
    {
        mesh.merge_complex();
    }
    return mesh;
}

} // namespace mesh_tools::io::vtu
