// Legacy VTK (.vtk) format support: UNSTRUCTURED_GRID and POLYDATA, ASCII & BINARY (BigEndian).
//
// Reuses VTU's VTK cell mapping, node order permutations, and compound-cell
// decomposition (vtu/vtk_cells.hpp). Supports both VTK <= 4.2 inline CELLS and
// VTK 5.1 OFFSETS/CONNECTIVITY layouts, as well as SCALARS, VECTORS, NORMALS,
// TENSORS, and FIELD data sections.
#include <formats/io_vtk.hpp>

#include "vtu/vtk_cells.hpp"
#include "vtu/vtu_binary.hpp"

#include <io_log.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <complex>
#include <cstdint>
#include <format>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace mesh_tools::io::vtk_legacy
{

using namespace vtu::detail;

namespace
{

std::string upper(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return s;
}

std::string lower(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string trim(std::string_view sv)
{
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.front())))
    {
        sv.remove_prefix(1);
    }
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.back())))
    {
        sv.remove_suffix(1);
    }
    return std::string(sv);
}

bool next_line(std::istream& in, std::string& line)
{
    while (std::getline(in, line))
    {
        if (!line.empty() && line.back() == '\r')
        {
            line.pop_back();
        }
        line = trim(line);
        if (!line.empty())
        {
            return true;
        }
    }
    return false;
}

template <typename Fn> bool visit_vtk_scalar_type(const std::string& raw, Fn&& fn)
{
    const std::string t = lower(raw);
    if (t == "char" || t == "signed_char" || t == "int8" || t == "vtktypeint8")
    {
        fn(std::type_identity<int8_t>{});
    }
    else if (t == "unsigned_char" || t == "uint8" || t == "vtktypeuint8")
    {
        fn(std::type_identity<uint8_t>{});
    }
    else if (t == "short" || t == "int16" || t == "vtktypeint16")
    {
        fn(std::type_identity<int16_t>{});
    }
    else if (t == "unsigned_short" || t == "uint16" || t == "vtktypeuint16")
    {
        fn(std::type_identity<uint16_t>{});
    }
    else if (t == "int" || t == "int32" || t == "vtktypeint32")
    {
        fn(std::type_identity<int32_t>{});
    }
    else if (t == "unsigned_int" || t == "uint32" || t == "vtktypeuint32")
    {
        fn(std::type_identity<uint32_t>{});
    }
    else if (t == "long" || t == "vtktypeint64" || t == "vtkidtype" || t == "int64")
    {
        fn(std::type_identity<int64_t>{});
    }
    else if (t == "unsigned_long" || t == "vtktypeuint64" || t == "uint64")
    {
        fn(std::type_identity<uint64_t>{});
    }
    else if (t == "float" || t == "float32" || t == "vtktypefloat32")
    {
        fn(std::type_identity<float>{});
    }
    else if (t == "double" || t == "float64" || t == "vtktypefloat64")
    {
        fn(std::type_identity<double>{});
    }
    else
    {
        return false;
    }
    return true;
}

template <typename T> const char* legacy_vtk_type_str()
{
    if constexpr (std::is_same_v<T, int8_t>)
    {
        return "char";
    }
    if constexpr (std::is_same_v<T, uint8_t>)
    {
        return "unsigned_char";
    }
    if constexpr (std::is_same_v<T, int16_t>)
    {
        return "short";
    }
    if constexpr (std::is_same_v<T, uint16_t>)
    {
        return "unsigned_short";
    }
    if constexpr (std::is_same_v<T, int32_t>)
    {
        return "int";
    }
    if constexpr (std::is_same_v<T, uint32_t>)
    {
        return "unsigned_int";
    }
    if constexpr (std::is_same_v<T, int64_t>)
    {
        return "vtktypeint64";
    }
    if constexpr (std::is_same_v<T, uint64_t>)
    {
        return "vtktypeuint64";
    }
    if constexpr (std::is_same_v<T, float>)
    {
        return "float";
    }
    if constexpr (std::is_same_v<T, double>)
    {
        return "double";
    }
    throw std::runtime_error("Unsupported Legacy VTK data type.");
}

template <typename T> std::vector<T> read_values(std::istream& in, size_t count, bool binary)
{
    std::vector<T> out(count);
    if (count == 0)
    {
        return out;
    }
    if (binary)
    {
        if (!in.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(count * sizeof(T))))
        {
            throw std::runtime_error("Unexpected EOF while reading binary Legacy VTK data.");
        }
        if (!host_is_big_endian() && sizeof(T) > 1)
        {
            byteswap_inplace(reinterpret_cast<unsigned char*>(out.data()), sizeof(T), count);
        }
    }
    else
    {
        for (size_t i = 0; i < count; ++i)
        {
            if constexpr (std::is_same_v<T, int8_t> || std::is_same_v<T, uint8_t>)
            {
                int v = 0;
                if (!(in >> v))
                {
                    throw std::runtime_error("Unexpected EOF while reading ASCII Legacy VTK data.");
                }
                out[i] = static_cast<T>(v);
            }
            else
            {
                if (!(in >> out[i]))
                {
                    throw std::runtime_error("Unexpected EOF while reading ASCII Legacy VTK data.");
                }
            }
        }
    }
    return out;
}

template <typename T> void write_values(std::ostream& out, const std::vector<T>& vals, size_t cols, bool binary)
{
    if (binary)
    {
        if (!vals.empty())
        {
            if (!host_is_big_endian() && sizeof(T) > 1)
            {
                std::vector<T> swapped = vals;
                byteswap_inplace(reinterpret_cast<unsigned char*>(swapped.data()), sizeof(T), swapped.size());
                out.write(reinterpret_cast<const char*>(swapped.data()),
                          static_cast<std::streamsize>(swapped.size() * sizeof(T)));
            }
            else
            {
                out.write(reinterpret_cast<const char*>(vals.data()),
                          static_cast<std::streamsize>(vals.size() * sizeof(T)));
            }
        }
        out << "\n";
    }
    else
    {
        if constexpr (std::is_floating_point_v<T>)
        {
            out << std::setprecision(std::numeric_limits<T>::max_digits10);
        }
        const size_t step = std::max<size_t>(cols, 1);
        for (size_t i = 0; i < vals.size(); ++i)
        {
            if constexpr (std::is_same_v<T, int8_t> || std::is_same_v<T, uint8_t>)
            {
                out << static_cast<int>(vals[i]);
            }
            else
            {
                out << vals[i];
            }
            out << (((i + 1) % step == 0 || i + 1 == vals.size()) ? '\n' : ' ');
        }
    }
}

DataVariant read_data_variant(std::istream& in, const std::string& type_str, size_t count, bool binary)
{
    std::optional<DataVariant> res;
    if (!visit_vtk_scalar_type(
            type_str, [&]<typename T>(std::type_identity<T>) { res = DataVariant{read_values<T>(in, count, binary)}; }))
    {
        throw std::runtime_error("Unsupported Legacy VTK data type: '" + type_str + "'");
    }
    return std::move(*res);
}

// Reads either legacy (n cells each prefixed by count) or VTK 5.1 (OFFSETS + CONNECTIVITY)
// cell section and appends cells into (connectivity, offsets, types) with optional fixed VTK type.
void read_cell_list(std::istream& in, size_t n_header, size_t size_header, bool binary,
                    std::optional<uint8_t> fixed_type, std::vector<int64_t>& connectivity,
                    std::vector<int64_t>& offsets, std::vector<uint8_t>& types)
{
    // Peek next non-whitespace token to detect VTK 5.1 OFFSETS/CONNECTIVITY syntax
    const std::streampos saved = in.tellg();
    std::string probe;
    bool is_v51 = false;
    if (next_line(in, probe))
    {
        std::istringstream iss(probe);
        std::string kw;
        if (iss >> kw && upper(kw) == "OFFSETS")
        {
            is_v51 = true;
        }
    }

    if (is_v51)
    {
        // VTK 5.1: OFFSETS <type> (n_header entries, starting at 0) + CONNECTIVITY <type> (size_header entries)
        std::istringstream oiss(probe);
        std::string kw, off_type;
        oiss >> kw >> off_type;
        std::vector<int64_t> local_off;
        visit_vtk_scalar_type(off_type, [&]<typename T>(std::type_identity<T>) {
            auto v = read_values<T>(in, n_header, binary);
            local_off.assign(v.begin(), v.end());
        });

        std::string conn_hdr;
        if (!next_line(in, conn_hdr))
        {
            throw std::runtime_error("Legacy VTK 5.1: expected CONNECTIVITY after OFFSETS.");
        }
        std::istringstream ciss(conn_hdr);
        std::string ckw, conn_type;
        ciss >> ckw >> conn_type;
        std::vector<int64_t> local_conn;
        visit_vtk_scalar_type(conn_type, [&]<typename T>(std::type_identity<T>) {
            auto v = read_values<T>(in, size_header, binary);
            local_conn.assign(v.begin(), v.end());
        });

        const int64_t base = static_cast<int64_t>(connectivity.size());
        connectivity.insert(connectivity.end(), local_conn.begin(), local_conn.end());
        for (size_t i = 1; i < local_off.size(); ++i)
        {
            offsets.push_back(base + local_off[i]);
            if (fixed_type)
            {
                types.push_back(*fixed_type);
            }
        }
        return;
    }

    // Standard Legacy VTK (<= 4.2): rewind to start of binary/ASCII data
    in.clear();
    in.seekg(saved);
    const std::vector<int32_t> raw = read_values<int32_t>(in, size_header, binary);
    size_t pos = 0;
    for (size_t c = 0; c < n_header; ++c)
    {
        if (pos >= raw.size())
        {
            throw std::runtime_error("Truncated CELLS array in Legacy VTK file.");
        }
        const int32_t k = raw[pos++];
        if (k < 0 || pos + static_cast<size_t>(k) > raw.size())
        {
            throw std::runtime_error("Corrupt cell node count in Legacy VTK file.");
        }
        for (int32_t j = 0; j < k; ++j)
        {
            connectivity.push_back(raw[pos++]);
        }
        offsets.push_back(static_cast<int64_t>(connectivity.size()));
        if (fixed_type)
        {
            uint8_t t = *fixed_type;
            if (t == 7 && k == 3)
            {
                t = 5; // POLYGON with 3 nodes -> TRIANGLE
            }
            else if (t == 7 && k == 4)
            {
                t = 9; // POLYGON with 4 nodes -> QUAD
            }
            types.push_back(t);
        }
    }
}

void read_data_attributes(std::istream& in, size_t n_tuples, bool binary,
                          std::unordered_map<std::string, Field>& target, std::string& pushback_line)
{
    std::string line;
    while (next_line(in, line))
    {
        std::istringstream iss(line);
        std::string kw;
        iss >> kw;
        const std::string KW = upper(kw);

        if (KW == "POINT_DATA" || KW == "CELL_DATA" || KW == "POINTS" || KW == "CELLS" || KW == "CELL_TYPES" ||
            KW == "VERTICES" || KW == "LINES" || KW == "POLYGONS" || KW == "TRIANGLE_STRIPS")
        {
            pushback_line = line;
            return;
        }

        if (KW == "SCALARS")
        {
            std::string name, dtype;
            size_t ncomp = 1;
            iss >> name >> dtype;
            if (!(iss >> ncomp))
            {
                ncomp = 1;
            }
            // Optional LOOKUP_TABLE line
            const std::streampos before_lt = in.tellg();
            std::string lt_line;
            if (next_line(in, lt_line))
            {
                std::istringstream liss(lt_line);
                std::string lkw;
                if (!(liss >> lkw && upper(lkw) == "LOOKUP_TABLE"))
                {
                    in.clear();
                    in.seekg(before_lt);
                }
            }
            DataVariant dv = read_data_variant(in, dtype, n_tuples * ncomp, binary);
            target[name] = Field{name, ncomp, std::move(dv)};
        }
        else if (KW == "VECTORS" || KW == "NORMALS")
        {
            std::string name, dtype;
            iss >> name >> dtype;
            DataVariant dv = read_data_variant(in, dtype, n_tuples * 3, binary);
            target[name] = Field{name, 3, std::move(dv)};
        }
        else if (KW == "TENSORS")
        {
            std::string name, dtype;
            iss >> name >> dtype;
            DataVariant dv = read_data_variant(in, dtype, n_tuples * 9, binary);
            target[name] = Field{name, 9, std::move(dv)};
        }
        else if (KW == "COLOR_SCALARS")
        {
            std::string name;
            size_t ncomp = 1;
            iss >> name >> ncomp;
            DataVariant dv = binary ? DataVariant{read_values<uint8_t>(in, n_tuples * ncomp, true)}
                                    : DataVariant{read_values<float>(in, n_tuples * ncomp, false)};
            target[name] = Field{name, ncomp, std::move(dv)};
        }
        else if (KW == "FIELD")
        {
            std::string field_name;
            size_t num_arrays = 0;
            iss >> field_name >> num_arrays;
            for (size_t a = 0; a < num_arrays; ++a)
            {
                std::string arr_hdr;
                if (!next_line(in, arr_hdr))
                {
                    throw std::runtime_error("Unexpected EOF in Legacy VTK FIELD section.");
                }
                std::istringstream aiss(arr_hdr);
                std::string aname, adtype;
                size_t acomp = 1, atuples = 0;
                aiss >> aname >> acomp >> atuples >> adtype;
                DataVariant dv = read_data_variant(in, adtype, atuples * acomp, binary);
                target[aname] = Field{aname, acomp, std::move(dv)};
            }
        }
        else if (KW == "METADATA")
        {
            // Skip VTK 5.1 metadata block until blank line (or next known keyword)
            std::string mline;
            while (std::getline(in, mline))
            {
                if (trim(mline).empty())
                {
                    break;
                }
            }
        }
    }
}

void write_legacy_field(std::ostream& out, const std::string& name, const Field& field, size_t n_tuples, bool binary)
{
    const auto* cplx = std::get_if<std::vector<std::complex<double>>>(&field.data);
    if (cplx)
    {
        std::vector<double> re(cplx->size()), im(cplx->size());
        for (size_t i = 0; i < cplx->size(); ++i)
        {
            re[i] = (*cplx)[i].real();
            im[i] = (*cplx)[i].imag();
        }
        write_legacy_field(out, name + "_real", Field{name + "_real", field.num_components, DataVariant{std::move(re)}},
                           n_tuples, binary);
        write_legacy_field(out, name + "_imag", Field{name + "_imag", field.num_components, DataVariant{std::move(im)}},
                           n_tuples, binary);
        return;
    }

    const size_t k = std::max<size_t>(field.num_components, 1);
    std::visit(
        [&](const auto& vec) {
            using T = typename std::decay_t<decltype(vec)>::value_type;
            if constexpr (!std::is_arithmetic_v<T>)
            {
                return;
            }
            else
            {
                const char* tstr = legacy_vtk_type_str<T>();
                if (k == 1)
                {
                    out << "SCALARS " << name << " " << tstr << "\nLOOKUP_TABLE default\n";
                    write_values(out, vec, 1, binary);
                }
                else if (k == 3)
                {
                    out << "VECTORS " << name << " " << tstr << "\n";
                    write_values(out, vec, 3, binary);
                }
                else if (k == 9)
                {
                    out << "TENSORS " << name << " " << tstr << "\n";
                    write_values(out, vec, 9, binary);
                }
                else
                {
                    out << "SCALARS " << name << " " << tstr << " " << k << "\nLOOKUP_TABLE default\n";
                    write_values(out, vec, k, binary);
                }
            }
        },
        field.data);
}

} // namespace

DynamicMesh read_vtk(const std::string& filepath, const IOArgs& args)
{
    const bool skip_unsupported =
        args.count("skip_unsupported_cells") && std::get<bool>(args.at("skip_unsupported_cells"));
    const bool merge_complex = args.count("merge_complex") && std::get<bool>(args.at("merge_complex"));

    std::ifstream in(filepath, std::ios::binary);
    if (!in)
    {
        throw std::runtime_error(std::format("Cannot open Legacy VTK file: '{}'", filepath));
    }
    in.imbue(std::locale::classic());

    std::string header, title, format_line, dataset_line;
    if (!std::getline(in, header) || !std::getline(in, title) || !next_line(in, format_line) ||
        !next_line(in, dataset_line))
    {
        throw std::runtime_error(std::format("Truncated Legacy VTK header in '{}'", filepath));
    }

    const std::string fmt_upper = upper(format_line);
    if (fmt_upper != "ASCII" && fmt_upper != "BINARY")
    {
        throw std::runtime_error(std::format("Invalid Legacy VTK format '{}': '{}'", format_line, filepath));
    }
    const bool binary = (fmt_upper == "BINARY");

    std::string ds_kw, ds_type;
    {
        std::istringstream iss(dataset_line);
        iss >> ds_kw >> ds_type;
        ds_type = upper(ds_type);
    }
    if (upper(ds_kw) != "DATASET" || (ds_type != "UNSTRUCTURED_GRID" && ds_type != "POLYDATA"))
    {
        throw std::runtime_error(std::format(
            "Unsupported Legacy VTK dataset '{}' (supported: UNSTRUCTURED_GRID, POLYDATA): '{}'", ds_type, filepath));
    }

    CoordsVariant points{std::vector<double>{}};
    std::vector<int64_t> connectivity, offsets;
    std::vector<uint8_t> types;
    std::unordered_map<std::string, Field> point_data, raw_cell_data, field_data;

    std::string line;
    std::string pushback;
    auto fetch_line = [&]() -> bool {
        if (!pushback.empty())
        {
            line = std::move(pushback);
            pushback.clear();
            return true;
        }
        return next_line(in, line);
    };

    while (fetch_line())
    {
        std::istringstream iss(line);
        std::string kw;
        iss >> kw;
        const std::string KW = upper(kw);

        if (KW == "POINTS")
        {
            size_t npts = 0;
            std::string dtype;
            iss >> npts >> dtype;
            const std::string dt = lower(dtype);
            if (dt == "float" || dt == "float32")
            {
                points = CoordsVariant{read_values<float>(in, npts * 3, binary)};
            }
            else
            {
                std::vector<double> dpts;
                visit_vtk_scalar_type(dtype, [&]<typename T>(std::type_identity<T>) {
                    auto v = read_values<T>(in, npts * 3, binary);
                    dpts.assign(v.begin(), v.end());
                });
                points = CoordsVariant{std::move(dpts)};
            }
        }
        else if (KW == "CELLS")
        {
            size_t n = 0, sz = 0;
            iss >> n >> sz;
            read_cell_list(in, n, sz, binary, std::nullopt, connectivity, offsets, types);
        }
        else if (KW == "CELL_TYPES")
        {
            size_t n = 0;
            iss >> n;
            const auto t32 = read_values<int32_t>(in, n, binary);
            types.resize(n);
            for (size_t i = 0; i < n; ++i)
            {
                types[i] = static_cast<uint8_t>(t32[i]);
            }
        }
        else if (KW == "VERTICES")
        {
            size_t n = 0, sz = 0;
            iss >> n >> sz;
            read_cell_list(in, n, sz, binary, uint8_t(2), connectivity, offsets, types); // POLY_VERTEX
        }
        else if (KW == "LINES")
        {
            size_t n = 0, sz = 0;
            iss >> n >> sz;
            read_cell_list(in, n, sz, binary, uint8_t(4), connectivity, offsets, types); // POLY_LINE
        }
        else if (KW == "POLYGONS")
        {
            size_t n = 0, sz = 0;
            iss >> n >> sz;
            read_cell_list(in, n, sz, binary, uint8_t(7), connectivity, offsets, types); // POLYGON
        }
        else if (KW == "TRIANGLE_STRIPS")
        {
            size_t n = 0, sz = 0;
            iss >> n >> sz;
            read_cell_list(in, n, sz, binary, uint8_t(6), connectivity, offsets, types); // TRIANGLE_STRIP
        }
        else if (KW == "POINT_DATA")
        {
            size_t n = 0;
            iss >> n;
            read_data_attributes(in, n, binary, point_data, pushback);
        }
        else if (KW == "CELL_DATA")
        {
            size_t n = 0;
            iss >> n;
            read_data_attributes(in, n, binary, raw_cell_data, pushback);
        }
        else if (KW == "FIELD")
        {
            std::string fname;
            size_t narr = 0;
            iss >> fname >> narr;
            for (size_t a = 0; a < narr; ++a)
            {
                std::string ahdr;
                if (!next_line(in, ahdr))
                {
                    break;
                }
                std::istringstream aiss(ahdr);
                std::string aname, adtype;
                size_t acomp = 1, atuples = 0;
                aiss >> aname >> acomp >> atuples >> adtype;
                field_data[aname] = Field{aname, acomp, read_data_variant(in, adtype, atuples * acomp, binary)};
            }
        }
    }

    if (offsets.size() != types.size())
    {
        throw std::runtime_error(std::format("Legacy VTK cell count mismatch (offsets={}, types={}): '{}'",
                                             offsets.size(), types.size(), filepath));
    }

    DynamicMesh mesh;
    mesh.points = std::move(points);
    mesh.point_data = std::move(point_data);
    mesh.field_data = std::move(field_data);

    std::vector<std::vector<int64_t>> block_cell_ids;
    std::map<uint8_t, size_t> skipped_cells;

    auto block_for = [&](ElementType el) -> size_t {
        auto it = std::ranges::find(mesh.cell_blocks, el, &DynamicMesh::CellBlock::element_type);
        if (it != mesh.cell_blocks.end())
        {
            return static_cast<size_t>(std::distance(mesh.cell_blocks.begin(), it));
        }
        DynamicMesh::CellBlock blk;
        blk.name = el.get_friendly_name() + "_block";
        blk.element_type = el;
        blk.connectivity = std::vector<int64_t>{};
        mesh.cell_blocks.push_back(std::move(blk));
        block_cell_ids.emplace_back();
        return mesh.cell_blocks.size() - 1;
    };

    int64_t begin = 0;
    for (size_t i = 0; i < types.size(); ++i)
    {
        const int64_t end = offsets[i];
        const uint8_t raw_t = types[i];
        const int64_t cell_id = static_cast<int64_t>(i);
        if (raw_t == 0)
        {
            begin = end;
            continue;
        }
        const auto vtk_t = to_vtk_element_type(raw_t);
        if (!vtk_t)
        {
            if (!skip_unsupported)
            {
                throw std::runtime_error(std::format(
                    "Unsupported Legacy VTK cell type {} (cell {}). Pass skip_unsupported_cells=true to ignore.",
                    vtk_cell_type_name(raw_t), cell_id));
            }
            ++skipped_cells[raw_t];
            begin = end;
            continue;
        }

        if (end < begin || static_cast<size_t>(end) > connectivity.size())
        {
            throw std::runtime_error(
                std::format("Legacy VTK cell {} has out-of-range offsets [{}, {}) (conn size {}): '{}'", cell_id, begin,
                            end, connectivity.size(), filepath));
        }

        if (is_direct_vtk_type(*vtk_t))
        {
            const ElementType el = vtk_to_element(*vtk_t);
            const int64_t n = end - begin;
            if (n != static_cast<int64_t>(el.num_linear_nodes))
            {
                throw std::runtime_error(std::format("Legacy VTK cell {} ({}) has {} nodes, expected {}: '{}'", cell_id,
                                                     el.get_friendly_name(), n, el.num_linear_nodes, filepath));
            }
            const size_t b = block_for(el);
            const auto perm = get_vtk_permutation(*vtk_t);
            auto& dst = std::get<std::vector<int64_t>>(mesh.cell_blocks[b].connectivity);
            for (int64_t k = 0; k < n; ++k)
            {
                dst.push_back(
                    connectivity[static_cast<size_t>(begin + (perm.empty() ? k : perm[static_cast<size_t>(k)]))]);
            }
            block_cell_ids[b].push_back(cell_id);
        }
        else
        {
            const size_t n_in = static_cast<size_t>(end - begin);
            DecomposedCell decomp;
            if (*vtk_t == VTK_ElementType::POLYGON)
            {
                decomp = decompose_polygon(n_in, [&](size_t k) {
                    const int64_t raw_idx = connectivity[static_cast<size_t>(begin) + k];
                    return std::visit(
                        [raw_idx, &filepath](const auto& pts) {
                            if (raw_idx < 0 || static_cast<size_t>(raw_idx) * 3 + 2 >= pts.size())
                            {
                                throw std::runtime_error(
                                    std::format("Legacy VTK polygon node {} out of bounds: '{}'", raw_idx, filepath));
                            }
                            const size_t idx = static_cast<size_t>(raw_idx);
                            return std::array<double, 3>{double(pts[3 * idx]), double(pts[3 * idx + 1]),
                                                         double(pts[3 * idx + 2])};
                        },
                        mesh.points);
                });
            }
            else
            {
                decomp = decompose_vtk_cell(*vtk_t, n_in);
            }
            const size_t b = block_for(decomp.element);
            auto& dst = std::get<std::vector<int64_t>>(mesh.cell_blocks[b].connectivity);
            for (const auto& child : decomp.children)
            {
                for (int64_t local : child)
                {
                    dst.push_back(connectivity[static_cast<size_t>(begin + local)]);
                }
                block_cell_ids[b].push_back(cell_id);
            }
        }
        begin = end;
    }

    for (const auto& [t, cnt] : skipped_cells)
    {
        io_log.warning("{}: skipped {} cell(s) of unsupported type {}.", filepath, cnt, vtk_cell_type_name(t));
    }

    // Slice cell_data into blocks
    for (const auto& [name, field] : raw_cell_data)
    {
        const size_t k = field.num_components;
        for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
        {
            const auto& ids = block_cell_ids[b];
            DataVariant slice = std::visit(
                [&ids, k, &name, &filepath](const auto& vec) -> DataVariant {
                    using T = typename std::decay_t<decltype(vec)>::value_type;
                    std::vector<T> out;
                    out.reserve(ids.size() * k);
                    for (int64_t cid : ids)
                    {
                        const size_t base = static_cast<size_t>(cid) * k;
                        if (cid < 0 || base + k > vec.size())
                        {
                            throw std::runtime_error(
                                std::format("Legacy VTK cell_data '{}' is shorter than cell count (cell {}): '{}'",
                                            name, cid, filepath));
                        }
                        for (size_t c = 0; c < k; ++c)
                        {
                            out.push_back(vec[base + c]);
                        }
                    }
                    return DataVariant{std::move(out)};
                },
                field.data);
            mesh.cell_blocks[b].cell_data[name] = Field{name, k, std::move(slice)};
        }
    }

    if (merge_complex)
    {
        mesh.merge_complex();
    }
    return mesh;
}

void write_vtk(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args)
{
    bool binary = true;
    if (auto it = args.find("binary"); it != args.end())
    {
        binary = std::get<bool>(it->second);
    }
    if (auto it = args.find("format"); it != args.end())
    {
        const auto& fmt = std::get<std::string>(it->second);
        if (fmt == "ascii")
        {
            binary = false;
        }
        else if (fmt == "binary")
        {
            binary = true;
        }
        else
        {
            throw std::invalid_argument("Invalid Legacy VTK format '" + fmt + "': expected 'binary' or 'ascii'");
        }
    }

    std::ofstream out(filepath, std::ios::binary);
    if (!out)
    {
        throw std::runtime_error(std::format("Cannot create Legacy VTK file: '{}'", filepath));
    }
    out.imbue(std::locale::classic());

    out << "# vtk DataFile Version 4.2\n";
    out << "Generated by mesh_io\n";
    out << (binary ? "BINARY\n" : "ASCII\n");
    out << "DATASET UNSTRUCTURED_GRID\n";

    // POINTS
    const size_t npts = std::visit([](const auto& v) { return v.size() / 3; }, mesh.points);
    std::visit(
        [&](const auto& pts) {
            using T = typename std::decay_t<decltype(pts)>::value_type;
            out << "POINTS " << npts << " " << legacy_vtk_type_str<T>() << "\n";
            write_values(out, pts, 3, binary);
        },
        mesh.points);

    // CELLS + CELL_TYPES
    std::vector<int32_t> cell_stream;
    std::vector<int32_t> cell_types;
    for (const auto& blk : mesh.cell_blocks)
    {
        const VTK_ElementType vt = element_to_vtk(blk.element_type, false);
        const auto perm = get_vtk_permutation(vt);
        const size_t npe = blk.element_type.num_linear_nodes;
        std::visit(
            [&](const auto& conn) {
                const size_t ncells = conn.size() / npe;
                for (size_t c = 0; c < ncells; ++c)
                {
                    cell_stream.push_back(static_cast<int32_t>(npe));
                    for (size_t k = 0; k < npe; ++k)
                    {
                        const size_t src = perm.empty() ? k : static_cast<size_t>(perm[k]);
                        cell_stream.push_back(static_cast<int32_t>(conn[c * npe + src]));
                    }
                    cell_types.push_back(static_cast<int32_t>(std::to_underlying(vt)));
                }
            },
            blk.connectivity);
    }

    out << "CELLS " << cell_types.size() << " " << cell_stream.size() << "\n";
    if (binary)
    {
        write_values(out, cell_stream, 1, true);
    }
    else
    {
        size_t pos = 0;
        for (size_t c = 0; c < cell_types.size(); ++c)
        {
            const int32_t k = cell_stream[pos++];
            out << k;
            for (int32_t j = 0; j < k; ++j)
            {
                out << " " << cell_stream[pos++];
            }
            out << "\n";
        }
    }

    out << "CELL_TYPES " << cell_types.size() << "\n";
    write_values(out, cell_types, 1, binary);

    // POINT_DATA
    if (!mesh.point_data.empty())
    {
        out << "POINT_DATA " << npts << "\n";
        std::vector<std::string> keys;
        for (const auto& [k, _] : mesh.point_data)
        {
            keys.push_back(k);
        }
        std::sort(keys.begin(), keys.end());
        for (const auto& k : keys)
        {
            write_legacy_field(out, k, mesh.point_data.at(k), npts, binary);
        }
    }

    // CELL_DATA (fields present in all blocks)
    if (!mesh.cell_blocks.empty())
    {
        std::vector<std::string> keys;
        for (const auto& [k, _] : mesh.cell_blocks.front().cell_data)
        {
            if (std::ranges::all_of(mesh.cell_blocks, [&k](const auto& b) { return b.cell_data.contains(k); }))
            {
                keys.push_back(k);
            }
        }
        std::sort(keys.begin(), keys.end());

        if (!keys.empty())
        {
            out << "CELL_DATA " << cell_types.size() << "\n";
            for (const auto& k : keys)
            {
                const size_t ncomp = mesh.cell_blocks.front().cell_data.at(k).num_components;
                DataVariant merged = std::visit(
                    [&](const auto& first) -> DataVariant {
                        using T = typename std::decay_t<decltype(first)>::value_type;
                        std::vector<T> flat;
                        for (const auto& blk : mesh.cell_blocks)
                        {
                            const auto& v = std::get<std::vector<T>>(blk.cell_data.at(k).data);
                            flat.insert(flat.end(), v.begin(), v.end());
                        }
                        return DataVariant{std::move(flat)};
                    },
                    mesh.cell_blocks.front().cell_data.at(k).data);
                write_legacy_field(out, k, Field{k, ncomp, std::move(merged)}, cell_types.size(), binary);
            }
        }
    }

    if (!out)
    {
        throw std::runtime_error(std::format("Failed while writing Legacy VTK file: '{}'", filepath));
    }
}

void register_format()
{
    FormatRegistry::readers()["vtk"] = read_vtk;
    FormatRegistry::writers()["vtk"] = write_vtk;
}

} // namespace mesh_tools::io::vtk_legacy
