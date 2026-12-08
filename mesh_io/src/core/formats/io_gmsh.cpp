// Gmsh MSH format support: versions 2.2 and 4.1, ASCII and binary.
//
// Features:
//   - Auto-detects MSH version (2.x / 4.1), ASCII vs binary, and endianness
//   - $PhysicalNames <-> Mesh::field_data[name] = int32[tag, dim] (meshio convention)
//   - $Entities (MSH 4.1) physical tag propagation -> gmsh:physical / gmsh:geometrical cell_data
//   - $Nodes (sparse / arbitrary 1-based tags mapped to dense 0-based indices)
//   - $Elements (all 8 linear element types; higher-order skipped with skip_unsupported_cells=true)
//   - $NodeData and $ElementData (ASCII & binary; complex fields via _real/_imag)
#include <formats/io_gmsh.hpp>

#include <element_type.hpp>
#include <io_log.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <format>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace mesh_tools::io::gmsh
{

namespace
{

// ---------------------------------------------------------------------------
// Gmsh element type table (linear + higher-order node counts for skipping)
// ---------------------------------------------------------------------------

std::optional<ElementType> gmsh_to_element(int gmsh_type)
{
    using namespace elements;
    switch (gmsh_type)
    {
    case 15:
        return Point;
    case 1:
        return Line;
    case 2:
        return Triangle;
    case 3:
        return Quad;
    case 4:
        return Tet;
    case 5:
        return Hex;
    case 6:
        return Wedge;
    case 7:
        return Pyramid;
    default:
        return std::nullopt;
    }
}

int element_to_gmsh(ElementType el)
{
    using namespace elements;
    if (el == Point)
    {
        return 15;
    }
    if (el == Line)
    {
        return 1;
    }
    if (el == Triangle)
    {
        return 2;
    }
    if (el == Quad)
    {
        return 3;
    }
    if (el == Tet)
    {
        return 4;
    }
    if (el == Hex)
    {
        return 5;
    }
    if (el == Wedge)
    {
        return 6;
    }
    if (el == Pyramid)
    {
        return 7;
    }
    throw std::runtime_error(std::format("Unsupported ElementType for Gmsh export: {}", el.get_friendly_name()));
}

// Node count for any standard Gmsh element type (needed when skipping unsupported blocks in binary MSH).
int gmsh_num_nodes(int gmsh_type)
{
    switch (gmsh_type)
    {
    case 1:
        return 2;
    case 2:
        return 3;
    case 3:
        return 4;
    case 4:
        return 4;
    case 5:
        return 8;
    case 6:
        return 6;
    case 7:
        return 5;
    case 8:
        return 3; // line3
    case 9:
        return 6; // tri6
    case 10:
        return 9; // quad9
    case 11:
        return 10; // tet10
    case 12:
        return 27; // hex27
    case 13:
        return 18; // wedge18
    case 14:
        return 14; // pyramid14
    case 15:
        return 1; // point
    case 16:
        return 8; // quad8
    case 17:
        return 20; // hex20
    case 18:
        return 15; // wedge15
    case 19:
        return 13; // pyramid13
    case 21:
        return 10; // tri10
    case 23:
        return 15; // tri15
    case 25:
        return 21; // tri21
    case 26:
        return 4; // line4
    case 27:
        return 5; // line5
    case 28:
        return 6; // line6
    case 29:
        return 20; // tet20
    case 30:
        return 35; // tet35
    case 31:
        return 56; // tet56
    case 36:
        return 16; // quad16
    case 37:
        return 25; // quad25
    case 38:
        return 36; // quad36
    default:
        return -1;
    }
}

// ---------------------------------------------------------------------------
// Stream & binary helpers
// ---------------------------------------------------------------------------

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

bool read_line(std::istream& in, std::string& out)
{
    if (!std::getline(in, out))
    {
        return false;
    }
    if (!out.empty() && out.back() == '\r')
    {
        out.pop_back();
    }
    return true;
}

bool next_nonempty_line(std::istream& in, std::string& out)
{
    while (read_line(in, out))
    {
        out = trim(out);
        if (!out.empty())
        {
            return true;
        }
    }
    return false;
}

void skip_to_end_section(std::istream& in, const std::string& section_name)
{
    const std::string end_marker = "$End" + section_name;
    std::string line;
    while (read_line(in, line))
    {
        if (trim(line) == end_marker)
        {
            return;
        }
    }
    throw std::runtime_error("Unexpected EOF while looking for '" + end_marker + "' in Gmsh file.");
}

template <typename T> T read_bin(std::istream& in, bool swap)
{
    unsigned char buf[sizeof(T)];
    if (!in.read(reinterpret_cast<char*>(buf), sizeof(T)))
    {
        throw std::runtime_error("Unexpected EOF while reading binary Gmsh data.");
    }
    if (swap && sizeof(T) > 1)
    {
        std::reverse(buf, buf + sizeof(T));
    }
    T v{};
    std::memcpy(&v, buf, sizeof(T));
    return v;
}

uint64_t read_bin_size(std::istream& in, size_t data_size, bool swap)
{
    if (data_size == 8)
    {
        return read_bin<uint64_t>(in, swap);
    }
    if (data_size == 4)
    {
        return read_bin<uint32_t>(in, swap);
    }
    throw std::runtime_error(std::format("Unsupported Gmsh data_size: {}", data_size));
}

template <typename T> void write_bin(std::ostream& out, T v)
{
    out.write(reinterpret_cast<const char*>(&v), sizeof(T));
}

std::string unquote(std::string_view sv)
{
    std::string s = trim(sv);
    if (s.size() >= 2 && s.front() == '"' && s.back() == '"')
    {
        return s.substr(1, s.size() - 2);
    }
    return s;
}

// ---------------------------------------------------------------------------
// Reader implementation
// ---------------------------------------------------------------------------

struct RawElementBlock
{
    ElementType el_type;
    int entity_dim = 0;
    int entity_tag = 0;
    int physical_tag = 0;
    bool has_physical = false;
    bool has_geometrical = false;
    std::vector<int64_t> elem_tags;
    std::vector<int64_t> conn;      // internal mesh_io prism order, 0-based node indices
    std::vector<int32_t> phys_tags; // per-cell (used in MSH 2.2)
    std::vector<int32_t> geom_tags; // per-cell (used in MSH 2.2)
};

struct RawDataSection
{
    std::string name;
    size_t num_components = 1;
    std::vector<int64_t> tags;
    std::vector<double> values; // flat: tags.size() * num_components
};

struct GmshReader
{
    std::string path;
    bool skip_unsupported = false;
    bool merge_complex = false;

    int major = 0;
    int minor = 0;
    bool binary = false;
    size_t data_size = 8;
    bool swap_bytes = false;

    // Sparse tag -> 0-based dense node index
    std::unordered_map<int64_t, int64_t> node_tag_to_idx;
    std::vector<double> points;

    // Entity (dim, tag) -> first physical tag (from $Entities in MSH 4.1)
    std::map<std::pair<int, int>, int32_t> entity_physical;

    std::unordered_map<std::string, Field> field_data;
    std::vector<RawElementBlock> blocks;
    std::vector<RawDataSection> node_data;
    std::vector<RawDataSection> elem_data;
    std::map<int, size_t> skipped_elements;

    DynamicMesh read()
    {
        std::ifstream in(path, std::ios::binary);
        if (!in)
        {
            throw std::runtime_error(std::format("Cannot open Gmsh file: '{}'", path));
        }

        bool saw_format = false;
        std::string line;
        while (next_nonempty_line(in, line))
        {
            if (line == "$MeshFormat")
            {
                read_mesh_format(in);
                saw_format = true;
            }
            else if (line == "$PhysicalNames")
            {
                read_physical_names(in);
            }
            else if (line == "$Entities")
            {
                read_entities_v4(in);
            }
            else if (line == "$Nodes")
            {
                if (major == 2)
                {
                    read_nodes_v2(in);
                }
                else if (major == 4 && minor == 1)
                {
                    read_nodes_v41(in);
                }
                else
                {
                    throw std::runtime_error(
                        std::format("Unsupported Gmsh MSH version {}.{} in '{}'.", major, minor, path));
                }
            }
            else if (line == "$Elements")
            {
                if (major == 2)
                {
                    read_elements_v2(in);
                }
                else if (major == 4 && minor == 1)
                {
                    read_elements_v41(in);
                }
                else
                {
                    throw std::runtime_error(
                        std::format("Unsupported Gmsh MSH version {}.{} in '{}'.", major, minor, path));
                }
            }
            else if (line == "$NodeData")
            {
                node_data.push_back(read_data_section(in, "NodeData"));
            }
            else if (line == "$ElementData")
            {
                elem_data.push_back(read_data_section(in, "ElementData"));
            }
            else if (!line.empty() && line.front() == '$')
            {
                skip_to_end_section(in, line.substr(1));
            }
        }

        if (!saw_format)
        {
            throw std::runtime_error(std::format("Invalid Gmsh file (missing $MeshFormat): '{}'", path));
        }

        for (const auto& [gt, count] : skipped_elements)
        {
            io_log.warning("{}: skipped {} element(s) of unsupported Gmsh type {}.", path, count, gt);
        }

        return assemble_mesh();
    }

  private:
    void read_mesh_format(std::istream& in)
    {
        std::string line;
        if (!next_nonempty_line(in, line))
        {
            throw std::runtime_error("Unexpected EOF in $MeshFormat.");
        }
        std::istringstream iss(line);
        std::string ver_str;
        int file_type = 0;
        size_t ds = 8;
        if (!(iss >> ver_str >> file_type >> ds))
        {
            throw std::runtime_error("Malformed $MeshFormat line: '" + line + "'");
        }

        const size_t dot = ver_str.find('.');
        major = std::stoi(ver_str.substr(0, dot));
        minor = dot != std::string::npos ? std::stoi(ver_str.substr(dot + 1)) : 0;
        binary = (file_type == 1);
        data_size = ds;

        if (binary)
        {
            int32_t one = read_bin<int32_t>(in, false);
            if (one != 1)
            {
                unsigned char b[4];
                std::memcpy(b, &one, 4);
                std::reverse(b, b + 4);
                std::memcpy(&one, b, 4);
                if (one != 1)
                {
                    throw std::runtime_error("Invalid binary endianness marker in Gmsh $MeshFormat.");
                }
                swap_bytes = true;
            }
        }
        skip_to_end_section(in, "MeshFormat");
    }

    void read_physical_names(std::istream& in)
    {
        std::string line;
        if (!next_nonempty_line(in, line))
        {
            throw std::runtime_error("Unexpected EOF in $PhysicalNames.");
        }
        const size_t n = std::stoull(line);
        for (size_t i = 0; i < n; ++i)
        {
            if (!read_line(in, line))
            {
                throw std::runtime_error("Unexpected EOF reading $PhysicalNames entries.");
            }
            std::istringstream iss(line);
            int32_t dim = 0, tag = 0;
            iss >> dim >> tag;
            std::string rest;
            std::getline(iss, rest);
            const std::string name = unquote(rest);
            // meshio convention: field_data[name] = [physical_tag, dim]
            field_data[name] = Field{name, 1, DataVariant{std::vector<int32_t>{tag, dim}}};
        }
        skip_to_end_section(in, "PhysicalNames");
    }

    void read_entities_v4(std::istream& in)
    {
        uint64_t counts[4] = {};
        if (binary)
        {
            for (int d = 0; d < 4; ++d)
            {
                counts[d] = read_bin_size(in, data_size, swap_bytes);
            }
            for (int d = 0; d < 4; ++d)
            {
                for (uint64_t i = 0; i < counts[d]; ++i)
                {
                    const int32_t tag = read_bin<int32_t>(in, swap_bytes);
                    const int coord_doubles = (d == 0) ? 3 : 6;
                    for (int k = 0; k < coord_doubles; ++k)
                    {
                        (void)read_bin<double>(in, swap_bytes);
                    }
                    const uint64_t nphys = read_bin_size(in, data_size, swap_bytes);
                    for (uint64_t p = 0; p < nphys; ++p)
                    {
                        const int32_t ptag = read_bin<int32_t>(in, swap_bytes);
                        if (p == 0)
                        {
                            entity_physical[{d, tag}] = ptag;
                        }
                    }
                    if (d > 0)
                    {
                        const uint64_t nbound = read_bin_size(in, data_size, swap_bytes);
                        for (uint64_t b = 0; b < nbound; ++b)
                        {
                            (void)read_bin<int32_t>(in, swap_bytes);
                        }
                    }
                }
            }
        }
        else
        {
            std::string line;
            if (!next_nonempty_line(in, line))
            {
                throw std::runtime_error("Unexpected EOF in $Entities.");
            }
            std::istringstream hdr(line);
            hdr >> counts[0] >> counts[1] >> counts[2] >> counts[3];
            for (int d = 0; d < 4; ++d)
            {
                for (uint64_t i = 0; i < counts[d]; ++i)
                {
                    int32_t tag = 0;
                    in >> tag;
                    const int coord_doubles = (d == 0) ? 3 : 6;
                    double dummy = 0.0;
                    for (int k = 0; k < coord_doubles; ++k)
                    {
                        in >> dummy;
                    }
                    uint64_t nphys = 0;
                    in >> nphys;
                    for (uint64_t p = 0; p < nphys; ++p)
                    {
                        int32_t ptag = 0;
                        in >> ptag;
                        if (p == 0)
                        {
                            entity_physical[{d, tag}] = ptag;
                        }
                    }
                    if (d > 0)
                    {
                        uint64_t nbound = 0;
                        in >> nbound;
                        int32_t btag = 0;
                        for (uint64_t b = 0; b < nbound; ++b)
                        {
                            in >> btag;
                        }
                    }
                }
            }
        }
        skip_to_end_section(in, "Entities");
    }

    void read_nodes_v2(std::istream& in)
    {
        std::string line;
        if (!next_nonempty_line(in, line))
        {
            throw std::runtime_error("Unexpected EOF in $Nodes.");
        }
        const size_t n = std::stoull(line);
        points.reserve(n * 3);
        node_tag_to_idx.reserve(n);

        if (binary)
        {
            for (size_t i = 0; i < n; ++i)
            {
                const int32_t tag = read_bin<int32_t>(in, swap_bytes);
                const double x = read_bin<double>(in, swap_bytes);
                const double y = read_bin<double>(in, swap_bytes);
                const double z = read_bin<double>(in, swap_bytes);
                node_tag_to_idx[tag] = static_cast<int64_t>(i);
                points.push_back(x);
                points.push_back(y);
                points.push_back(z);
            }
        }
        else
        {
            for (size_t i = 0; i < n; ++i)
            {
                int64_t tag = 0;
                double x = 0.0, y = 0.0, z = 0.0;
                if (!(in >> tag >> x >> y >> z))
                {
                    throw std::runtime_error("Malformed node line in MSH 2.2 $Nodes.");
                }
                node_tag_to_idx[tag] = static_cast<int64_t>(i);
                points.push_back(x);
                points.push_back(y);
                points.push_back(z);
            }
        }
        skip_to_end_section(in, "Nodes");
    }

    void read_nodes_v41(std::istream& in)
    {
        uint64_t num_blocks = 0, num_nodes = 0, min_tag = 0, max_tag = 0;
        if (binary)
        {
            num_blocks = read_bin_size(in, data_size, swap_bytes);
            num_nodes = read_bin_size(in, data_size, swap_bytes);
            min_tag = read_bin_size(in, data_size, swap_bytes);
            max_tag = read_bin_size(in, data_size, swap_bytes);
        }
        else
        {
            if (!(in >> num_blocks >> num_nodes >> min_tag >> max_tag))
            {
                throw std::runtime_error("Malformed MSH 4.1 $Nodes header.");
            }
        }
        (void)min_tag;
        (void)max_tag;

        points.reserve(static_cast<size_t>(num_nodes) * 3);
        node_tag_to_idx.reserve(static_cast<size_t>(num_nodes));

        int64_t next_idx = 0;
        for (uint64_t b = 0; b < num_blocks; ++b)
        {
            int32_t edim = 0, etag = 0, parametric = 0;
            uint64_t nb = 0;
            if (binary)
            {
                edim = read_bin<int32_t>(in, swap_bytes);
                etag = read_bin<int32_t>(in, swap_bytes);
                parametric = read_bin<int32_t>(in, swap_bytes);
                nb = read_bin_size(in, data_size, swap_bytes);
            }
            else
            {
                if (!(in >> edim >> etag >> parametric >> nb))
                {
                    throw std::runtime_error("Malformed MSH 4.1 $Nodes block header.");
                }
            }
            (void)etag;

            std::vector<int64_t> tags(static_cast<size_t>(nb));
            for (size_t i = 0; i < static_cast<size_t>(nb); ++i)
            {
                if (binary)
                {
                    tags[i] = static_cast<int64_t>(read_bin_size(in, data_size, swap_bytes));
                }
                else
                {
                    in >> tags[i];
                }
                node_tag_to_idx[tags[i]] = next_idx++;
            }
            const int extra_param = parametric ? edim : 0;
            for (size_t i = 0; i < static_cast<size_t>(nb); ++i)
            {
                double x = 0.0, y = 0.0, z = 0.0;
                if (binary)
                {
                    x = read_bin<double>(in, swap_bytes);
                    y = read_bin<double>(in, swap_bytes);
                    z = read_bin<double>(in, swap_bytes);
                    for (int p = 0; p < extra_param; ++p)
                    {
                        (void)read_bin<double>(in, swap_bytes);
                    }
                }
                else
                {
                    in >> x >> y >> z;
                    double dummy = 0.0;
                    for (int p = 0; p < extra_param; ++p)
                    {
                        in >> dummy;
                    }
                }
                points.push_back(x);
                points.push_back(y);
                points.push_back(z);
            }
        }
        skip_to_end_section(in, "Nodes");
    }

    int64_t map_node(int64_t tag) const
    {
        auto it = node_tag_to_idx.find(tag);
        if (it == node_tag_to_idx.end())
        {
            throw std::runtime_error(std::format("Gmsh element references unknown node tag {}.", tag));
        }
        return it->second;
    }

    void append_element_conn(std::vector<int64_t>& dst, ElementType el, const std::vector<int64_t>& raw_node_tags) const
    {
        const size_t npe = el.num_linear_nodes;
        if (needs_vtk_reorder(el))
        {
            const auto perm = from_vtk_order(el);
            for (size_t k = 0; k < npe; ++k)
            {
                dst.push_back(map_node(raw_node_tags[static_cast<size_t>(perm[k])]));
            }
        }
        else
        {
            for (size_t k = 0; k < npe; ++k)
            {
                dst.push_back(map_node(raw_node_tags[k]));
            }
        }
    }

    void read_elements_v2(std::istream& in)
    {
        std::string line;
        if (!next_nonempty_line(in, line))
        {
            throw std::runtime_error("Unexpected EOF in $Elements.");
        }
        const size_t total = std::stoull(line);

        // Group MSH 2.2 elements by element type (in first-seen order).
        std::unordered_map<int, size_t> type_to_block;
        auto block_for = [&](int gmsh_type, ElementType el) -> RawElementBlock& {
            auto [it, inserted] = type_to_block.try_emplace(gmsh_type, blocks.size());
            if (inserted)
            {
                RawElementBlock blk;
                blk.el_type = el;
                blk.entity_dim = el.dim;
                blocks.push_back(std::move(blk));
            }
            return blocks[it->second];
        };

        if (binary)
        {
            size_t read_count = 0;
            while (read_count < total)
            {
                const int32_t gmsh_type = read_bin<int32_t>(in, swap_bytes);
                const int32_t nb = read_bin<int32_t>(in, swap_bytes);
                const int32_t ntags = read_bin<int32_t>(in, swap_bytes);
                if (nb <= 0 || ntags < 0)
                {
                    throw std::runtime_error(
                        std::format("Invalid Gmsh binary element block header (nb={}, ntags={}).", nb, ntags));
                }
                const int npe = gmsh_num_nodes(gmsh_type);
                if (npe <= 0)
                {
                    throw std::runtime_error(std::format("Unknown Gmsh element type {}.", gmsh_type));
                }

                const auto el_opt = gmsh_to_element(gmsh_type);
                if (!el_opt)
                {
                    if (!skip_unsupported)
                    {
                        throw std::runtime_error(
                            std::format("Unsupported Gmsh element type {}. Pass skip_unsupported_cells=true to ignore.",
                                        gmsh_type));
                    }
                    skipped_elements[gmsh_type] += static_cast<size_t>(nb);
                    const std::streamoff skip_bytes =
                        static_cast<std::streamoff>(nb) * static_cast<std::streamoff>((1 + ntags + npe) * 4);
                    in.seekg(skip_bytes, std::ios::cur);
                    read_count += static_cast<size_t>(nb);
                    continue;
                }

                RawElementBlock& blk = block_for(gmsh_type, *el_opt);
                std::vector<int64_t> nodes(static_cast<size_t>(npe));
                for (int32_t i = 0; i < nb; ++i)
                {
                    const int32_t etag = read_bin<int32_t>(in, swap_bytes);
                    int32_t ptag = 0, gtag = 0;
                    for (int32_t t = 0; t < ntags; ++t)
                    {
                        const int32_t tv = read_bin<int32_t>(in, swap_bytes);
                        if (t == 0)
                        {
                            ptag = tv;
                        }
                        else if (t == 1)
                        {
                            gtag = tv;
                        }
                    }
                    for (int k = 0; k < npe; ++k)
                    {
                        nodes[static_cast<size_t>(k)] = read_bin<int32_t>(in, swap_bytes);
                    }
                    blk.elem_tags.push_back(etag);
                    append_element_conn(blk.conn, *el_opt, nodes);
                    if (ntags >= 1)
                    {
                        blk.has_physical = true;
                        blk.phys_tags.push_back(ptag);
                    }
                    if (ntags >= 2)
                    {
                        blk.has_geometrical = true;
                        blk.geom_tags.push_back(gtag);
                    }
                }
                read_count += static_cast<size_t>(nb);
            }
        }
        else
        {
            for (size_t i = 0; i < total; ++i)
            {
                int64_t etag = 0;
                int gmsh_type = 0, ntags = 0;
                if (!(in >> etag >> gmsh_type >> ntags))
                {
                    throw std::runtime_error("Malformed MSH 2.2 element line.");
                }
                int32_t ptag = 0, gtag = 0;
                for (int t = 0; t < ntags; ++t)
                {
                    int32_t tv = 0;
                    in >> tv;
                    if (t == 0)
                    {
                        ptag = tv;
                    }
                    else if (t == 1)
                    {
                        gtag = tv;
                    }
                }
                const int npe = gmsh_num_nodes(gmsh_type);
                if (npe <= 0)
                {
                    throw std::runtime_error(std::format("Unknown Gmsh element type {}.", gmsh_type));
                }
                std::vector<int64_t> nodes(static_cast<size_t>(npe));
                for (int k = 0; k < npe; ++k)
                {
                    in >> nodes[static_cast<size_t>(k)];
                }

                const auto el_opt = gmsh_to_element(gmsh_type);
                if (!el_opt)
                {
                    if (!skip_unsupported)
                    {
                        throw std::runtime_error(
                            std::format("Unsupported Gmsh element type {}. Pass skip_unsupported_cells=true to ignore.",
                                        gmsh_type));
                    }
                    ++skipped_elements[gmsh_type];
                    continue;
                }
                RawElementBlock& blk = block_for(gmsh_type, *el_opt);
                blk.elem_tags.push_back(etag);
                append_element_conn(blk.conn, *el_opt, nodes);
                if (ntags >= 1)
                {
                    blk.has_physical = true;
                    blk.phys_tags.push_back(ptag);
                }
                if (ntags >= 2)
                {
                    blk.has_geometrical = true;
                    blk.geom_tags.push_back(gtag);
                }
            }
        }
        skip_to_end_section(in, "Elements");
    }

    void read_elements_v41(std::istream& in)
    {
        uint64_t num_blocks = 0, num_elems = 0, min_tag = 0, max_tag = 0;
        if (binary)
        {
            num_blocks = read_bin_size(in, data_size, swap_bytes);
            num_elems = read_bin_size(in, data_size, swap_bytes);
            min_tag = read_bin_size(in, data_size, swap_bytes);
            max_tag = read_bin_size(in, data_size, swap_bytes);
        }
        else
        {
            if (!(in >> num_blocks >> num_elems >> min_tag >> max_tag))
            {
                throw std::runtime_error("Malformed MSH 4.1 $Elements header.");
            }
        }
        (void)num_elems;
        (void)min_tag;
        (void)max_tag;

        for (uint64_t b = 0; b < num_blocks; ++b)
        {
            int32_t edim = 0, etag = 0, gmsh_type = 0;
            uint64_t nb = 0;
            if (binary)
            {
                edim = read_bin<int32_t>(in, swap_bytes);
                etag = read_bin<int32_t>(in, swap_bytes);
                gmsh_type = read_bin<int32_t>(in, swap_bytes);
                nb = read_bin_size(in, data_size, swap_bytes);
            }
            else
            {
                if (!(in >> edim >> etag >> gmsh_type >> nb))
                {
                    throw std::runtime_error("Malformed MSH 4.1 $Elements block header.");
                }
            }

            const int npe = gmsh_num_nodes(gmsh_type);
            if (npe <= 0)
            {
                throw std::runtime_error(std::format("Unknown Gmsh element type {}.", gmsh_type));
            }

            const auto el_opt = gmsh_to_element(gmsh_type);
            if (!el_opt)
            {
                if (!skip_unsupported)
                {
                    throw std::runtime_error(std::format(
                        "Unsupported Gmsh element type {}. Pass skip_unsupported_cells=true to ignore.", gmsh_type));
                }
                skipped_elements[gmsh_type] += static_cast<size_t>(nb);
                if (binary)
                {
                    const std::streamoff skip_bytes =
                        static_cast<std::streamoff>(nb) * static_cast<std::streamoff>((1 + npe) * data_size);
                    in.seekg(skip_bytes, std::ios::cur);
                }
                else
                {
                    int64_t dummy = 0;
                    for (uint64_t i = 0; i < nb * static_cast<uint64_t>(1 + npe); ++i)
                    {
                        in >> dummy;
                    }
                }
                continue;
            }

            RawElementBlock blk;
            blk.el_type = *el_opt;
            blk.entity_dim = edim;
            blk.entity_tag = etag;
            blk.has_geometrical = true;
            if (auto it = entity_physical.find({edim, etag}); it != entity_physical.end())
            {
                blk.has_physical = true;
                blk.physical_tag = it->second;
            }

            blk.elem_tags.reserve(static_cast<size_t>(nb));
            blk.conn.reserve(static_cast<size_t>(nb) * static_cast<size_t>(npe));
            std::vector<int64_t> nodes(static_cast<size_t>(npe));
            for (uint64_t i = 0; i < nb; ++i)
            {
                int64_t elem_id = 0;
                if (binary)
                {
                    elem_id = static_cast<int64_t>(read_bin_size(in, data_size, swap_bytes));
                    for (int k = 0; k < npe; ++k)
                    {
                        nodes[static_cast<size_t>(k)] = static_cast<int64_t>(read_bin_size(in, data_size, swap_bytes));
                    }
                }
                else
                {
                    in >> elem_id;
                    for (int k = 0; k < npe; ++k)
                    {
                        in >> nodes[static_cast<size_t>(k)];
                    }
                }
                blk.elem_tags.push_back(elem_id);
                append_element_conn(blk.conn, *el_opt, nodes);
            }
            if (blk.has_physical)
            {
                blk.phys_tags.assign(static_cast<size_t>(nb), blk.physical_tag);
            }
            blk.geom_tags.assign(static_cast<size_t>(nb), etag);
            blocks.push_back(std::move(blk));
        }
        skip_to_end_section(in, "Elements");
    }

    RawDataSection read_data_section(std::istream& in, const std::string& section)
    {
        std::string line;
        if (!next_nonempty_line(in, line))
        {
            throw std::runtime_error("Unexpected EOF in $" + section);
        }
        const int nstr = std::stoi(line);
        if (nstr < 0)
        {
            throw std::runtime_error("Negative string tag count in $" + section);
        }
        std::vector<std::string> str_tags(static_cast<size_t>(nstr));
        for (int i = 0; i < nstr; ++i)
        {
            if (!read_line(in, line))
            {
                throw std::runtime_error("Unexpected EOF reading string tags in $" + section);
            }
            str_tags[static_cast<size_t>(i)] = unquote(line);
        }

        if (!next_nonempty_line(in, line))
        {
            throw std::runtime_error("Unexpected EOF reading real tag count in $" + section);
        }
        const int nreal = std::stoi(line);
        if (nreal < 0)
        {
            throw std::runtime_error("Negative real tag count in $" + section);
        }
        for (int i = 0; i < nreal; ++i)
        {
            if (!read_line(in, line))
            {
                throw std::runtime_error("Unexpected EOF reading real tags in $" + section);
            }
        }

        if (!next_nonempty_line(in, line))
        {
            throw std::runtime_error("Unexpected EOF reading integer tag count in $" + section);
        }
        const int nint = std::stoi(line);
        if (nint < 3)
        {
            throw std::runtime_error("Gmsh $" + section + " needs at least 3 integer tags.");
        }
        std::vector<int64_t> int_tags(static_cast<size_t>(nint));
        for (int i = 0; i < nint; ++i)
        {
            if (!next_nonempty_line(in, line))
            {
                throw std::runtime_error("Unexpected EOF reading integer tags in $" + section);
            }
            int_tags[static_cast<size_t>(i)] = std::stoll(line);
        }
        if (int_tags[1] < 0 || int_tags[2] < 0)
        {
            throw std::runtime_error("Negative component or item count in $" + section);
        }
        const size_t ncomp = static_cast<size_t>(int_tags[1]);
        const size_t nitems = static_cast<size_t>(int_tags[2]);

        RawDataSection sec;
        sec.name = str_tags.empty() ? "data" : str_tags[0];
        sec.num_components = ncomp;
        sec.tags.resize(nitems);
        sec.values.resize(nitems * ncomp);

        if (binary)
        {
            for (size_t i = 0; i < nitems; ++i)
            {
                sec.tags[i] = read_bin<int32_t>(in, swap_bytes);
                for (size_t c = 0; c < ncomp; ++c)
                {
                    sec.values[i * ncomp + c] = read_bin<double>(in, swap_bytes);
                }
            }
        }
        else
        {
            for (size_t i = 0; i < nitems; ++i)
            {
                in >> sec.tags[i];
                for (size_t c = 0; c < ncomp; ++c)
                {
                    in >> sec.values[i * ncomp + c];
                }
            }
        }
        skip_to_end_section(in, section);
        return sec;
    }

    DynamicMesh assemble_mesh()
    {
        DynamicMesh mesh;
        mesh.points = CoordsVariant{std::move(points)};
        mesh.field_data = std::move(field_data);

        const size_t npts = std::get<std::vector<double>>(mesh.points).size() / 3;

        // Build cell blocks + element tag lookup (elem_tag -> (block_idx, cell_idx_in_block))
        std::unordered_map<int64_t, std::pair<size_t, size_t>> elem_tag_loc;
        const bool any_phys = std::any_of(blocks.begin(), blocks.end(), [](const auto& b) { return b.has_physical; });
        const bool any_geom =
            std::any_of(blocks.begin(), blocks.end(), [](const auto& b) { return b.has_geometrical; });

        for (size_t b = 0; b < blocks.size(); ++b)
        {
            auto& rb = blocks[b];
            const size_t ncells = rb.elem_tags.size();
            DynamicMesh::CellBlock cb;
            cb.name = std::format("{}_block_{}", rb.el_type.get_friendly_name(), b + 1);
            cb.element_type = rb.el_type;
            cb.connectivity = IndexVariant{std::move(rb.conn)};

            if (any_phys)
            {
                std::vector<int32_t> pvals =
                    rb.has_physical ? std::move(rb.phys_tags) : std::vector<int32_t>(ncells, 0);
                cb.cell_data["gmsh:physical"] = Field{"gmsh:physical", 1, DataVariant{std::move(pvals)}};
            }
            if (any_geom)
            {
                std::vector<int32_t> gvals =
                    rb.has_geometrical ? std::move(rb.geom_tags) : std::vector<int32_t>(ncells, 0);
                cb.cell_data["gmsh:geometrical"] = Field{"gmsh:geometrical", 1, DataVariant{std::move(gvals)}};
            }

            for (size_t c = 0; c < ncells; ++c)
            {
                elem_tag_loc[rb.elem_tags[c]] = {b, c};
            }

            mesh.cell_blocks.push_back(std::move(cb));
        }

        // $NodeData -> point_data (mapped by node tag!)
        for (const auto& sec : node_data)
        {
            const size_t k = sec.num_components;
            std::vector<double> arr(npts * k, 0.0);
            for (size_t i = 0; i < sec.tags.size(); ++i)
            {
                auto it = node_tag_to_idx.find(sec.tags[i]);
                if (it == node_tag_to_idx.end())
                {
                    continue;
                }
                const size_t dst = static_cast<size_t>(it->second);
                for (size_t c = 0; c < k; ++c)
                {
                    arr[dst * k + c] = sec.values[i * k + c];
                }
            }
            mesh.point_data[sec.name] = Field{sec.name, k, DataVariant{std::move(arr)}};
        }

        // $ElementData -> per-block cell_data (mapped by element tag!)
        for (const auto& sec : elem_data)
        {
            const size_t k = sec.num_components;
            std::vector<std::vector<double>> per_block(mesh.cell_blocks.size());
            for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
            {
                const size_t ncells = std::get<std::vector<int64_t>>(mesh.cell_blocks[b].connectivity).size() /
                                      mesh.cell_blocks[b].element_type.num_linear_nodes;
                per_block[b].assign(ncells * k, 0.0);
            }
            for (size_t i = 0; i < sec.tags.size(); ++i)
            {
                auto it = elem_tag_loc.find(sec.tags[i]);
                if (it == elem_tag_loc.end())
                {
                    continue;
                }
                const auto [b, c_idx] = it->second;
                for (size_t c = 0; c < k; ++c)
                {
                    per_block[b][c_idx * k + c] = sec.values[i * k + c];
                }
            }
            for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
            {
                mesh.cell_blocks[b].cell_data[sec.name] = Field{sec.name, k, DataVariant{std::move(per_block[b])}};
            }
        }

        if (merge_complex)
        {
            mesh.merge_complex();
        }
        return mesh;
    }
};

// ---------------------------------------------------------------------------
// Writer implementation (MSH 4.1 and MSH 2.2, ASCII & binary)
// ---------------------------------------------------------------------------

void write_physical_names(std::ostream& out, const DynamicMesh& mesh)
{
    struct Entry
    {
        int32_t dim;
        int32_t tag;
        std::string name;
    };
    std::vector<Entry> entries;
    for (const auto& [name, field] : mesh.field_data)
    {
        std::visit(
            [&](const auto& vec) {
                using T = typename std::decay_t<decltype(vec)>::value_type;
                if constexpr (std::is_integral_v<T>)
                {
                    if (vec.size() == 2)
                    {
                        entries.push_back({static_cast<int32_t>(vec[1]), static_cast<int32_t>(vec[0]), name});
                    }
                }
            },
            field.data);
    }
    if (entries.empty())
    {
        return;
    }
    std::sort(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) {
        return std::tie(a.dim, a.tag, a.name) < std::tie(b.dim, b.tag, b.name);
    });
    out << "$PhysicalNames\n" << entries.size() << "\n";
    for (const auto& e : entries)
    {
        out << e.dim << " " << e.tag << " \"" << e.name << "\"\n";
    }
    out << "$EndPhysicalNames\n";
}

void write_data_section(std::ostream& out, const char* section, const std::string& name, size_t ncomp,
                        const std::vector<double>& values, bool binary)
{
    const size_t nitems = ncomp > 0 ? values.size() / ncomp : 0;
    out << "$" << section << "\n";
    out << "1\n\"" << name << "\"\n";
    out << "1\n0.0\n";
    out << "3\n0\n" << ncomp << "\n" << nitems << "\n";
    if (binary)
    {
        for (size_t i = 0; i < nitems; ++i)
        {
            write_bin<int32_t>(out, static_cast<int32_t>(i + 1));
            for (size_t c = 0; c < ncomp; ++c)
            {
                write_bin<double>(out, values[i * ncomp + c]);
            }
        }
        out << "\n";
    }
    else
    {
        out << std::setprecision(std::numeric_limits<double>::max_digits10);
        for (size_t i = 0; i < nitems; ++i)
        {
            out << (i + 1);
            for (size_t c = 0; c < ncomp; ++c)
            {
                out << " " << values[i * ncomp + c];
            }
            out << "\n";
        }
    }
    out << "$End" << section << "\n";
}

void write_field_as_gmsh_data(std::ostream& out, const char* section, const std::string& name, const Field& field,
                              bool binary)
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
        write_data_section(out, section, name + "_real", field.num_components, re, binary);
        write_data_section(out, section, name + "_imag", field.num_components, im, binary);
        return;
    }

    std::visit(
        [&](const auto& vec) {
            using T = typename std::decay_t<decltype(vec)>::value_type;
            if constexpr (!std::is_arithmetic_v<T>)
            {
                return;
            }
            else
            {
                std::vector<double> vals(vec.size());
                for (size_t i = 0; i < vec.size(); ++i)
                {
                    vals[i] = static_cast<double>(vec[i]);
                }
                write_data_section(out, section, name, field.num_components, vals, binary);
            }
        },
        field.data);
}

std::vector<int32_t> extract_int32_cell_field(const DynamicMesh::CellBlock& blk, const std::string& name, size_t ncells,
                                              int32_t fallback)
{
    auto it = blk.cell_data.find(name);
    if (it == blk.cell_data.end())
    {
        return std::vector<int32_t>(ncells, fallback);
    }
    std::vector<int32_t> out;
    std::visit(
        [&](const auto& vec) {
            using T = typename std::decay_t<decltype(vec)>::value_type;
            if constexpr (std::is_arithmetic_v<T>)
            {
                out.reserve(vec.size());
                for (const auto& v : vec)
                {
                    out.push_back(static_cast<int32_t>(v));
                }
            }
        },
        it->second.data);
    if (out.size() != ncells)
    {
        out.assign(ncells, fallback);
    }
    return out;
}

void write_gmsh_impl(const DynamicMesh& mesh, const std::string& filepath, bool binary, bool v22)
{
    std::ofstream out(filepath, std::ios::binary);
    if (!out)
    {
        throw std::runtime_error(std::format("Cannot create Gmsh file: '{}'", filepath));
    }

    // $MeshFormat
    out << "$MeshFormat\n";
    out << (v22 ? "2.2 " : "4.1 ") << (binary ? "1 " : "0 ") << "8\n";
    if (binary)
    {
        write_bin<int32_t>(out, 1);
        out << "\n";
    }
    out << "$EndMeshFormat\n";

    write_physical_names(out, mesh);

    // Points as double
    std::vector<double> pts;
    std::visit(
        [&](const auto& src) {
            pts.resize(src.size());
            for (size_t i = 0; i < src.size(); ++i)
            {
                pts[i] = static_cast<double>(src[i]);
            }
        },
        mesh.points);
    const size_t npts = pts.size() / 3;

    // Count cells per block + compute bounding box for $Entities
    std::vector<size_t> blk_counts(mesh.cell_blocks.size(), 0);
    size_t total_elems = 0;
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        const size_t npe = mesh.cell_blocks[b].element_type.num_linear_nodes;
        blk_counts[b] = std::visit([](const auto& v) { return v.size(); }, mesh.cell_blocks[b].connectivity) / npe;
        total_elems += blk_counts[b];
    }

    if (!v22)
    {
        // MSH 4.1 $Entities (one entity per cell block, carrying its gmsh:physical tag if constant/present)
        std::array<std::vector<size_t>, 4> dim_blocks;
        for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
        {
            dim_blocks[std::min<size_t>(mesh.cell_blocks[b].element_type.dim, 3)].push_back(b);
        }

        double bb[6] = {0, 0, 0, 0, 0, 0};
        if (npts > 0)
        {
            bb[0] = bb[3] = pts[0];
            bb[1] = bb[4] = pts[1];
            bb[2] = bb[5] = pts[2];
            for (size_t i = 1; i < npts; ++i)
            {
                for (int c = 0; c < 3; ++c)
                {
                    bb[c] = std::min(bb[c], pts[3 * i + c]);
                    bb[c + 3] = std::max(bb[c + 3], pts[3 * i + c]);
                }
            }
        }

        out << "$Entities\n";
        if (binary)
        {
            for (int d = 0; d < 4; ++d)
            {
                write_bin<uint64_t>(out, dim_blocks[d].size());
            }
            for (int d = 0; d < 4; ++d)
            {
                for (size_t b : dim_blocks[d])
                {
                    const int32_t etag = static_cast<int32_t>(b + 1);
                    write_bin<int32_t>(out, etag);
                    if (d == 0)
                    {
                        write_bin<double>(out, bb[0]);
                        write_bin<double>(out, bb[1]);
                        write_bin<double>(out, bb[2]);
                    }
                    else
                    {
                        for (double v : bb)
                        {
                            write_bin<double>(out, v);
                        }
                    }
                    const auto ptags = extract_int32_cell_field(mesh.cell_blocks[b], "gmsh:physical", blk_counts[b], 0);
                    const bool has_p = !ptags.empty() && ptags[0] != 0;
                    write_bin<uint64_t>(out, has_p ? 1 : 0);
                    if (has_p)
                    {
                        write_bin<int32_t>(out, ptags[0]);
                    }
                    if (d > 0)
                    {
                        write_bin<uint64_t>(out, 0); // bounding entities
                    }
                }
            }
            out << "\n";
        }
        else
        {
            out << dim_blocks[0].size() << " " << dim_blocks[1].size() << " " << dim_blocks[2].size() << " "
                << dim_blocks[3].size() << "\n";
            out << std::setprecision(std::numeric_limits<double>::max_digits10);
            for (int d = 0; d < 4; ++d)
            {
                for (size_t b : dim_blocks[d])
                {
                    const int32_t etag = static_cast<int32_t>(b + 1);
                    out << etag;
                    if (d == 0)
                    {
                        out << " " << bb[0] << " " << bb[1] << " " << bb[2];
                    }
                    else
                    {
                        for (double v : bb)
                        {
                            out << " " << v;
                        }
                    }
                    const auto ptags = extract_int32_cell_field(mesh.cell_blocks[b], "gmsh:physical", blk_counts[b], 0);
                    const bool has_p = !ptags.empty() && ptags[0] != 0;
                    if (has_p)
                    {
                        out << " 1 " << ptags[0];
                    }
                    else
                    {
                        out << " 0";
                    }
                    if (d > 0)
                    {
                        out << " 0";
                    }
                    out << "\n";
                }
            }
        }
        out << "$EndEntities\n";
    }

    // $Nodes
    out << "$Nodes\n";
    if (v22)
    {
        out << npts << "\n";
        if (binary)
        {
            for (size_t i = 0; i < npts; ++i)
            {
                write_bin<int32_t>(out, static_cast<int32_t>(i + 1));
                write_bin<double>(out, pts[3 * i + 0]);
                write_bin<double>(out, pts[3 * i + 1]);
                write_bin<double>(out, pts[3 * i + 2]);
            }
            out << "\n";
        }
        else
        {
            out << std::setprecision(std::numeric_limits<double>::max_digits10);
            for (size_t i = 0; i < npts; ++i)
            {
                out << (i + 1) << " " << pts[3 * i + 0] << " " << pts[3 * i + 1] << " " << pts[3 * i + 2] << "\n";
            }
        }
    }
    else
    {
        // MSH 4.1: single node block
        const uint64_t nblk = npts > 0 ? 1 : 0;
        const uint64_t min_t = npts > 0 ? 1 : 0;
        const uint64_t max_t = npts;
        if (binary)
        {
            write_bin<uint64_t>(out, nblk);
            write_bin<uint64_t>(out, npts);
            write_bin<uint64_t>(out, min_t);
            write_bin<uint64_t>(out, max_t);
            if (npts > 0)
            {
                write_bin<int32_t>(out, 3); // entityDim
                write_bin<int32_t>(out, 1); // entityTag
                write_bin<int32_t>(out, 0); // parametric
                write_bin<uint64_t>(out, npts);
                for (size_t i = 0; i < npts; ++i)
                {
                    write_bin<uint64_t>(out, i + 1);
                }
                for (size_t i = 0; i < npts; ++i)
                {
                    write_bin<double>(out, pts[3 * i + 0]);
                    write_bin<double>(out, pts[3 * i + 1]);
                    write_bin<double>(out, pts[3 * i + 2]);
                }
            }
            out << "\n";
        }
        else
        {
            out << nblk << " " << npts << " " << min_t << " " << max_t << "\n";
            if (npts > 0)
            {
                out << "3 1 0 " << npts << "\n";
                for (size_t i = 0; i < npts; ++i)
                {
                    out << (i + 1) << "\n";
                }
                out << std::setprecision(std::numeric_limits<double>::max_digits10);
                for (size_t i = 0; i < npts; ++i)
                {
                    out << pts[3 * i + 0] << " " << pts[3 * i + 1] << " " << pts[3 * i + 2] << "\n";
                }
            }
        }
    }
    out << "$EndNodes\n";

    // $Elements
    out << "$Elements\n";
    if (v22)
    {
        out << total_elems << "\n";
        int32_t elem_id = 1;
        for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
        {
            const auto& blk = mesh.cell_blocks[b];
            const size_t ncells = blk_counts[b];
            if (ncells == 0)
            {
                continue;
            }
            const int gmsh_type = element_to_gmsh(blk.element_type);
            const size_t npe = blk.element_type.num_linear_nodes;
            const bool reorder = needs_vtk_reorder(blk.element_type);
            const auto perm = to_vtk_order(blk.element_type);
            const auto ptags = extract_int32_cell_field(blk, "gmsh:physical", ncells, 0);
            const auto gtags = extract_int32_cell_field(blk, "gmsh:geometrical", ncells, static_cast<int32_t>(b + 1));

            std::visit(
                [&](const auto& conn) {
                    if (binary)
                    {
                        write_bin<int32_t>(out, gmsh_type);
                        write_bin<int32_t>(out, static_cast<int32_t>(ncells));
                        write_bin<int32_t>(out, 2); // physical + geometrical tags
                        for (size_t c = 0; c < ncells; ++c)
                        {
                            write_bin<int32_t>(out, elem_id++);
                            write_bin<int32_t>(out, ptags[c]);
                            write_bin<int32_t>(out, gtags[c]);
                            for (size_t k = 0; k < npe; ++k)
                            {
                                const size_t src_k = reorder ? static_cast<size_t>(perm[k]) : k;
                                write_bin<int32_t>(out, static_cast<int32_t>(conn[c * npe + src_k]) + 1);
                            }
                        }
                    }
                    else
                    {
                        for (size_t c = 0; c < ncells; ++c)
                        {
                            out << (elem_id++) << " " << gmsh_type << " 2 " << ptags[c] << " " << gtags[c];
                            for (size_t k = 0; k < npe; ++k)
                            {
                                const size_t src_k = reorder ? static_cast<size_t>(perm[k]) : k;
                                out << " " << (static_cast<int64_t>(conn[c * npe + src_k]) + 1);
                            }
                            out << "\n";
                        }
                    }
                },
                blk.connectivity);
        }
        if (binary)
        {
            out << "\n";
        }
    }
    else
    {
        // MSH 4.1: one element block per CellBlock
        size_t non_empty_blocks = 0;
        for (size_t n : blk_counts)
        {
            if (n > 0)
            {
                ++non_empty_blocks;
            }
        }
        const uint64_t min_t = total_elems > 0 ? 1 : 0;
        const uint64_t max_t = total_elems;

        if (binary)
        {
            write_bin<uint64_t>(out, non_empty_blocks);
            write_bin<uint64_t>(out, total_elems);
            write_bin<uint64_t>(out, min_t);
            write_bin<uint64_t>(out, max_t);
        }
        else
        {
            out << non_empty_blocks << " " << total_elems << " " << min_t << " " << max_t << "\n";
        }

        uint64_t elem_id = 1;
        for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
        {
            const auto& blk = mesh.cell_blocks[b];
            const size_t ncells = blk_counts[b];
            if (ncells == 0)
            {
                continue;
            }
            const int32_t edim = blk.element_type.dim;
            const int32_t etag = static_cast<int32_t>(b + 1);
            const int32_t gmsh_type = element_to_gmsh(blk.element_type);
            const size_t npe = blk.element_type.num_linear_nodes;
            const bool reorder = needs_vtk_reorder(blk.element_type);
            const auto perm = to_vtk_order(blk.element_type);

            std::visit(
                [&](const auto& conn) {
                    if (binary)
                    {
                        write_bin<int32_t>(out, edim);
                        write_bin<int32_t>(out, etag);
                        write_bin<int32_t>(out, gmsh_type);
                        write_bin<uint64_t>(out, ncells);
                        for (size_t c = 0; c < ncells; ++c)
                        {
                            write_bin<uint64_t>(out, elem_id++);
                            for (size_t k = 0; k < npe; ++k)
                            {
                                const size_t src_k = reorder ? static_cast<size_t>(perm[k]) : k;
                                write_bin<uint64_t>(out, static_cast<uint64_t>(conn[c * npe + src_k]) + 1);
                            }
                        }
                    }
                    else
                    {
                        out << edim << " " << etag << " " << gmsh_type << " " << ncells << "\n";
                        for (size_t c = 0; c < ncells; ++c)
                        {
                            out << (elem_id++);
                            for (size_t k = 0; k < npe; ++k)
                            {
                                const size_t src_k = reorder ? static_cast<size_t>(perm[k]) : k;
                                out << " " << (static_cast<int64_t>(conn[c * npe + src_k]) + 1);
                            }
                            out << "\n";
                        }
                    }
                },
                blk.connectivity);
        }
        if (binary)
        {
            out << "\n";
        }
    }
    out << "$EndElements\n";

    // $NodeData
    {
        std::vector<std::string> keys;
        for (const auto& [k, _] : mesh.point_data)
        {
            keys.push_back(k);
        }
        std::sort(keys.begin(), keys.end());
        for (const auto& k : keys)
        {
            write_field_as_gmsh_data(out, "NodeData", k, mesh.point_data.at(k), binary);
        }
    }

    // $ElementData (for fields present on all blocks, excluding gmsh:physical / gmsh:geometrical)
    if (!mesh.cell_blocks.empty())
    {
        std::vector<std::string> keys;
        for (const auto& [k, _] : mesh.cell_blocks.front().cell_data)
        {
            if (k == "gmsh:physical" || k == "gmsh:geometrical")
            {
                continue;
            }
            const bool all_have =
                std::ranges::all_of(mesh.cell_blocks, [&k](const auto& b) { return b.cell_data.contains(k); });
            if (all_have)
            {
                keys.push_back(k);
            }
        }
        std::sort(keys.begin(), keys.end());

        for (const auto& k : keys)
        {
            const size_t ncomp = mesh.cell_blocks.front().cell_data.at(k).num_components;
            const bool is_cplx = std::holds_alternative<std::vector<std::complex<double>>>(
                mesh.cell_blocks.front().cell_data.at(k).data);
            if (is_cplx)
            {
                std::vector<double> re, im;
                for (const auto& blk : mesh.cell_blocks)
                {
                    const auto& v = std::get<std::vector<std::complex<double>>>(blk.cell_data.at(k).data);
                    for (const auto& z : v)
                    {
                        re.push_back(z.real());
                        im.push_back(z.imag());
                    }
                }
                write_data_section(out, "ElementData", k + "_real", ncomp, re, binary);
                write_data_section(out, "ElementData", k + "_imag", ncomp, im, binary);
            }
            else
            {
                std::vector<double> merged;
                for (const auto& blk : mesh.cell_blocks)
                {
                    std::visit(
                        [&](const auto& v) {
                            using T = typename std::decay_t<decltype(v)>::value_type;
                            if constexpr (std::is_arithmetic_v<T>)
                            {
                                for (const auto& x : v)
                                {
                                    merged.push_back(static_cast<double>(x));
                                }
                            }
                        },
                        blk.cell_data.at(k).data);
                }
                write_data_section(out, "ElementData", k, ncomp, merged, binary);
            }
        }
    }

    if (!out)
    {
        throw std::runtime_error(std::format("Failed writing Gmsh file: '{}'", filepath));
    }
}

} // namespace

DynamicMesh read_gmsh(const std::string& filepath, const IOArgs& args)
{
    GmshReader reader;
    reader.path = filepath;
    if (auto it = args.find("skip_unsupported_cells"); it != args.end())
    {
        reader.skip_unsupported = std::get<bool>(it->second);
    }
    if (auto it = args.find("merge_complex"); it != args.end())
    {
        reader.merge_complex = std::get<bool>(it->second);
    }
    return reader.read();
}

void write_gmsh(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args)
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
            throw std::invalid_argument("Invalid Gmsh format '" + fmt + "': expected 'binary' or 'ascii'");
        }
    }

    bool v22 = false;
    if (auto it = args.find("file_format"); it != args.end())
    {
        std::string ff = std::get<std::string>(it->second);
        std::transform(ff.begin(), ff.end(), ff.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (ff == "gmsh22" || ff == "gmsh2")
        {
            v22 = true;
        }
    }
    if (auto it = args.find("version"); it != args.end())
    {
        const auto& ver = std::get<std::string>(it->second);
        if (ver == "2.2" || ver == "2")
        {
            v22 = true;
        }
        else if (ver == "4.1" || ver == "4")
        {
            v22 = false;
        }
        else
        {
            throw std::invalid_argument("Unsupported Gmsh write version '" + ver + "' (supported: '4.1', '2.2')");
        }
    }

    write_gmsh_impl(mesh, filepath, binary, v22);
}

void register_format()
{
    for (const char* ext : {"msh", "gmsh", "gmsh4", "gmsh41", "gmsh22", "gmsh2"})
    {
        FormatRegistry::readers()[ext] = read_gmsh;
        FormatRegistry::writers()[ext] = write_gmsh;
    }
}

} // namespace mesh_tools::io::gmsh
