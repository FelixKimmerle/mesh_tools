// STL (STereoLithography) format support: ASCII and binary.
//
// Reads triangles, deduplicating exact coincident vertices (preserving first-seen
// order, matching nschloe/meshio) and storing facet normals in cell_data["facet_normals"].
// Writes binary (default) or ASCII STL from triangle (and quad -> 2 triangles) blocks.
#include <formats/io_stl.hpp>

#include <element_type.hpp>
#include <io_log.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <format>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace mesh_tools::io::stl
{

namespace
{

struct PointKey
{
    uint64_t x, y, z;
    bool operator==(const PointKey&) const = default;
};

struct PointKeyHash
{
    size_t operator()(const PointKey& k) const noexcept
    {
        size_t h = std::hash<uint64_t>{}(k.x);
        h ^= std::hash<uint64_t>{}(k.y) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        h ^= std::hash<uint64_t>{}(k.z) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        return h;
    }
};

uint64_t canonical_bits(double v) noexcept
{
    if (v == 0.0)
    {
        v = 0.0; // unify -0.0 and +0.0
    }
    uint64_t bits = 0;
    std::memcpy(&bits, &v, sizeof(double));
    return bits;
}

bool is_binary_stl(std::ifstream& in, size_t file_size)
{
    if (file_size < 84)
    {
        return false;
    }
    in.seekg(80, std::ios::beg);
    uint32_t num_tris = 0;
    in.read(reinterpret_cast<char*>(&num_tris), 4);
    const uint64_t expected_size = 84ULL + 50ULL * static_cast<uint64_t>(num_tris);
    in.seekg(0, std::ios::beg);
    if (expected_size == file_size)
    {
        return true;
    }

    // Fallback: check if header starts with "solid" and file looks like ASCII text
    char head[6] = {};
    in.read(head, 5);
    in.seekg(0, std::ios::beg);
    std::string prefix(head, 5);
    std::transform(prefix.begin(), prefix.end(), prefix.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return prefix != "solid";
}

struct TriangleSoup
{
    std::vector<double> points;
    std::vector<int64_t> conn;
    std::vector<double> normals;
    std::unordered_map<PointKey, int64_t, PointKeyHash> dedup;

    int64_t add_point(double x, double y, double z)
    {
        const PointKey key{canonical_bits(x), canonical_bits(y), canonical_bits(z)};
        auto [it, inserted] = dedup.try_emplace(key, static_cast<int64_t>(points.size() / 3));
        if (inserted)
        {
            points.push_back(x);
            points.push_back(y);
            points.push_back(z);
        }
        return it->second;
    }
};

DynamicMesh read_binary_stl(std::ifstream& in, size_t file_size, const std::string& path)
{
    in.seekg(80, std::ios::beg);
    uint32_t num_tris = 0;
    if (!in.read(reinterpret_cast<char*>(&num_tris), 4))
    {
        throw std::runtime_error(std::format("Truncated binary STL header: '{}'", path));
    }
    if (file_size < 84 || (file_size - 84) / 50 < static_cast<size_t>(num_tris))
    {
        throw std::runtime_error(std::format("Truncated binary STL '{}': declares {} triangles but file is {} bytes",
                                             path, num_tris, file_size));
    }

    TriangleSoup soup;
    soup.conn.reserve(static_cast<size_t>(num_tris) * 3);
    soup.normals.reserve(static_cast<size_t>(num_tris) * 3);

    for (uint32_t i = 0; i < num_tris; ++i)
    {
        float vals[12];
        uint16_t attr = 0;
        if (!in.read(reinterpret_cast<char*>(vals), sizeof(vals)) || !in.read(reinterpret_cast<char*>(&attr), 2))
        {
            throw std::runtime_error(std::format("Unexpected EOF in binary STL '{}'", path));
        }
        soup.normals.push_back(vals[0]);
        soup.normals.push_back(vals[1]);
        soup.normals.push_back(vals[2]);
        for (int v = 0; v < 3; ++v)
        {
            soup.conn.push_back(soup.add_point(vals[3 + 3 * v], vals[4 + 3 * v], vals[5 + 3 * v]));
        }
    }

    DynamicMesh mesh;
    mesh.points = CoordsVariant{std::move(soup.points)};
    if (num_tris > 0)
    {
        DynamicMesh::CellBlock blk;
        blk.name = "Triangle_block";
        blk.element_type = elements::Triangle;
        blk.connectivity = IndexVariant{std::move(soup.conn)};
        blk.cell_data["facet_normals"] = Field{"facet_normals", 3, DataVariant{std::move(soup.normals)}};
        mesh.cell_blocks.push_back(std::move(blk));
    }
    return mesh;
}

DynamicMesh read_ascii_stl(std::ifstream& in, const std::string& path)
{
    TriangleSoup soup;
    std::string line;
    double cur_n[3] = {0.0, 0.0, 0.0};
    int verts_in_facet = 0;
    int64_t tri_ids[3] = {};

    while (std::getline(in, line))
    {
        std::istringstream iss(line);
        std::string tok;
        if (!(iss >> tok))
        {
            continue;
        }
        std::transform(tok.begin(), tok.end(), tok.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (tok == "facet")
        {
            std::string normal_kw;
            iss >> normal_kw >> cur_n[0] >> cur_n[1] >> cur_n[2];
            verts_in_facet = 0;
        }
        else if (tok == "vertex")
        {
            double x = 0.0, y = 0.0, z = 0.0;
            if (!(iss >> x >> y >> z))
            {
                throw std::runtime_error(std::format("Malformed vertex in ASCII STL '{}'", path));
            }
            if (verts_in_facet < 3)
            {
                tri_ids[verts_in_facet++] = soup.add_point(x, y, z);
            }
        }
        else if (tok == "endfacet")
        {
            if (verts_in_facet == 3)
            {
                soup.conn.push_back(tri_ids[0]);
                soup.conn.push_back(tri_ids[1]);
                soup.conn.push_back(tri_ids[2]);
                soup.normals.push_back(cur_n[0]);
                soup.normals.push_back(cur_n[1]);
                soup.normals.push_back(cur_n[2]);
            }
            verts_in_facet = 0;
        }
    }

    DynamicMesh mesh;
    mesh.points = CoordsVariant{std::move(soup.points)};
    if (!soup.conn.empty())
    {
        DynamicMesh::CellBlock blk;
        blk.name = "Triangle_block";
        blk.element_type = elements::Triangle;
        blk.connectivity = IndexVariant{std::move(soup.conn)};
        blk.cell_data["facet_normals"] = Field{"facet_normals", 3, DataVariant{std::move(soup.normals)}};
        mesh.cell_blocks.push_back(std::move(blk));
    }
    return mesh;
}

std::array<double, 3> compute_normal(const double* a, const double* b, const double* c)
{
    const double u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const double v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    double n[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
    const double len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (len > 0.0)
    {
        return {n[0] / len, n[1] / len, n[2] / len};
    }
    return {0.0, 0.0, 0.0};
}

} // namespace

DynamicMesh read_stl(const std::string& filepath, const IOArgs& /*args*/)
{
    std::ifstream in(filepath, std::ios::binary);
    if (!in)
    {
        throw std::runtime_error(std::format("Cannot open STL file: '{}'", filepath));
    }
    in.seekg(0, std::ios::end);
    const std::streamoff end_pos = in.tellg();
    if (end_pos < 0)
    {
        throw std::runtime_error(std::format("Cannot determine size of STL file: '{}'", filepath));
    }
    const size_t file_size = static_cast<size_t>(end_pos);
    in.seekg(0, std::ios::beg);

    if (is_binary_stl(in, file_size))
    {
        return read_binary_stl(in, file_size, filepath);
    }
    return read_ascii_stl(in, filepath);
}

void write_stl(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args)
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
            throw std::invalid_argument("Invalid STL format '" + fmt + "': expected 'binary' or 'ascii'");
        }
    }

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

    // Collect all triangles (and triangulate quads cleanly). STL holds surfaces only: other
    // cells (lines, volume cells, higher order) are skipped with a warning, and a mesh without
    // any triangle or quad is an error rather than an empty file.
    std::vector<std::array<int64_t, 3>> tris;
    std::string skipped;
    for (const auto& blk : mesh.cell_blocks)
    {
        if (blk.element_type != elements::Triangle && blk.element_type != elements::Quad)
        {
            skipped += std::format("{}{} cells", skipped.empty() ? "" : ", ", blk.element_type.get_friendly_name());
            continue;
        }
        if (blk.element_type == elements::Triangle)
        {
            std::visit(
                [&](const auto& conn) {
                    const size_t n = conn.size() / 3;
                    for (size_t i = 0; i < n; ++i)
                    {
                        tris.push_back({static_cast<int64_t>(conn[3 * i]), static_cast<int64_t>(conn[3 * i + 1]),
                                        static_cast<int64_t>(conn[3 * i + 2])});
                    }
                },
                blk.connectivity);
        }
        else if (blk.element_type == elements::Quad)
        {
            const auto perm = to_vtk_order(elements::Quad);
            std::visit(
                [&](const auto& conn) {
                    const size_t n = conn.size() / 4;
                    for (size_t i = 0; i < n; ++i)
                    {
                        const int64_t a = static_cast<int64_t>(conn[4 * i + static_cast<size_t>(perm[0])]);
                        const int64_t b = static_cast<int64_t>(conn[4 * i + static_cast<size_t>(perm[1])]);
                        const int64_t c = static_cast<int64_t>(conn[4 * i + static_cast<size_t>(perm[2])]);
                        const int64_t d = static_cast<int64_t>(conn[4 * i + static_cast<size_t>(perm[3])]);
                        tris.push_back({a, b, c});
                        tris.push_back({a, c, d});
                    }
                },
                blk.connectivity);
        }
    }

    if (tris.empty() && !skipped.empty())
    {
        throw std::invalid_argument(std::format(
            "STL write '{}': STL stores surface triangles only, the mesh has none ({}). For a volume mesh "
            "write its boundary: mesh_proc.extract_surface(mesh) (or every face of every cell: "
            "mesh_proc.extract_cell_surfaces(mesh)).",
            filepath, skipped));
    }
    if (!skipped.empty())
    {
        io_log.warning("{}: STL stores surface triangles only, skipped {}.", filepath, skipped);
    }

    const size_t num_pts = pts.size() / 3;
    for (const auto& t : tris)
    {
        for (int k = 0; k < 3; ++k)
        {
            if (t[k] < 0 || static_cast<size_t>(t[k]) >= num_pts)
            {
                throw std::runtime_error(
                    std::format("STL write: triangle vertex index {} out of range [0, {})", t[k], num_pts));
            }
        }
    }

    std::ofstream out(filepath, std::ios::binary);
    if (!out)
    {
        throw std::runtime_error(std::format("Cannot create STL file: '{}'", filepath));
    }
    out.imbue(std::locale::classic());

    if (binary)
    {
        char header[80] = {};
        constexpr std::string_view tag = "Binary STL generated by mesh_io";
        std::memcpy(header, tag.data(), tag.size());
        out.write(header, 80);
        const uint32_t count = static_cast<uint32_t>(tris.size());
        out.write(reinterpret_cast<const char*>(&count), 4);
        const uint16_t attr = 0;
        for (const auto& t : tris)
        {
            const double* p0 = &pts[static_cast<size_t>(t[0]) * 3];
            const double* p1 = &pts[static_cast<size_t>(t[1]) * 3];
            const double* p2 = &pts[static_cast<size_t>(t[2]) * 3];
            const auto n = compute_normal(p0, p1, p2);
            const float rec[12] = {
                static_cast<float>(n[0]),  static_cast<float>(n[1]),  static_cast<float>(n[2]),
                static_cast<float>(p0[0]), static_cast<float>(p0[1]), static_cast<float>(p0[2]),
                static_cast<float>(p1[0]), static_cast<float>(p1[1]), static_cast<float>(p1[2]),
                static_cast<float>(p2[0]), static_cast<float>(p2[1]), static_cast<float>(p2[2]),
            };
            out.write(reinterpret_cast<const char*>(rec), sizeof(rec));
            out.write(reinterpret_cast<const char*>(&attr), 2);
        }
    }
    else
    {
        out << "solid mesh_io\n";
        out << std::setprecision(std::numeric_limits<double>::max_digits10);
        for (const auto& t : tris)
        {
            const double* p0 = &pts[static_cast<size_t>(t[0]) * 3];
            const double* p1 = &pts[static_cast<size_t>(t[1]) * 3];
            const double* p2 = &pts[static_cast<size_t>(t[2]) * 3];
            const auto n = compute_normal(p0, p1, p2);
            out << "  facet normal " << n[0] << " " << n[1] << " " << n[2] << "\n";
            out << "    outer loop\n";
            out << "      vertex " << p0[0] << " " << p0[1] << " " << p0[2] << "\n";
            out << "      vertex " << p1[0] << " " << p1[1] << " " << p1[2] << "\n";
            out << "      vertex " << p2[0] << " " << p2[1] << " " << p2[2] << "\n";
            out << "    endloop\n";
            out << "  endfacet\n";
        }
        out << "endsolid mesh_io\n";
    }
    if (!out)
    {
        throw std::runtime_error(std::format("Failed while writing STL file: '{}'", filepath));
    }
}

void register_format()
{
    FormatRegistry::readers()["stl"] = read_stl;
    FormatRegistry::writers()["stl"] = write_stl;
}

} // namespace mesh_tools::io::stl
