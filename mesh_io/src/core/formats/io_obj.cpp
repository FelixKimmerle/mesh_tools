// Wavefront OBJ format support.
//
// Reads vertices (`v`), points (`p`), polylines (`l`), and faces (`f`: triangles,
// quads, and arbitrary polygons triangulated via ear clipping; supports v, v/vt,
// v//vn, v/vt/vn and negative relative indices).
// Writes vertices (`v`), faces (`f` for triangles and quads in cyclic order),
// lines (`l`), and points (`p`).
#include <formats/io_obj.hpp>

#include <element_type.hpp>
#include <io_log.hpp>
#include <polygon.hpp>

#include <array>
#include <cstdint>
#include <format>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace mesh_tools::io::obj
{

namespace
{

int64_t parse_obj_vertex_index(const std::string& tok, int64_t num_points)
{
    const size_t slash = tok.find('/');
    const int64_t raw = std::stoll(slash == std::string::npos ? tok : tok.substr(0, slash));
    const int64_t idx = raw > 0 ? (raw - 1) : (num_points + raw);
    if (idx < 0 || idx >= num_points)
    {
        throw std::runtime_error(std::format("OBJ vertex index {} out of range (num_points={}).", raw, num_points));
    }
    return idx;
}

} // namespace

DynamicMesh read_obj(const std::string& filepath, const IOArgs& /*args*/)
{
    std::ifstream in(filepath);
    if (!in)
    {
        throw std::runtime_error(std::format("Cannot open OBJ file: '{}'", filepath));
    }

    std::vector<double> points;
    std::vector<int64_t> verts, lines, tris, quads;

    std::string line;
    while (std::getline(in, line))
    {
        if (const size_t hash = line.find('#'); hash != std::string::npos)
        {
            line.resize(hash);
        }
        if (line.empty())
        {
            continue;
        }
        std::istringstream iss(line);
        iss.imbue(std::locale::classic());
        std::string kind;
        if (!(iss >> kind))
        {
            continue;
        }

        if (kind == "v")
        {
            double x = 0.0, y = 0.0, z = 0.0;
            if (!(iss >> x >> y >> z))
            {
                throw std::runtime_error(std::format("Malformed 'v' line in OBJ '{}'", filepath));
            }
            points.push_back(x);
            points.push_back(y);
            points.push_back(z);
        }
        else if (kind == "p")
        {
            const int64_t npts = static_cast<int64_t>(points.size() / 3);
            std::string tok;
            while (iss >> tok)
            {
                verts.push_back(parse_obj_vertex_index(tok, npts));
            }
        }
        else if (kind == "l")
        {
            const int64_t npts = static_cast<int64_t>(points.size() / 3);
            std::vector<int64_t> seq;
            std::string tok;
            while (iss >> tok)
            {
                seq.push_back(parse_obj_vertex_index(tok, npts));
            }
            for (size_t i = 0; i + 1 < seq.size(); ++i)
            {
                lines.push_back(seq[i]);
                lines.push_back(seq[i + 1]);
            }
        }
        else if (kind == "f")
        {
            const int64_t npts = static_cast<int64_t>(points.size() / 3);
            std::vector<int64_t> face;
            std::string tok;
            while (iss >> tok)
            {
                face.push_back(parse_obj_vertex_index(tok, npts));
            }
            if (face.size() == 3)
            {
                tris.insert(tris.end(), face.begin(), face.end());
            }
            else if (face.size() == 4)
            {
                const auto perm = from_vtk_order(elements::Quad);
                for (int k : perm)
                {
                    quads.push_back(face[static_cast<size_t>(k)]);
                }
            }
            else if (face.size() > 4)
            {
                std::vector<std::array<double, 3>> loop(face.size());
                for (size_t k = 0; k < face.size(); ++k)
                {
                    const size_t idx = static_cast<size_t>(face[k]);
                    loop[k] = {points[3 * idx], points[3 * idx + 1], points[3 * idx + 2]};
                }
                for (const auto& t : triangulate_polygon(loop))
                {
                    tris.push_back(face[static_cast<size_t>(t[0])]);
                    tris.push_back(face[static_cast<size_t>(t[1])]);
                    tris.push_back(face[static_cast<size_t>(t[2])]);
                }
            }
        }
    }

    DynamicMesh mesh;
    mesh.points = CoordsVariant{std::move(points)};
    auto add_block = [&](ElementType el, std::vector<int64_t>& conn) {
        if (conn.empty())
        {
            return;
        }
        DynamicMesh::CellBlock blk;
        blk.name = el.get_friendly_name() + "_block";
        blk.element_type = el;
        blk.connectivity = IndexVariant{std::move(conn)};
        mesh.cell_blocks.push_back(std::move(blk));
    };
    add_block(elements::Point, verts);
    add_block(elements::Line, lines);
    add_block(elements::Triangle, tris);
    add_block(elements::Quad, quads);
    return mesh;
}

void write_obj(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& /*args*/)
{
    // OBJ holds points, lines and surface faces: other cells (volume cells, higher order) are
    // skipped with a warning; a mesh with nothing writable is an error, not an empty file
    std::string skipped;
    bool any = false;
    for (const auto& blk : mesh.cell_blocks)
    {
        const auto& t = blk.element_type;
        if (t == elements::Triangle || t == elements::Quad || t == elements::Line || t == elements::Point)
        {
            any = true;
        }
        else
        {
            skipped += std::format("{}{} cells", skipped.empty() ? "" : ", ", t.get_friendly_name());
        }
    }
    if (!any && !skipped.empty())
    {
        throw std::invalid_argument(std::format(
            "OBJ write '{}': OBJ stores points, lines and surface faces only, the mesh has none ({}). For a "
            "volume mesh write its boundary: mesh_proc.extract_surface(mesh).",
            filepath, skipped));
    }
    if (!skipped.empty())
    {
        io_log.warning("{}: OBJ stores points, lines and surface faces only, skipped {}.", filepath, skipped);
    }
    std::ofstream out(filepath);
    if (!out)
    {
        throw std::runtime_error(std::format("Cannot create OBJ file: '{}'", filepath));
    }

    out << "# Generated by mesh_io\n";
    out << std::setprecision(std::numeric_limits<double>::max_digits10);

    std::visit(
        [&](const auto& pts) {
            const size_t n = pts.size() / 3;
            for (size_t i = 0; i < n; ++i)
            {
                out << "v " << pts[3 * i] << " " << pts[3 * i + 1] << " " << pts[3 * i + 2] << "\n";
            }
        },
        mesh.points);

    for (const auto& blk : mesh.cell_blocks)
    {
        if (blk.element_type == elements::Triangle)
        {
            std::visit(
                [&](const auto& conn) {
                    const size_t n = conn.size() / 3;
                    for (size_t i = 0; i < n; ++i)
                    {
                        out << "f " << (conn[3 * i] + 1) << " " << (conn[3 * i + 1] + 1) << " " << (conn[3 * i + 2] + 1)
                            << "\n";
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
                        out << "f " << (conn[4 * i + perm[0]] + 1) << " " << (conn[4 * i + perm[1]] + 1) << " "
                            << (conn[4 * i + perm[2]] + 1) << " " << (conn[4 * i + perm[3]] + 1) << "\n";
                    }
                },
                blk.connectivity);
        }
        else if (blk.element_type == elements::Line)
        {
            std::visit(
                [&](const auto& conn) {
                    const size_t n = conn.size() / 2;
                    for (size_t i = 0; i < n; ++i)
                    {
                        out << "l " << (conn[2 * i] + 1) << " " << (conn[2 * i + 1] + 1) << "\n";
                    }
                },
                blk.connectivity);
        }
        else if (blk.element_type == elements::Point)
        {
            std::visit(
                [&](const auto& conn) {
                    for (const auto id : conn)
                    {
                        out << "p " << (id + 1) << "\n";
                    }
                },
                blk.connectivity);
        }
    }
    if (!out)
    {
        throw std::runtime_error(std::format("Failed while writing OBJ file: '{}'", filepath));
    }
}

void register_format()
{
    FormatRegistry::readers()["obj"] = read_obj;
    FormatRegistry::writers()["obj"] = write_obj;
}

} // namespace mesh_tools::io::obj
