#include "vtu.hpp"

#include <mesh.hpp>
#include <mesh_io.hpp>

#include <algorithm>
#include <map>
#include <variant>

namespace mesh_tools::bem
{

namespace
{

template <class Variant> std::vector<double> to_doubles(const Variant& v)
{
    return std::visit(
        [](const auto& vec) {
            std::vector<double> r;
            r.reserve(vec.size());
            for (const auto& x : vec)
            {
                if constexpr (is_complex_v<std::decay_t<decltype(x)>>)
                {
                    r.push_back(x.real());
                }
                else
                {
                    r.push_back(double(x));
                }
            }
            return r;
        },
        v);
}

} // namespace

Mesh from_mesh_io(const IoMesh& im, const MeshReadOptions& opt)
{
    Mesh m;
    const auto pts = to_doubles(im.points);
    for (size_t i = 0; i + 2 < pts.size(); i += 3)
    {
        m.nodes.push_back(vec3(pts[i], pts[i + 1], pts[i + 2]));
    }

    bool only_lines = true;
    bool any = false;
    for (const auto& b : im.cell_blocks)
    {
        const auto& et = b.element_type;
        if (et.dim == 0)
        {
            continue;
        }
        MESH_BEM_CHECK(et.dim <= 2, "volume cells in a BEM mesh: extract the surface first (mesh_proc::extract_surface)");
        MESH_BEM_CHECK(et.order == 1, "only linear cells are supported so far");
        any = true;
        if (et.dim == 2)
        {
            only_lines = false;
        }
    }
    MESH_BEM_CHECK(any, "mesh has no line / surface cells");
    bool planar = true;
    for (const auto& p : m.nodes)
    {
        planar = planar && std::abs(p[2]) < 1e-14;
    }
    m.dim = opt.dim ? opt.dim : ((only_lines && planar) ? 2 : 3);

    for (const auto& b : im.cell_blocks)
    {
        const auto& et = b.element_type;
        if (et.dim == 0)
        {
            continue;
        }
        const auto conn = to_doubles(b.connectivity);
        const int nn = et.num_linear_nodes;
        const size_t ncell = conn.size() / nn;
        CellType t;
        if (et.dim == 1)
        {
            t = CellType::Seg2;
        }
        else if (et.topology_bits == 0)
        {
            t = CellType::Tri3;
        }
        else
        {
            t = CellType::Quad4;
        }
        auto field = [&](const std::string& name) -> std::vector<double> {
            if (name.empty())
            {
                return {};
            }
            auto it = b.cell_data.find(name);
            if (it == b.cell_data.end())
            {
                return {};
            }
            return to_doubles(it->second.data);
        };
        auto dm = field(opt.dom_minus);
        auto dp = field(opt.dom_plus);
        if (dm.empty())
        {
            dm = field(opt.region);
        }
        for (size_t c = 0; c < ncell; ++c)
        {
            std::array<int, 4> v{-1, -1, -1, -1};
            for (int k = 0; k < nn; ++k)
            {
                v[k] = int(conn[c * nn + k]);
            }
            if (t == CellType::Quad4)
            {
                std::swap(v[2], v[3]); // mesh_io "prism" order 0-1-3-2 -> cyclic
            }
            const int a = dm.empty() ? opt.default_minus : int(dm[c]);
            const int d = dp.empty() ? opt.default_plus : int(dp[c]);
            m.add_cell(t, v, a, d);
        }
    }
    if (m.dim == 3)
    {
        MESH_BEM_CHECK(std::none_of(m.types.begin(), m.types.end(), [](CellType t) { return t == CellType::Seg2; }),
                    "3D boundary meshes must consist of triangles / quads only");
    }
    m.validate();
    return m;
}

IoMesh to_mesh_io(const Mesh& m, const Fields& fields)
{
    IoMesh im;
    std::vector<double> pts;
    pts.reserve(3 * m.num_nodes());
    for (const auto& p : m.nodes)
    {
        pts.insert(pts.end(), {p[0], p[1], p[2]});
    }
    im.points = std::move(pts);

    for (const auto& f : fields)
    {
        if (f.location == Field::Location::Node)
        {
            mesh_tools::Field mf;
            mf.name = f.name;
            mf.num_components = f.ncomp;
            if (f.is_complex)
            {
                mf.data = f.complex;
            }
            else
            {
                mf.data = f.real;
            }
            im.point_data[f.name] = std::move(mf);
        }
        else if (f.location == Field::Location::Global)
        {
            mesh_tools::Field mf;
            mf.name = f.name;
            mf.num_components = f.ncomp;
            if (f.is_complex)
            {
                mf.data = f.complex;
            }
            else
            {
                mf.data = f.real;
            }
            im.field_data[f.name] = std::move(mf);
        }
    }

    for (CellType t : {CellType::Seg2, CellType::Tri3, CellType::Quad4})
    {
        std::vector<int> ids;
        for (size_t c = 0; c < m.num_cells(); ++c)
        {
            if (m.types[c] == t)
            {
                ids.push_back(int(c));
            }
        }
        if (ids.empty())
        {
            continue;
        }
        IoMesh::CellBlock b;
        const int nn = num_vertices(t);
        b.element_type = t == CellType::Seg2   ? mesh_tools::ElementType(0, 1)
                         : t == CellType::Tri3 ? mesh_tools::ElementType(0, 2)
                                               : mesh_tools::ElementType(1, 2);
        b.name = t == CellType::Seg2 ? "line" : (t == CellType::Tri3 ? "triangle" : "quad");
        std::vector<int64_t> conn;
        std::vector<int32_t> dm, dp;
        for (int c : ids)
        {
            auto v = m.cells[c];
            if (t == CellType::Quad4)
            {
                std::swap(v[2], v[3]);
            }
            for (int k = 0; k < nn; ++k)
            {
                conn.push_back(v[k]);
            }
            dm.push_back(m.dom_minus[c]);
            dp.push_back(m.dom_plus[c]);
        }
        b.connectivity = std::move(conn);
        b.cell_data["dom_minus"] = mesh_tools::Field{"dom_minus", 1, std::move(dm)};
        b.cell_data["dom_plus"] = mesh_tools::Field{"dom_plus", 1, std::move(dp)};
        for (const auto& f : fields)
        {
            if (f.location == Field::Location::Cell)
            {
                mesh_tools::Field mf;
                mf.name = f.name;
                mf.num_components = f.ncomp;
                if (f.is_complex)
                {
                    std::vector<cplx> v;
                    for (int c : ids)
                    {
                        for (int k = 0; k < f.ncomp; ++k)
                        {
                            v.push_back(f.complex[size_t(c) * f.ncomp + k]);
                        }
                    }
                    mf.data = std::move(v);
                }
                else
                {
                    std::vector<double> v;
                    for (int c : ids)
                    {
                        for (int k = 0; k < f.ncomp; ++k)
                        {
                            v.push_back(f.real[size_t(c) * f.ncomp + k]);
                        }
                    }
                    mf.data = std::move(v);
                }
                b.cell_data[f.name] = std::move(mf);
            }
        }
        im.cell_blocks.push_back(std::move(b));
    }
    return im;
}

Mesh read_mesh(const std::string& path, const MeshReadOptions& opt)
{
    return from_mesh_io(mesh_tools::io::read(path), opt);
}

namespace
{
Field field_from(const mesh_tools::Field& mf, Field::Location location)
{
    Field f;
    f.name = mf.name;
    f.location = location;
    f.ncomp = int(mf.num_components);
    if (const auto* c = std::get_if<std::vector<std::complex<double>>>(&mf.data))
    {
        f.is_complex = true;
        f.complex = *c;
    }
    else
    {
        f.real = to_doubles(mf.data);
    }
    return f;
}
} // namespace

std::pair<Mesh, Fields> read_mesh_and_fields(const std::string& path, const MeshReadOptions& opt)
{
    return from_mesh_io_with_fields(mesh_tools::io::read(path), opt);
}

std::pair<Mesh, Fields> from_mesh_io_with_fields(IoMesh im, const MeshReadOptions& opt)
{
    im.merge_complex();
    Mesh m = from_mesh_io(im, opt);
    Fields fields;
    for (const auto& [name, mf] : im.point_data)
    {
        fields.push_back(field_from(mf, Field::Location::Node));
    }
    for (const auto& [name, mf] : im.field_data)
    {
        fields.push_back(field_from(mf, Field::Location::Global));
    }
    // cell data: blocks in file order, which is the cell order of from_mesh_io (only line /
    // surface blocks become cells)
    std::map<std::string, Field> cell_fields;
    for (const auto& b : im.cell_blocks)
    {
        if (b.element_type.dim == 0 || b.element_type.dim > 2)
        {
            continue;
        }
        for (const auto& [name, mf] : b.cell_data)
        {
            Field part = field_from(mf, Field::Location::Cell);
            auto it = cell_fields.find(name);
            if (it == cell_fields.end())
            {
                cell_fields.emplace(name, std::move(part));
            }
            else
            {
                it->second.real.insert(it->second.real.end(), part.real.begin(), part.real.end());
                it->second.complex.insert(it->second.complex.end(), part.complex.begin(), part.complex.end());
            }
        }
    }
    for (auto& [name, f] : cell_fields)
    {
        const size_t n = (f.is_complex ? f.complex.size() : f.real.size()) / std::max(1, f.ncomp);
        if (n == m.num_cells()) // fields missing in some blocks cannot be aligned: dropped
        {
            fields.push_back(std::move(f));
        }
    }
    return {std::move(m), std::move(fields)};
}

void write_mesh(const std::string& path, const Mesh& m, const Fields& fields, const MeshWriteOptions& opt)
{
    mesh_tools::io::IOArgs args;
    args["format"] = opt.format;
    args["compress"] = opt.compress;
    mesh_tools::io::write(to_mesh_io(m, fields), path, args);
}

} // namespace mesh_tools::bem
