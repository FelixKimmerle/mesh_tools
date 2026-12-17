#include "surface_mesh.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <variant>

namespace mesh_tools::proc
{

namespace
{

bool is_line(const ElementType& t)
{
    return t == elements::Line;
}
bool is_polygon(const ElementType& t)
{
    return t == elements::Triangle || t == elements::Quad;
}

Eigen::Vector3d pt(const Mesh64& m, int64_t i)
{
    return {m.points[3 * i], m.points[3 * i + 1], m.points[3 * i + 2]};
}

Eigen::Vector3d quad_dxdu(const Eigen::Vector3d* p, double v)
{
    return (1 - v) * (p[1] - p[0]) + v * (p[2] - p[3]);
}
Eigen::Vector3d quad_dxdv(const Eigen::Vector3d* p, double u)
{
    return (1 - u) * (p[3] - p[0]) + u * (p[2] - p[1]);
}

int32_t to_int(const DataVariant& data, size_t i)
{
    return std::visit(
        [&](const auto& v) -> int32_t {
            using T = typename std::decay_t<decltype(v)>::value_type;
            if constexpr (std::is_arithmetic_v<T>)
            {
                return static_cast<int32_t>(v.at(i));
            }
            else
            {
                throw std::runtime_error("domain fields must be real numbers");
            }
        },
        data);
}

DataVariant empty_like(const DataVariant& v)
{
    return std::visit([](const auto& x) -> DataVariant { return std::decay_t<decltype(x)>{}; }, v);
}

void append_tuple(DataVariant& dst, const DataVariant& src, size_t tuple, size_t nc)
{
    std::visit(
        [&](auto& d) {
            using V = std::decay_t<decltype(d)>;
            const V& s = std::get<V>(src);
            d.insert(d.end(), s.begin() + tuple * nc, s.begin() + (tuple + 1) * nc);
        },
        dst);
}

// One output cell: its loop (cyclic) and where its data comes from.
struct OutCell
{
    ElementType type;
    CellLoop loop;
    size_t source_mesh = 0;
    CellRef source;
    int32_t dom_minus = 0, dom_plus = 0;
};

bool has_domains(const Mesh64& m)
{
    for (const auto& b : m.cell_blocks)
    {
        if (b.connectivity.empty())
        {
            continue;
        }
        if (!b.cell_data.count(dom_minus_field) || !b.cell_data.count(dom_plus_field))
        {
            return false;
        }
    }
    return true;
}

// Cell data names (other than the domains) that every non-empty block of every source has,
// with one type and component count.
std::vector<std::pair<std::string, const Field*>> common_cell_data(std::span<const Mesh64* const> sources)
{
    std::vector<std::pair<std::string, const Field*>> out;
    const Field* first = nullptr;
    std::set<std::string> names;
    for (const Mesh64* m : sources)
    {
        for (const auto& b : m->cell_blocks)
        {
            for (const auto& [name, f] : b.cell_data)
            {
                names.insert(name);
            }
        }
    }
    for (const auto& name : names)
    {
        if (name == dom_minus_field || name == dom_plus_field)
        {
            continue;
        }
        bool ok = true;
        first = nullptr;
        for (const Mesh64* m : sources)
        {
            for (const auto& b : m->cell_blocks)
            {
                if (b.connectivity.empty())
                {
                    continue;
                }
                auto it = b.cell_data.find(name);
                if (it == b.cell_data.end())
                {
                    ok = false;
                    continue;
                }
                if (!first)
                {
                    first = &it->second;
                }
                else if (first->data.index() != it->second.data.index() ||
                         first->num_components != it->second.num_components)
                {
                    ok = false;
                }
            }
        }
        if (ok && first)
        {
            out.emplace_back(name, first);
        }
    }
    return out;
}

// Builds the result mesh: one block per type (line, triangle, quad), cells in the given order
// within each type, domains if `domains`, common cell data of the sources.
Mesh64 assemble(std::vector<double> points, const std::vector<OutCell>& cells, std::span<const Mesh64* const> sources,
                bool domains)
{
    Mesh64 out;
    out.points = std::move(points);
    const auto data = common_cell_data(sources);
    for (const ElementType type : {elements::Line, elements::Triangle, elements::Quad})
    {
        Mesh64::CellBlock block;
        block.element_type = type;
        block.name = type == elements::Line ? "line" : (type == elements::Triangle ? "triangle" : "quad");
        std::vector<int32_t> dm, dp;
        std::vector<Field> fields;
        for (const auto& [name, f] : data)
        {
            fields.push_back({name, f->num_components, empty_like(f->data)});
        }
        for (const OutCell& c : cells)
        {
            if (!(c.type == type))
            {
                continue;
            }
            // cyclic loop -> mesh_io order (quads: prism order 0 1 3 2)
            const auto& n = c.loop.nodes;
            if (type == elements::Quad)
            {
                block.connectivity.insert(block.connectivity.end(), {n[0], n[1], n[3], n[2]});
            }
            else
            {
                block.connectivity.insert(block.connectivity.end(), n.begin(), n.begin() + c.loop.num_nodes);
            }
            dm.push_back(c.dom_minus);
            dp.push_back(c.dom_plus);
            // cells without a source (surface_mesh_from_loops) carry no data: `sources` may be empty
            for (size_t k = 0; k < fields.size(); ++k)
            {
                const auto& src_block = sources[c.source_mesh]->cell_blocks[c.source.block];
                const Field& sf = src_block.cell_data.at(fields[k].name);
                append_tuple(fields[k].data, sf.data, c.source.cell, sf.num_components);
            }
        }
        if (block.connectivity.empty())
        {
            continue;
        }
        if (domains)
        {
            block.cell_data[dom_minus_field] = Field{dom_minus_field, 1, std::move(dm)};
            block.cell_data[dom_plus_field] = Field{dom_plus_field, 1, std::move(dp)};
        }
        for (auto& f : fields)
        {
            std::string name = f.name;
            block.cell_data[name] = std::move(f);
        }
        out.cell_blocks.push_back(std::move(block));
    }
    return out;
}

OutCell out_cell(const Mesh64& m, CellRef ref, const CellLoop& loop, size_t source_mesh, bool domains)
{
    OutCell c;
    c.type = m.cell_blocks[ref.block].element_type;
    c.loop = loop;
    c.source_mesh = source_mesh;
    c.source = ref;
    if (domains)
    {
        std::tie(c.dom_minus, c.dom_plus) = cell_domains(m, ref);
    }
    return c;
}

} // namespace

bool is_surface_mesh(const Mesh64& mesh)
{
    bool lines = false, polygons = false;
    for (const auto& b : mesh.cell_blocks)
    {
        if (b.connectivity.empty() || b.element_type.dim == 0)
        {
            continue;
        }
        if (is_line(b.element_type))
        {
            lines = true;
        }
        else if (is_polygon(b.element_type))
        {
            polygons = true;
        }
        else
        {
            return false;
        }
    }
    return lines != polygons;
}

int surface_dim(const Mesh64& mesh)
{
    if (!is_surface_mesh(mesh))
    {
        throw std::runtime_error("not a surface mesh: needs only line cells, or only triangle / quad cells");
    }
    for (const auto& b : mesh.cell_blocks)
    {
        if (!b.connectivity.empty() && is_line(b.element_type))
        {
            return 2;
        }
    }
    return 3;
}

CellLoop cell_loop(const Mesh64& mesh, CellRef cell)
{
    const auto& block = mesh.cell_blocks[cell.block];
    const auto nodes = cell_nodes(block, cell.cell);
    CellLoop l;
    l.num_nodes = static_cast<uint8_t>(nodes.size());
    if (block.element_type == elements::Quad)
    {
        l.nodes = {nodes[0], nodes[1], nodes[3], nodes[2]};
    }
    else if (is_line(block.element_type) || block.element_type == elements::Triangle)
    {
        std::copy(nodes.begin(), nodes.end(), l.nodes.begin());
    }
    else
    {
        throw std::runtime_error("cell_loop: only line, triangle and quad cells");
    }
    return l;
}

std::vector<std::pair<CellRef, CellLoop>> surface_cells(const Mesh64& mesh)
{
    std::vector<std::pair<CellRef, CellLoop>> out;
    for (uint32_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        const auto& block = mesh.cell_blocks[b];
        if (block.element_type.dim == 0)
        {
            continue;
        }
        for (uint64_t c = 0; c < num_cells(block); ++c)
        {
            out.emplace_back(CellRef{b, c}, cell_loop(mesh, {b, c}));
        }
    }
    return out;
}

double loop_measure(std::span<const Eigen::Vector3d> p)
{
    if (p.size() == 2)
    {
        return (p[1] - p[0]).norm();
    }
    if (p.size() == 3)
    {
        return 0.5 * (p[1] - p[0]).cross(p[2] - p[0]).norm();
    }
    const double g[3] = {0.1127016653792583, 0.5, 0.8872983346207417};
    const double w[3] = {5.0 / 18, 8.0 / 18, 5.0 / 18};
    double a = 0;
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            a += w[i] * w[j] * quad_dxdu(p.data(), g[j]).cross(quad_dxdv(p.data(), g[i])).norm();
        }
    }
    return a;
}

Eigen::Vector3d loop_normal(std::span<const Eigen::Vector3d> p)
{
    if (p.size() == 2)
    {
        const Eigen::Vector3d t = p[1] - p[0];
        return Eigen::Vector3d(t.y(), -t.x(), 0).normalized();
    }
    if (p.size() == 3)
    {
        return (p[1] - p[0]).cross(p[2] - p[0]).normalized();
    }
    return quad_dxdu(p.data(), 0.5).cross(quad_dxdv(p.data(), 0.5)).normalized();
}

double loop_diameter(std::span<const Eigen::Vector3d> p)
{
    double d = 0;
    for (size_t i = 0; i < p.size(); ++i)
    {
        for (size_t j = i + 1; j < p.size(); ++j)
        {
            d = std::max(d, (p[i] - p[j]).norm());
        }
    }
    return d;
}

namespace
{
// the points of a cell loop
std::span<const Eigen::Vector3d> loop_points(const Mesh64& mesh, CellRef cell, std::array<Eigen::Vector3d, 4>& buf)
{
    const CellLoop l = cell_loop(mesh, cell);
    for (int k = 0; k < l.num_nodes; ++k)
    {
        buf[k] = pt(mesh, l.nodes[k]);
    }
    return {buf.data(), l.num_nodes};
}
} // namespace

double cell_measure(const Mesh64& mesh, CellRef cell)
{
    std::array<Eigen::Vector3d, 4> buf;
    return loop_measure(loop_points(mesh, cell, buf));
}

Eigen::Vector3d cell_normal(const Mesh64& mesh, CellRef cell)
{
    std::array<Eigen::Vector3d, 4> buf;
    return loop_normal(loop_points(mesh, cell, buf));
}

double cell_diameter(const Mesh64& mesh, CellRef cell)
{
    std::array<Eigen::Vector3d, 4> buf;
    return loop_diameter(loop_points(mesh, cell, buf));
}

std::pair<int32_t, int32_t> cell_domains(const Mesh64& mesh, CellRef cell)
{
    const auto& block = mesh.cell_blocks[cell.block];
    auto dm = block.cell_data.find(dom_minus_field);
    auto dp = block.cell_data.find(dom_plus_field);
    if (dm == block.cell_data.end() || dp == block.cell_data.end())
    {
        throw std::runtime_error("the mesh has no dom_minus / dom_plus cell data");
    }
    return {to_int(dm->second.data, cell.cell), to_int(dp->second.data, cell.cell)};
}

double enclosed_volume(const Mesh64& mesh, int32_t domain)
{
    // divergence theorem with F = x / dim: V = 1/dim * sum over the boundary of x . n
    const int dim = surface_dim(mesh);
    double vol = 0;
    for (const auto& [ref, loop] : surface_cells(mesh))
    {
        const auto [dm, dp] = cell_domains(mesh, ref);
        const double sgn = dm == domain ? 1.0 : (dp == domain ? -1.0 : 0.0);
        if (sgn == 0)
        {
            continue;
        }
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        for (int64_t n : loop.loop())
        {
            center += pt(mesh, n);
        }
        center /= double(loop.num_nodes);
        vol += sgn * center.dot(cell_normal(mesh, ref)) * cell_measure(mesh, ref) / dim;
    }
    return vol;
}

double total_measure(const Mesh64& mesh)
{
    double s = 0;
    for (const auto& [ref, loop] : surface_cells(mesh))
    {
        s += cell_measure(mesh, ref);
    }
    return s;
}

Mesh64 surface_mesh_from_loops(std::span<const Eigen::Vector3d> points, std::span<const CellLoop> cells,
                               std::span<const int32_t> dom_minus, std::span<const int32_t> dom_plus)
{
    if (dom_minus.size() != cells.size() || dom_plus.size() != cells.size())
    {
        throw std::invalid_argument("surface_mesh_from_loops: one dom_minus / dom_plus per cell");
    }
    std::vector<double> xyz;
    xyz.reserve(3 * points.size());
    for (const auto& p : points)
    {
        xyz.insert(xyz.end(), {p.x(), p.y(), p.z()});
    }
    std::vector<OutCell> out;
    out.reserve(cells.size());
    for (size_t c = 0; c < cells.size(); ++c)
    {
        OutCell o;
        const int n = cells[c].num_nodes;
        if (n < 2 || n > 4)
        {
            throw std::invalid_argument("surface_mesh_from_loops: cells need 2, 3 or 4 nodes");
        }
        o.type = n == 2 ? elements::Line : (n == 3 ? elements::Triangle : elements::Quad);
        o.loop = cells[c];
        o.dom_minus = dom_minus[c];
        o.dom_plus = dom_plus[c];
        out.push_back(o);
    }
    return assemble(std::move(xyz), out, {}, true);
}

Mesh64 flip_orientation(const Mesh64& mesh)
{
    const bool domains = has_domains(mesh);
    std::vector<OutCell> cells;
    for (const auto& [ref, loop] : surface_cells(mesh))
    {
        CellLoop l = loop;
        auto& v = l.nodes;
        if (l.num_nodes == 2)
        {
            std::swap(v[0], v[1]);
        }
        else if (l.num_nodes == 3)
        {
            std::swap(v[1], v[2]);
        }
        else
        {
            std::swap(v[1], v[3]);
        }
        OutCell c = out_cell(mesh, ref, l, 0, domains);
        std::swap(c.dom_minus, c.dom_plus);
        cells.push_back(c);
    }
    const Mesh64* src[] = {&mesh};
    Mesh64 out = assemble(mesh.points, cells, src, domains);
    out.point_data = mesh.point_data;
    out.field_data = mesh.field_data;
    return out;
}

Mesh64 reoriented(const Mesh64& mesh, std::span<const bool> flip, std::span<const int32_t> dom_minus,
                  std::span<const int32_t> dom_plus)
{
    const auto cells_in = surface_cells(mesh);
    if (flip.size() != cells_in.size() || dom_minus.size() != cells_in.size() || dom_plus.size() != cells_in.size())
    {
        throw std::runtime_error("reoriented: one flag and two domains per cell expected");
    }
    std::vector<OutCell> cells;
    for (size_t k = 0; k < cells_in.size(); ++k)
    {
        const auto& [ref, loop] = cells_in[k];
        CellLoop l = loop;
        if (flip[k])
        {
            auto& v = l.nodes;
            if (l.num_nodes == 2)
            {
                std::swap(v[0], v[1]);
            }
            else if (l.num_nodes == 3)
            {
                std::swap(v[1], v[2]);
            }
            else
            {
                std::swap(v[1], v[3]);
            }
        }
        OutCell c = out_cell(mesh, ref, l, 0, false);
        c.dom_minus = dom_minus[k];
        c.dom_plus = dom_plus[k];
        cells.push_back(c);
    }
    const Mesh64* src[] = {&mesh};
    Mesh64 out = assemble(mesh.points, cells, src, true);
    out.point_data = mesh.point_data;
    out.field_data = mesh.field_data;
    return out;
}

Mesh64 merge(const Mesh64& a, const Mesh64& b)
{
    if (is_surface_mesh(a) && is_surface_mesh(b) && num_points(a) > 0 && num_points(b) > 0 &&
        surface_dim(a) != surface_dim(b))
    {
        throw std::runtime_error("merge: cannot merge curves and surfaces");
    }
    const bool domains = has_domains(a) && has_domains(b);
    const int64_t off = static_cast<int64_t>(num_points(a));
    std::vector<OutCell> cells;
    for (const auto& [ref, loop] : surface_cells(a))
    {
        cells.push_back(out_cell(a, ref, loop, 0, domains));
    }
    for (const auto& [ref, loop] : surface_cells(b))
    {
        CellLoop l = loop;
        for (int k = 0; k < l.num_nodes; ++k)
        {
            l.nodes[k] += off;
        }
        cells.push_back(out_cell(b, ref, l, 1, domains));
    }
    std::vector<double> points = a.points;
    points.insert(points.end(), b.points.begin(), b.points.end());
    const Mesh64* src[] = {&a, &b};
    Mesh64 out = assemble(std::move(points), cells, src, domains);
    for (const auto& [name, f] : a.point_data)
    {
        auto it = b.point_data.find(name);
        if (it != b.point_data.end() && it->second.data.index() == f.data.index() &&
            it->second.num_components == f.num_components)
        {
            Field m = f;
            std::visit(
                [&](auto& d) {
                    const auto& s = std::get<std::decay_t<decltype(d)>>(it->second.data);
                    d.insert(d.end(), s.begin(), s.end());
                },
                m.data);
            out.point_data[name] = std::move(m);
        }
    }
    out.field_data = a.field_data;
    return out;
}

Mesh64 transformed(const Mesh64& mesh, double scale, const Eigen::Vector3d& shift)
{
    Mesh64 out = mesh;
    for (size_t i = 0; i + 2 < out.points.size(); i += 3)
    {
        for (int k = 0; k < 3; ++k)
        {
            out.points[i + k] = scale * out.points[i + k] + shift[k];
        }
    }
    return out;
}

Mesh64 transformed(const Mesh64& mesh, const Eigen::Matrix3d& A, const Eigen::Vector3d& shift)
{
    Mesh64 out = mesh;
    for (size_t i = 0; i + 2 < out.points.size(); i += 3)
    {
        const Eigen::Vector3d x(out.points[i], out.points[i + 1], out.points[i + 2]);
        const Eigen::Vector3d y = A * x + shift;
        out.points[i] = y[0], out.points[i + 1] = y[1], out.points[i + 2] = y[2];
    }
    return out;
}

Eigen::Matrix3d rotation_matrix(const Eigen::Vector3d& axis, double angle)
{
    if (axis.norm() == 0)
    {
        throw std::runtime_error("rotation_matrix: zero axis");
    }
    return Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
}

Mesh64 with_domains(const Mesh64& mesh, int32_t dom_minus, int32_t dom_plus)
{
    Mesh64 out = mesh;
    for (auto& b : out.cell_blocks)
    {
        const size_t n = num_cells(b);
        b.cell_data[dom_minus_field] = Field{dom_minus_field, 1, std::vector<int32_t>(n, dom_minus)};
        b.cell_data[dom_plus_field] = Field{dom_plus_field, 1, std::vector<int32_t>(n, dom_plus)};
    }
    return out;
}

Mesh64 refine_uniform(const Mesh64& mesh)
{
    const bool domains = has_domains(mesh);
    std::vector<double> points = mesh.points;
    std::map<std::pair<int64_t, int64_t>, int64_t> mid;
    auto add_point = [&](const Eigen::Vector3d& x) {
        const int64_t id = static_cast<int64_t>(points.size() / 3);
        points.insert(points.end(), {x.x(), x.y(), x.z()});
        return id;
    };
    auto midpoint = [&](int64_t a, int64_t b) {
        const auto key = std::minmax(a, b);
        auto it = mid.find({key.first, key.second});
        if (it != mid.end())
        {
            return it->second;
        }
        const int64_t id = add_point(0.5 * (pt(mesh, a) + pt(mesh, b)));
        mid.emplace(std::pair{key.first, key.second}, id);
        return id;
    };
    std::vector<OutCell> cells;
    for (const auto& [ref, loop] : surface_cells(mesh))
    {
        const OutCell base = out_cell(mesh, ref, loop, 0, domains);
        auto emit = [&](std::initializer_list<int64_t> nodes) {
            OutCell c = base;
            c.loop.num_nodes = static_cast<uint8_t>(nodes.size());
            std::copy(nodes.begin(), nodes.end(), c.loop.nodes.begin());
            cells.push_back(c);
        };
        const auto& v = loop.nodes;
        if (loop.num_nodes == 2)
        {
            const int64_t a = midpoint(v[0], v[1]);
            emit({v[0], a});
            emit({a, v[1]});
        }
        else if (loop.num_nodes == 3)
        {
            const int64_t a = midpoint(v[0], v[1]), b = midpoint(v[1], v[2]), d = midpoint(v[2], v[0]);
            emit({v[0], a, d});
            emit({a, v[1], b});
            emit({d, b, v[2]});
            emit({a, b, d});
        }
        else
        {
            const int64_t a = midpoint(v[0], v[1]), b = midpoint(v[1], v[2]), d = midpoint(v[2], v[3]),
                          e = midpoint(v[3], v[0]);
            const int64_t ctr = add_point(0.25 * (pt(mesh, v[0]) + pt(mesh, v[1]) + pt(mesh, v[2]) + pt(mesh, v[3])));
            emit({v[0], a, ctr, e});
            emit({a, v[1], b, ctr});
            emit({ctr, b, v[2], d});
            emit({e, ctr, d, v[3]});
        }
    }
    const Mesh64* src[] = {&mesh};
    Mesh64 out = assemble(std::move(points), cells, src, domains);
    out.field_data = mesh.field_data;
    return out;
}

} // namespace mesh_tools::proc
