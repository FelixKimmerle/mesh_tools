#include "eddy3d.hpp"

#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/assembly/fast_potential.hpp>
#include <mesh_bem/assembly/potential.hpp>
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/quadrature/rules.hpp>
#include <mesh_bem/topology/cohomology.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <map>
#include <numeric>

namespace mesh_tools::bem
{

namespace
{
// winding number of the closed surface of `domain` around x (1 inside, 0 outside), by the
// solid angles of the cells (Van Oosterom & Strackee 1983); quads as two triangles
// winding number of the closed surface `boundary` (cells and orientation signs, see
// Mesh::boundary_of) around x: 1 inside, 0 outside (sum of signed solid angles / 4 pi)
double winding_number(const Mesh& m, const std::vector<std::pair<int, int>>& boundary, const Vec3& x)
{
    double total = 0;
    auto triangle = [&](const Vec3& p0, const Vec3& p1, const Vec3& p2) {
        const Vec3 a = p0 - x, b = p1 - x, c = p2 - x;
        const double la = norm(a), lb = norm(b), lc = norm(c);
        const double numerator = dot(a, cross(b, c));
        const double denominator = la * lb * lc + dot(a, b) * lc + dot(a, c) * lb + dot(b, c) * la;
        total += 2 * std::atan2(numerator, denominator);
    };
    for (auto [cell, sign] : boundary)
    {
        const auto& v = m.cells[cell];
        const double before = total;
        triangle(m.nodes[v[0]], m.nodes[v[1]], m.nodes[v[2]]);
        if (m.types[cell] == CellType::Quad4)
        {
            triangle(m.nodes[v[0]], m.nodes[v[2]], m.nodes[v[3]]);
        }
        if (sign < 0)
        {
            total = before - (total - before);
        }
    }
    return total / (4 * pi);
}

void add_into(std::vector<CVec3>& acc, const std::vector<CVec3>& v, cplx factor)
{
    for (size_t i = 0; i < acc.size(); ++i)
    {
        for (int d = 0; d < 3; ++d)
        {
            acc[i][d] += factor * v[i][d];
        }
    }
}

// the air-side potentials: H_r and A_r at points
void air_fields(const Eddy3DResult& r, const std::vector<Vec3>& pts, std::vector<CVec3>& Hr, std::vector<CVec3>& Ar)
{
    Hr.assign(pts.size(), CVec3{});
    Ar.assign(pts.size(), CVec3{});
    if (pts.empty())
    {
        return;
    }
    const double w = r.omega;
    // all Laplace potentials of the air in one fast evaluation:
    //   H_r = curl S(n x H_r) - grad S(n . H_r)
    //   A   = mu0 S(n x H) + (i / w) curl S(e)        (e = n x E on the conductor side)
    using K = FieldPotential;
    std::vector<std::vector<cplx>> coeffs;
    coeffs.reserve(3 * r.rwg.size() + 1);
    std::vector<PotentialTerm> terms;
    std::vector<std::pair<std::vector<CVec3>*, cplx>> target; // where each term goes, factor
    for (size_t c = 0; c < r.rwg.size(); ++c)
    {
        const auto& R = *r.rwg[c];
        const int off = r.rwg_offset[c];
        std::vector<cplx> g_reaction(R.ndofs), g_total(R.ndofs), e(R.ndofs);
        for (int i = 0; i < R.ndofs; ++i)
        {
            // RWG coefficients of n x H are -h (edge circulations)
            g_total[i] = -r.h[off + i];
            g_reaction[i] = -(r.h[off + i] - r.hs[off + i]);
            e[i] = r.e[off + i];
        }
        coeffs.push_back(std::move(g_reaction));
        terms.push_back({K::CurlVectorSingleLayer, &R, &coeffs.back()});
        target.push_back({&Hr, 1.0});
        coeffs.push_back(std::move(g_total));
        terms.push_back({K::VectorSingleLayer, &R, &coeffs.back()});
        target.push_back({&Ar, mu0});
        coeffs.push_back(std::move(e));
        terms.push_back({K::CurlVectorSingleLayer, &R, &coeffs.back()});
        target.push_back({&Ar, cplx(0, 1.0 / w)});
    }
    // - grad S(n . H_r), n . H_r = -dn psi = -q
    std::vector<cplx> normal_reaction(r.q.size());
    for (size_t i = 0; i < r.q.size(); ++i)
    {
        normal_reaction[i] = -r.q[i];
    }
    coeffs.push_back(std::move(normal_reaction));
    terms.push_back({K::GradientSingleLayer, r.p0.get(), &coeffs.back()});
    target.push_back({&Hr, -1.0});
    const auto potentials = evaluate_vector_potentials(KernelKind::Laplace, 0.0, terms, pts);
    for (size_t t = 0; t < terms.size(); ++t)
    {
        add_into(*target[t].first, potentials[t], target[t].second);
    }
}
} // namespace

FieldPart field_part_from_string(const std::string& s)
{
    if (s == "total")
    {
        return FieldPart::Total;
    }
    if (s == "reaction")
    {
        return FieldPart::Reaction;
    }
    if (s == "source")
    {
        return FieldPart::Source;
    }
    throw Error("unknown field part '" + s + "' (total, reaction, source)");
}

FieldSample3D sample_eddy3d(const Eddy3DResult& r, const Eddy3DConfig& cfg, const std::vector<Vec3>& points,
                            FieldPart part)
{
    const double with_source = part == FieldPart::Reaction ? 0.0 : 1.0;
    const double with_reaction = part == FieldPart::Source ? 0.0 : 1.0;
    profile::Scope scope("eddy3d field evaluation");
    const Mesh& m = *r.surface;
    const double w = r.omega;
    FieldSample3D out;
    const size_t np = points.size();
    out.domain.assign(np, cfg.air_domain);
    out.H.assign(np, CVec3{});
    out.B.assign(np, CVec3{});
    out.A.assign(np, CVec3{});
    out.E.assign(np, CVec3{});
    out.J.assign(np, CVec3{});
    // inside / outside: the solid angle of each conductor surface seen from the point
    std::vector<std::vector<std::pair<int, int>>> boundaries;
    for (const auto& c : cfg.conductors)
    {
        boundaries.push_back(m.boundary_of(c.domain));
    }
#pragma omp parallel for schedule(dynamic, 256)
    for (size_t i = 0; i < np; ++i)
    {
        for (size_t c = 0; c < cfg.conductors.size(); ++c)
        {
            if (std::abs(winding_number(m, boundaries[c], points[i])) > 0.5)
            {
                out.domain[i] = cfg.conductors[c].domain;
            }
        }
    }
    // air
    {
        std::vector<Vec3> pts;
        std::vector<size_t> idx;
        for (size_t i = 0; i < np; ++i)
        {
            if (out.domain[i] == cfg.air_domain)
            {
                pts.push_back(points[i]);
                idx.push_back(i);
            }
        }
        std::vector<CVec3> Hr, Ar;
        air_fields(r, pts, Hr, Ar);
        for (size_t k = 0; k < pts.size(); ++k)
        {
            const CVec3 Hs = cfg.source ? cfg.source(pts[k]) : CVec3{};
            const CVec3 As = cfg.source_potential ? cfg.source_potential(pts[k]) : CVec3{};
            for (int d = 0; d < 3; ++d)
            {
                out.H[idx[k]][d] = with_source * Hs[d] + with_reaction * Hr[k][d];
                out.B[idx[k]][d] = mu0 * out.H[idx[k]][d];
                out.A[idx[k]][d] = with_source * mu0 * As[d] + with_reaction * Ar[k][d];
            }
        }
    }
    // conductors
    for (size_t c = 0; c < cfg.conductors.size(); ++c)
    {
        const auto& cd = cfg.conductors[c];
        std::vector<Vec3> pts;
        std::vector<size_t> idx;
        for (size_t i = 0; i < np; ++i)
        {
            if (out.domain[i] == cd.domain)
            {
                pts.push_back(points[i]);
                idx.push_back(i);
            }
        }
        if (pts.empty())
        {
            continue;
        }
        const double mu = mu0 * cd.mu_r;
        const cplx k = wavenumber_from_k2(cplx(0, -w * mu * cd.sigma));
        const auto& R = *r.rwg[c];
        const int off = r.rwg_offset[c];
        std::vector<cplx> e(R.ndofs), j(R.ndofs);
        for (int i = 0; i < R.ndofs; ++i)
        {
            e[i] = r.e[off + i];
            // j = n x curl E = -i w mu (n x H), and the RWG coefficients of n x H are -h
            j[i] = cplx(0, w * mu) * r.h[off + i];
        }
        // surface divergences of e and j as P0 functions on the conductor's cells
        auto p0 = make_space(r.surface, SpaceKind::P0, R.cells, R.topo);
        std::vector<cplx> div_e(p0->ndofs, 0.0), div_j(p0->ndofs, 0.0);
        for (size_t slot = 0; slot < R.cells.size(); ++slot)
        {
            const int cell = R.cells[slot];
            const int p0_dof = p0->dofs[p0->slot_of_cell[cell]][0];
            const double area = cell_measure(m, cell);
            for (int l = 0; l < R.nlocal(int(slot)); ++l)
            {
                const int dof = R.dofs[slot][l];
                if (dof >= 0)
                {
                    div_e[p0_dof] += R.signs[slot][l] / area * e[dof];
                    div_j[p0_dof] += R.signs[slot][l] / area * j[dof];
                }
            }
        }
        using K = FieldPotential;
        const auto potentials = evaluate_vector_potentials(KernelKind::Helmholtz, k,
                                                           {{K::CurlVectorSingleLayer, &R, &e},
                                                            {K::VectorSingleLayer, &R, &j},
                                                            {K::GradientSingleLayer, p0.get(), &div_j},
                                                            {K::VectorSingleLayer, &R, &e},
                                                            {K::GradientSingleLayer, p0.get(), &div_e},
                                                            {K::CurlVectorSingleLayer, &R, &j}},
                                                           pts);
        const auto& curl_e = potentials[0];
        const auto& sl_j = potentials[1];
        const auto& grad_div_j = potentials[2];
        const auto& sl_e = potentials[3];
        const auto& grad_div_e = potentials[4];
        const auto& curl_j = potentials[5];
        for (size_t q = 0; q < pts.size(); ++q)
        {
            for (int d = 0; d < 3; ++d)
            {
                const cplx E = -curl_e[q][d] - sl_j[q][d] - grad_div_j[q][d] / (k * k);
                const cplx curlE = -k * k * sl_e[q][d] - grad_div_e[q][d] - curl_j[q][d];
                out.E[idx[q]][d] = E;
                out.J[idx[q]][d] = cd.sigma * E;
                out.H[idx[q]][d] = cplx(0, 1.0 / (w * mu)) * curlE;
                out.B[idx[q]][d] = mu * out.H[idx[q]][d];
            }
            if (part != FieldPart::Total)
            {
                // total = source (free space) + reaction
                const CVec3 Hs = cfg.source ? cfg.source(pts[q]) : CVec3{};
                for (int d = 0; d < 3; ++d)
                {
                    const cplx Hd = part == FieldPart::Source ? Hs[d] : out.H[idx[q]][d] - Hs[d];
                    const cplx Bd = part == FieldPart::Source ? mu0 * Hs[d] : out.B[idx[q]][d] - mu0 * Hs[d];
                    out.H[idx[q]][d] = Hd;
                    out.B[idx[q]][d] = Bd;
                }
            }
        }
    }
    return out;
}

std::vector<Vec3> circle_polygon(Vec3 center, Vec3 axis, double radius, int n)
{
    axis = normalized(axis);
    Vec3 e1 = std::abs(axis[0]) < 0.9 ? vec3(1, 0, 0) : vec3(0, 1, 0);
    e1 = normalized(e1 - dot(e1, axis) * axis);
    const Vec3 e2 = cross(axis, e1);
    std::vector<Vec3> pts;
    for (int i = 0; i < n; ++i)
    {
        const double t = 2 * pi * i / n;
        pts.push_back(center + radius * std::cos(t) * e1 + radius * std::sin(t) * e2);
    }
    return pts;
}

CoilSignal eddy3d_coil(const Eddy3DResult& r, const Eddy3DConfig& cfg, const std::vector<Vec3>& loop,
                       int points_per_segment)
{
    MESH_BEM_CHECK(loop.size() >= 3, "a coil needs at least 3 corners");
    profile::Scope scope("eddy3d receiver coil");
    const auto& g = quad::gauss_legendre(points_per_segment);
    std::vector<Vec3> pts, dls;
    for (size_t s = 0; s < loop.size(); ++s)
    {
        const Vec3 a = loop[s], b = loop[(s + 1) % loop.size()];
        for (size_t q = 0; q < g.size(); ++q)
        {
            pts.push_back(a + g.x[q] * (b - a));
            dls.push_back(g.w[q] * (b - a));
        }
    }
    std::vector<CVec3> Hr, Ar;
    air_fields(r, pts, Hr, Ar);
    CoilSignal sig;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const CVec3 As = cfg.source_potential ? cfg.source_potential(pts[i]) : CVec3{};
        for (int d = 0; d < 3; ++d)
        {
            sig.flux_source += mu0 * As[d] * dls[i][d];
            sig.flux_reaction += Ar[i][d] * dls[i][d];
        }
    }
    sig.flux = sig.flux_source + sig.flux_reaction;
    sig.emf = cplx(0, -r.omega) * sig.flux;
    return sig;
}

std::vector<cplx> eddy3d_air_potential(const Eddy3DResult& r, const std::vector<Vec3>& points)
{
    // exterior representation with n pointing into the air: psi = D(psi) - S(dn psi)
    const auto potentials = evaluate_vector_potentials(
        KernelKind::Laplace, 0.0,
        {{FieldPotential::DoubleLayer, r.p1.get(), &r.psi}, {FieldPotential::SingleLayer, r.p0.get(), &r.q}}, points);
    std::vector<cplx> out(points.size());
    for (size_t i = 0; i < points.size(); ++i)
    {
        out[i] = potentials[0][i][0] - potentials[1][i][0];
    }
    return out;
}

} // namespace mesh_tools::bem

namespace mesh_tools::bem
{

void save_eddy3d(const std::string& path, const Eddy3DResult& r, const Eddy3DConfig& cfg,
                 const MeshWriteOptions& options)
{
    write_mesh(path, *r.surface, eddy3d_state(r, cfg), options);
}

Fields eddy3d_state(const Eddy3DResult& r, const Eddy3DConfig& cfg_in)
{
    const Eddy3DConfig cfg = with_solved_wire_currents(cfg_in, r); // voltage-driven wires: their current
    MESH_BEM_CHECK(!cfg.source_spec.empty() || !cfg.source,
                   "save_eddy3d: the source must be given as Eddy3DConfig::source_spec to be stored");
    Fields fields = r.fields;
    auto global = [&](const std::string& name, std::vector<double> v, int nc = 1) {
        fields.push_back(Field::global("mesh_bem_" + name, std::move(v), nc));
    };
    global("format_version", {1.0});
    global("frequency", {cfg.frequency});
    global("air_domain", {double(cfg.air_domain)});
    std::vector<double> conductors;
    for (const auto& c : cfg.conductors)
    {
        conductors.insert(conductors.end(), {double(c.domain), c.sigma, c.mu_r});
    }
    global("conductors", conductors, 3);
    std::vector<double> drive; // impedance_bc, driven, current (re, im), axis
    for (const auto& c : cfg.conductors)
    {
        drive.insert(drive.end(), {c.impedance_bc ? 1.0 : 0.0, c.driven ? 1.0 : 0.0, c.current.real(), c.current.imag(),
                                   c.axis[0], c.axis[1], c.axis[2]});
    }
    global("conductor_options", drive, 7);
    const auto& H0 = cfg.source_spec.uniform_H;
    global("source_uniform_H", {H0[0].real(), H0[0].imag(), H0[1].real(), H0[1].imag(), H0[2].real(), H0[2].imag()}, 2);
    std::vector<double> coils;
    for (const auto& c : cfg.source_spec.coils)
    {
        coils.insert(coils.end(), {c.center[0], c.center[1], c.center[2], c.axis[0], c.axis[1], c.axis[2], c.radius,
                                   c.current.real(), c.current.imag()});
    }
    if (!coils.empty())
    {
        global("source_coils", coils, 9);
    }
    std::vector<double> wires, wire_points;
    for (const auto& w : cfg.source_spec.wires)
    {
        wires.insert(wires.end(), {double(w.points.size()), w.current.real(), w.current.imag(), w.radius, w.resistance,
                                   w.voltage_driven ? 1.0 : 0.0, w.voltage.real(), w.voltage.imag()});
        for (const Vec3& x : w.points)
        {
            wire_points.insert(wire_points.end(), {x[0], x[1], x[2]});
        }
    }
    if (!wires.empty())
    {
        global("source_wires", wires, 8);
        global("source_wire_points", wire_points, 3);
    }
    // edge dofs keyed by the node numbers of their edge (independent of the cell order)
    std::vector<double> edge_nodes;
    for (size_t c = 0; c < r.rwg.size(); ++c)
    {
        for (int i = 0; i < r.rwg[c]->ndofs; ++i)
        {
            const auto& e = r.rwg[c]->topo->edges[r.rwg[c]->parent_id[i]];
            edge_nodes.insert(edge_nodes.end(), {double(e[0]), double(e[1])});
        }
    }
    global("edge_nodes", edge_nodes, 2);
    fields.push_back(Field::global("mesh_bem_e", r.e));
    fields.push_back(Field::global("mesh_bem_h", r.h));
    fields.push_back(Field::global("mesh_bem_hs", r.hs));
    if (!r.loop_currents.empty())
    {
        fields.push_back(Field::global("mesh_bem_loop_currents", r.loop_currents));
    }
    return fields;
}

std::pair<Eddy3DResult, Eddy3DConfig> load_eddy3d(const std::string& path)
{
    auto [mesh, fields] = read_mesh_and_fields(path);
    return load_eddy3d(std::move(mesh), fields, "'" + path + "'");
}

std::pair<Eddy3DResult, Eddy3DConfig> load_eddy3d(Mesh mesh, const Fields& fields, const std::string& what)
{
    auto global = [&](const std::string& name) -> const Field& {
        const Field* f = find_field(fields, "mesh_bem_" + name, Field::Location::Global);
        MESH_BEM_CHECK(f, "load_eddy3d: " + what + " has no mesh_bem_" + name + " (not written by save_eddy3d?)");
        return *f;
    };
    Eddy3DConfig cfg;
    cfg.frequency = global("frequency").real.at(0);
    cfg.air_domain = int(global("air_domain").real.at(0));
    const auto& cond = global("conductors").real;
    for (size_t i = 0; i + 2 < cond.size(); i += 3)
    {
        cfg.conductors.push_back({.domain = int(cond[i]), .sigma = cond[i + 1], .mu_r = cond[i + 2]});
    }
    if (const Field* opt = find_field(fields, "mesh_bem_conductor_options", Field::Location::Global))
    {
        const auto& v = opt->real;
        for (size_t c = 0; c < cfg.conductors.size() && 7 * c + 6 < v.size(); ++c)
        {
            const double* o = v.data() + 7 * c;
            cfg.conductors[c].impedance_bc = o[0] != 0;
            cfg.conductors[c].driven = o[1] != 0;
            cfg.conductors[c].current = cplx(o[2], o[3]);
            cfg.conductors[c].axis = vec3(o[4], o[5], o[6]);
        }
    }
    const auto& H0 = global("source_uniform_H").real;
    cfg.source_spec.uniform_H = CVec3{{cplx(H0[0], H0[1]), cplx(H0[2], H0[3]), cplx(H0[4], H0[5])}};
    if (const Field* coils = find_field(fields, "mesh_bem_source_coils", Field::Location::Global))
    {
        const auto& v = coils->real;
        for (size_t i = 0; i + 8 < v.size(); i += 9)
        {
            cfg.source_spec.coils.push_back({vec3(v[i], v[i + 1], v[i + 2]), vec3(v[i + 3], v[i + 4], v[i + 5]),
                                             v[i + 6], cplx(v[i + 7], v[i + 8])});
        }
    }
    if (const Field* wires = find_field(fields, "mesh_bem_source_wires", Field::Location::Global))
    {
        const auto& v = wires->real;
        const auto& p = global("source_wire_points").real;
        size_t at = 0;
        for (size_t i = 0; i + 7 < v.size(); i += 8)
        {
            WireSpec w;
            for (size_t k = 0; k < size_t(v[i]); ++k, at += 3)
            {
                w.points.push_back(vec3(p.at(at), p.at(at + 1), p.at(at + 2)));
            }
            w.current = cplx(v[i + 1], v[i + 2]);
            w.radius = v[i + 3];
            w.resistance = v[i + 4];
            w.voltage_driven = v[i + 5] != 0;
            w.voltage = cplx(v[i + 6], v[i + 7]);
            cfg.source_spec.wires.push_back(std::move(w));
        }
    }
    cfg.source = cfg.source_spec.field();
    cfg.source_potential = cfg.source_spec.potential();

    Eddy3DResult r;
    r.omega = 2 * pi * cfg.frequency;
    auto surf = std::make_shared<Mesh>(std::move(mesh));
    r.surface = surf;
    auto topo = std::make_shared<Topology>(build_topology(*surf));
    r.p1 = make_space(surf, SpaceKind::P1, {}, topo);
    r.p0 = make_space(surf, SpaceKind::P0, {}, topo);
    int ne = 0;
    for (const auto& c : cfg.conductors)
    {
        std::vector<int> cells;
        for (size_t k = 0; k < surf->num_cells(); ++k)
        {
            if (surf->dom_minus[k] == c.domain)
            {
                cells.push_back(int(k));
            }
        }
        r.rwg.push_back(make_space(surf, SpaceKind::RWG, cells, topo));
        r.rwg_offset.push_back(ne);
        ne += r.rwg.back()->ndofs;
    }
    // coefficients: saved dof k sits on edge (a, b); find the dof of that edge now
    std::map<std::pair<int, int>, int> position_of_edge;
    for (size_t c = 0; c < r.rwg.size(); ++c)
    {
        for (int i = 0; i < r.rwg[c]->ndofs; ++i)
        {
            const auto& e = topo->edges[r.rwg[c]->parent_id[i]];
            position_of_edge[{e[0], e[1]}] = r.rwg_offset[c] + i;
        }
    }
    const auto& edges = global("edge_nodes").real;
    const auto& e_saved = global("e").complex;
    const auto& h_saved = global("h").complex;
    const auto& hs_saved = global("hs").complex;
    MESH_BEM_CHECK(int(e_saved.size()) == ne && edges.size() == 2 * e_saved.size(),
                   "load_eddy3d: the saved coefficients do not match the mesh");
    r.e.assign(ne, 0.0);
    r.h.assign(ne, 0.0);
    r.hs.assign(ne, 0.0);
    for (int k = 0; k < ne; ++k)
    {
        // (std::minmax of temporaries would return dangling references)
        const int node_a = int(edges[2 * k]), node_b = int(edges[2 * k + 1]);
        const auto it = position_of_edge.find({std::min(node_a, node_b), std::max(node_a, node_b)});
        MESH_BEM_CHECK(it != position_of_edge.end(), "load_eddy3d: unknown edge in the saved coefficients");
        r.e[it->second] = e_saved[k];
        r.h[it->second] = h_saved[k];
        r.hs[it->second] = hs_saved[k];
    }
    const Field* psi = find_field(fields, "psi", Field::Location::Node);
    const Field* q = find_field(fields, "dn_psi", Field::Location::Cell);
    MESH_BEM_CHECK(psi && q, "load_eddy3d: psi / dn_psi missing");
    r.psi.resize(r.p1->ndofs);
    for (int i = 0; i < r.p1->ndofs; ++i)
    {
        r.psi[i] = psi->complex[r.p1->parent_id[i]];
    }
    r.q = q->complex;
    if (const Field* lc = find_field(fields, "mesh_bem_loop_currents", Field::Location::Global))
    {
        r.loop_currents = lc->complex;
    }
    r.genus = int(r.loop_currents.size());
    for (const auto& f : fields)
    {
        if (f.location != Field::Location::Global)
        {
            r.fields.push_back(f);
        }
    }
    return {std::move(r), std::move(cfg)};
}

} // namespace mesh_tools::bem
