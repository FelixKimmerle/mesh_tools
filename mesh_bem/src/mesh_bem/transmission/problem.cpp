#include "problem.hpp"

#include <mesh_bem/assembly/fast_potential.hpp>

#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/assembly/potential.hpp>
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/quadrature/rules.hpp>

#include <chrono>
#include <cstdio>
#include <map>

namespace mesh_tools::bem
{

DomainBoundary domain_boundary(const Mesh& m, int id)
{
    DomainBoundary b;
    auto bm = std::make_shared<Mesh>();
    bm->dim = m.dim;
    bm->nodes = m.nodes; // same node numbering as the full mesh
    for (auto [c, s] : m.boundary_of(id))
    {
        Mesh one;
        auto v = m.cells[c];
        if (s < 0)
        {
            if (m.types[c] == CellType::Seg2)
            {
                std::swap(v[0], v[1]);
            }
            else if (m.types[c] == CellType::Tri3)
            {
                std::swap(v[1], v[2]);
            }
            else
            {
                std::swap(v[1], v[3]);
            }
        }
        const int other = s > 0 ? m.dom_plus[c] : m.dom_minus[c];
        bm->add_cell(m.types[c], v, id, other);
        b.cell_ids.push_back(c);
        b.sign.push_back(s);
    }
    b.mesh = bm;
    return b;
}

DomainTraces domain_traces(const Space& p1, const Space& p0, int id)
{
    MESH_BEM_CHECK(p1.kind == SpaceKind::P1 && p0.kind == SpaceKind::P0 && p1.mesh == p0.mesh,
                   "domain_traces: P1 and P0 spaces of the skeleton expected");
    const Mesh& m = *p1.mesh;
    DomainTraces d;
    d.boundary = domain_boundary(m, id);
    auto topo = std::make_shared<Topology>(build_topology(*d.boundary.mesh));
    d.q1 = make_space(d.boundary.mesh, SpaceKind::P1, {}, topo);
    d.q0 = make_space(d.boundary.mesh, SpaceKind::P0, {}, topo);
    std::vector<int> p1_of_node(m.num_nodes(), -1), p0_of_cell(m.num_cells(), -1);
    for (int i = 0; i < p1.ndofs; ++i)
    {
        p1_of_node[p1.parent_id[i]] = i;
    }
    for (int i = 0; i < p0.ndofs; ++i)
    {
        p0_of_cell[p0.parent_id[i]] = i;
    }
    d.P1.rows = p1.ndofs, d.P1.cols = d.q1->ndofs;
    for (int i = 0; i < d.q1->ndofs; ++i)
    {
        const int g = p1_of_node[d.q1->parent_id[i]];
        MESH_BEM_CHECK(g >= 0, "domain_traces: a boundary node without skeleton P1 dof");
        d.P1.r.push_back(g), d.P1.c.push_back(i), d.P1.v.push_back(1.0);
    }
    d.P0.rows = p0.ndofs, d.P0.cols = d.q0->ndofs;
    for (int i = 0; i < d.q0->ndofs; ++i)
    {
        const int k = d.q0->parent_id[i];
        const int g = p0_of_cell[d.boundary.cell_ids[k]];
        MESH_BEM_CHECK(g >= 0, "domain_traces: a boundary cell without skeleton P0 dof");
        d.P0.r.push_back(g), d.P0.c.push_back(i), d.P0.v.push_back(double(d.boundary.sign[k]));
    }
    return d;
}

namespace
{
// The Cauchy data of one domain on its own boundary mesh (normal pointing out of the domain)
struct LocalCauchyData
{
    size_t index = 0; // of the domain in `domains`
    DomainBoundary boundary;
    SpacePtr q1, q0;
    std::vector<cplx> u; // Dirichlet trace minus the domain's floating constant (P1)
    std::vector<cplx> t; // Neumann trace dn u (P0)
};

LocalCauchyData local_cauchy_data(const TransmissionResult& r, const Mesh& m,
                                  const std::vector<TransmissionDomain>& domains, int domain_id)
{
    LocalCauchyData c;
    while (c.index < domains.size() && domains[c.index].id != domain_id)
    {
        ++c.index;
    }
    MESH_BEM_CHECK(c.index < domains.size(), "unknown domain");
    const auto& dom = domains[c.index];
    c.boundary = domain_boundary(m, domain_id);
    c.q1 = make_space(c.boundary.mesh, SpaceKind::P1);
    c.q0 = make_space(c.boundary.mesh, SpaceKind::P0);
    std::vector<int> p1_of_node(m.num_nodes(), -1);
    for (int i = 0; i < r.p1->ndofs; ++i)
    {
        p1_of_node[r.p1->parent_id[i]] = i;
    }
    // local Cauchy data: u - c, dn_k u = sign * lambda / alpha
    c.u.resize(c.q1->ndofs);
    c.t.resize(c.q0->ndofs);
    for (int i = 0; i < c.q1->ndofs; ++i)
    {
        c.u[i] = r.u[p1_of_node[c.q1->parent_id[i]]] - r.constants[c.index];
    }
    for (int i = 0; i < c.q0->ndofs; ++i)
    {
        const int k = c.q0->parent_id[i];
        c.t[i] = double(c.boundary.sign[k]) * r.lambda[c.boundary.cell_ids[k]] / dom.alpha;
    }
    return c;
}
} // namespace

std::vector<cplx> evaluate_in_domain(const TransmissionResult& r, MeshPtr mesh,
                                     const std::vector<TransmissionDomain>& domains,
                                     const std::vector<Excitation>& excitations, int domain_id,
                                     const std::vector<Vec3>& points)
{
    const LocalCauchyData c = local_cauchy_data(r, *mesh, domains, domain_id);
    const auto& dom = domains[c.index];
    // representation formula u = S(dn u) - D(u), both potentials in one fast evaluation
    const auto potentials = evaluate_vector_potentials(
        dom.k == 0.0 ? KernelKind::Laplace : KernelKind::Helmholtz, dom.k,
        {{FieldPotential::SingleLayer, c.q0.get(), &c.t}, {FieldPotential::DoubleLayer, c.q1.get(), &c.u}}, points);
    std::vector<cplx> out(points.size());
    for (size_t i = 0; i < points.size(); ++i)
    {
        out[i] = potentials[0][i][0] - potentials[1][i][0] + r.constants[c.index];
        for (const auto& ex : excitations)
        {
            if (ex.domain == domain_id)
            {
                out[i] += ex.u(points[i]);
            }
        }
    }
    return out;
}

std::vector<CVec3> evaluate_gradient_in_domain(const TransmissionResult& r, MeshPtr mesh,
                                               const std::vector<TransmissionDomain>& domains,
                                               const std::vector<Excitation>& excitations, int domain_id,
                                               const std::vector<Vec3>& points)
{
    MESH_BEM_CHECK(mesh->dim == 2, "evaluate_gradient_in_domain: 2D only");
    const LocalCauchyData c = local_cauchy_data(r, *mesh, domains, domain_id);
    const auto& dom = domains[c.index];
    const Mesh& bm = *c.boundary.mesh;
    // du/ds per segment along t = (-n_y, n_x), which is the direction node 0 -> node 1
    std::vector<int> q1_of_node(bm.num_nodes(), -1);
    for (int i = 0; i < c.q1->ndofs; ++i)
    {
        q1_of_node[c.q1->parent_id[i]] = i;
    }
    std::vector<cplx> du_ds(c.q0->ndofs);
    for (int i = 0; i < c.q0->ndofs; ++i)
    {
        const auto& v = bm.cells[c.q0->parent_id[i]];
        const double length = norm(bm.nodes[v[1]] - bm.nodes[v[0]]);
        du_ds[i] = (c.u[q1_of_node[v[1]]] - c.u[q1_of_node[v[0]]]) / length;
    }
    // grad u = grad S(dn u) - grad D(u),  grad D(u) = R grad S(du/ds) + k^2 S(u n)
    using K = FieldPotential;
    const auto potentials =
        evaluate_vector_potentials(dom.k == 0.0 ? KernelKind::Laplace : KernelKind::Helmholtz, dom.k,
                                   {{K::GradientSingleLayer, c.q0.get(), &c.t},
                                    {K::GradientSingleLayer, c.q0.get(), &du_ds},
                                    {K::NormalSingleLayer, c.q1.get(), &c.u}},
                                   points);
    const cplx k2 = dom.k * dom.k;
    std::vector<CVec3> out(points.size(), CVec3{});
    for (size_t i = 0; i < points.size(); ++i)
    {
        const CVec3& grad_s = potentials[0][i];
        const CVec3& grad_s_tangential = potentials[1][i];
        const CVec3& normal_s = potentials[2][i];
        // R v = (v_y, -v_x)
        out[i][0] = grad_s[0] - (grad_s_tangential[1] + k2 * normal_s[0]);
        out[i][1] = grad_s[1] - (-grad_s_tangential[0] + k2 * normal_s[1]);
        for (const auto& ex : excitations)
        {
            if (ex.domain == domain_id && ex.grad)
            {
                const CVec3 g = ex.grad(points[i]);
                out[i][0] += g[0];
                out[i][1] += g[1];
            }
        }
    }
    return out;
}

Fields trace_fields(const TransmissionResult& r, const std::string& u_name, const std::string& flux_name)
{
    const Mesh& m = *r.p1->mesh;
    std::vector<cplx> un(m.num_nodes(), 0.0), lc(m.num_cells(), 0.0);
    for (int i = 0; i < r.p1->ndofs; ++i)
    {
        un[r.p1->parent_id[i]] = r.u[i];
    }
    for (int i = 0; i < r.p0->ndofs; ++i)
    {
        lc[r.p0->parent_id[i]] = r.lambda[i];
    }
    return {Field::node(u_name, un), Field::cell(flux_name, lc)};
}

} // namespace mesh_tools::bem
