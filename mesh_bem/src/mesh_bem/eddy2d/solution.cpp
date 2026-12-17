#include "solution.hpp"

#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/kernel/kernels.hpp>

#include <algorithm>

namespace mesh_tools::bem
{

const Conductor2D* find_conductor(const Eddy2DScene& scene, int dom)
{
    for (const auto& c : scene.conductors)
    {
        if (c.domain == dom)
        {
            return &c;
        }
    }
    return nullptr;
}

namespace
{

// which domain contains point p (2D): even-odd crossing count per domain boundary
int locate_2d(const Mesh& m, const Vec3& p)
{
    // a point is in domain d if it is inside the region bounded by d's outward curves;
    // for nested regions the innermost wins: choose the domain whose boundary, as seen
    // from p, has winding number 1 (sum of angles / 2 pi with outward orientation)
    for (int d : m.domains())
    {
        double wind = 0;
        bool any = false;
        for (auto [c, s] : m.boundary_of(d))
        {
            any = true;
            Vec3 a = m.nodes[m.cells[c][0]] - p, b = m.nodes[m.cells[c][1]] - p;
            if (s < 0)
            {
                std::swap(a, b);
            }
            wind += std::atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1]);
        }
        if (any && std::abs(wind / (2 * pi) - 1.0) < 0.5)
        {
            return d;
        }
    }
    return 0; // the unbounded domain (its outward boundary has winding number 0)
}
} // namespace

std::vector<Excitation> eddy2d_excitations(const Eddy2DScene& scene)
{
    std::vector<Excitation> ex;
    if (scene.uniform_B[0] != 0 || scene.uniform_B[1] != 0)
    {
        const double bx = scene.uniform_B[0], by = scene.uniform_B[1];
        ex.push_back({0, [=](const Vec3& x) { return cplx(bx * x[1] - by * x[0]); },
                      [=](const Vec3&) { return CVec3{{-by, bx, 0.0}}; }});
    }
    const double mu = scene.mu0;
    for (const auto& lc : scene.line_currents)
    {
        const Vec3 p = lc.position;
        const cplx I = lc.current;
        ex.push_back({lc.domain, [=](const Vec3& x) { return -mu * I / (2 * pi) * std::log(norm(x - p)); },
                      [=](const Vec3& x) {
                          const Vec3 d = x - p;
                          const cplx f = -mu * I / (2 * pi) / norm2(d);
                          return CVec3{{f * d[0], f * d[1], 0.0}};
                      }});
    }
    return ex;
}

void finalize_eddy2d(Eddy2DSolution& r, const Mesh& m, const Eddy2DScene& cfg)
{
    r.omega = 2 * pi * cfg.frequency;
    const double w = r.omega;
    r.conductors.clear();
    // conductor quantities from the boundary data
    for (size_t d = 0; d < r.domains.size(); ++d)
    {
        const auto* c = find_conductor(cfg, r.domains[d].id);
        if (!c)
        {
            continue;
        }
        ConductorResult2D cr;
        cr.domain = c->domain;
        cr.name = c->name;
        cr.voltage = cplx(0, w) * r.traces.constants[d];
        // I = -sum_c sign_c |c| lambda_c;  P = -1/2 Re sum_c int E_z conj(t),  E_z = -i w (A - c)
        double power = 0;
        cplx I = 0;
        for (auto [cell, s] : m.boundary_of(c->domain))
        {
            const double len = cell_measure(m, cell);
            const cplx t = double(s) * r.traces.lambda[cell];
            I -= t * len;
            // mean of the P1 trace on the cell (P1 dof of node = position in p1 numbering)
            cplx amean = 0;
            for (int k = 0; k < 2; ++k)
            {
                const int node = m.cells[cell][k];
                const auto it = std::find(r.traces.p1->parent_id.begin(), r.traces.p1->parent_id.end(), node);
                amean += 0.5 * r.traces.u[it - r.traces.p1->parent_id.begin()];
            }
            const cplx Ez = cplx(0, -w) * (amean - r.traces.constants[d]);
            power += -0.5 * std::real(Ez * std::conj(t)) * len;
        }
        cr.current = I;
        cr.impedance = std::abs(I) > 0 ? cr.voltage / I : cplx(0);
        cr.power = power;
        r.conductors.push_back(cr);
    }

    // output fields on the boundary mesh: A at nodes; per cell 1/mu dA/dn (mesh normal),
    // B.n = dA/ds (tangential derivative) and B.t = -mu dA/dn on the + side
    r.fields = trace_fields(r.traces, "A", "H_tangential");
    std::vector<cplx> bn(m.num_cells());
    std::vector<int> p1_of_node(m.num_nodes(), -1);
    for (int i = 0; i < r.traces.p1->ndofs; ++i)
    {
        p1_of_node[r.traces.p1->parent_id[i]] = i;
    }
    for (size_t c = 0; c < m.num_cells(); ++c)
    {
        const cplx a0 = r.traces.u[p1_of_node[m.cells[c][0]]], a1 = r.traces.u[p1_of_node[m.cells[c][1]]];
        bn[c] = (a1 - a0) / cell_measure(m, c);
    }
    r.fields.push_back(Field::cell("B_normal", bn));
    // H_tangential above is lambda = 1/mu dA/dn; the tangential field along t is -lambda
    for (auto& f : r.fields)
    {
        if (f.name == "H_tangential")
        {
            for (auto& v : f.complex)
            {
                v = -v;
            }
        }
    }
}

namespace
{
FieldSample2D sample_values(const Eddy2DSolution& r, MeshPtr mesh, const Eddy2DScene& cfg,
                            const std::vector<Vec3>& points);
} // namespace

FieldSample2D sample_eddy2d(const Eddy2DSolution& r, MeshPtr mesh, const Eddy2DScene& cfg,
                            const std::vector<Vec3>& points)
{
    FieldSample2D s = sample_values(r, mesh, cfg, points);
    // B = curl(A e_z) = (dA/dy, -dA/dx), from the gradients of the layer potentials (exact
    // differentiation of the representation formula, no finite differences)
    const size_t n = points.size();
    s.Bx.assign(n, 0.0);
    s.By.assign(n, 0.0);
    for (const auto& td : r.domains)
    {
        std::vector<Vec3> pts;
        std::vector<size_t> idx;
        for (size_t i = 0; i < n; ++i)
        {
            if (s.domain[i] == td.id)
            {
                pts.push_back(points[i]), idx.push_back(i);
            }
        }
        if (pts.empty())
        {
            continue;
        }
        const auto grad = evaluate_gradient_in_domain(r.traces, mesh, r.domains, r.excitations, td.id, pts);
        for (size_t k = 0; k < pts.size(); ++k)
        {
            s.Bx[idx[k]] = grad[k][1];
            s.By[idx[k]] = -grad[k][0];
        }
    }
    return s;
}

CoilSignal2D eddy2d_coil(const Eddy2DSolution& r, MeshPtr mesh, const Eddy2DScene& cfg, Vec3 go, Vec3 back)
{
    const FieldSample2D v = sample_values(r, mesh, cfg, {go, back});
    CoilSignal2D c;
    c.flux = v.A[0] - v.A[1];
    c.emf = cplx(0, -r.omega) * c.flux;
    return c;
}

namespace
{
FieldSample2D sample_values(const Eddy2DSolution& r, MeshPtr mesh, const Eddy2DScene& cfg,
                            const std::vector<Vec3>& points)
{
    FieldSample2D s;
    s.domain.resize(points.size());
    s.A.resize(points.size());
    s.J.assign(points.size(), 0.0);
    for (size_t i = 0; i < points.size(); ++i)
    {
        s.domain[i] = locate_2d(*mesh, points[i]);
    }
    for (const auto& td : r.domains)
    {
        std::vector<Vec3> pts;
        std::vector<size_t> idx;
        for (size_t i = 0; i < points.size(); ++i)
        {
            if (s.domain[i] == td.id)
            {
                pts.push_back(points[i]), idx.push_back(i);
            }
        }
        if (pts.empty())
        {
            continue;
        }
        const auto a = evaluate_in_domain(r.traces, mesh, r.domains, r.excitations, td.id, pts);
        const auto* c = find_conductor(cfg, td.id);
        size_t d = 0;
        while (r.domains[d].id != td.id)
        {
            ++d;
        }
        for (size_t k = 0; k < pts.size(); ++k)
        {
            s.A[idx[k]] = a[k];
            if (c) // J = sigma (-i w A + V) = -i w sigma (A - c)
            {
                s.J[idx[k]] = cplx(0, -r.omega) * c->sigma * (a[k] - r.traces.constants[d]);
            }
        }
    }
    return s;
}

} // namespace

} // namespace mesh_tools::bem
