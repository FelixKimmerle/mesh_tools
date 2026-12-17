// The 2D eddy current driver (see eddy2d.hpp): the same steps as mesh_bem/drivers/eddy2d.py.
#include "eddy2d.hpp"

#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/kernel/kernels.hpp>

#include <algorithm>

namespace mesh_tools::bem
{

std::vector<TransmissionDomain> eddy2d_domains(const Mesh& mesh, const Eddy2DScene& scene)
{
    const double w = 2 * pi * scene.frequency;
    std::vector<TransmissionDomain> domains;
    size_t air_count = 0;
    for (int d : mesh.domains())
    {
        TransmissionDomain td;
        td.id = d;
        if (const Conductor2D* c = find_conductor(scene, d))
        {
            const double mu = scene.mu0 * c->mu_r;
            td.alpha = 1.0 / mu;
            td.k = wavenumber_from_k2(cplx(0, -w * mu * c->sigma));
            td.floating_constant = true;
            if (c->drive == Conductor2D::Drive::Voltage)
            {
                td.constant = c->value / cplx(0, w); // u = A - V / (i omega)
            }
            else
            {
                td.flux = c->value; // the current: -oint 1/mu dA/dn
            }
        }
        else
        {
            const double mur = air_count < scene.air_mu_r.size() ? scene.air_mu_r[air_count] : 1.0;
            ++air_count;
            td.alpha = 1.0 / (scene.mu0 * mur);
        }
        domains.push_back(td);
    }
    return domains;
}

Eddy2DSolution eddy2d(MeshPtr mesh, const Eddy2DScene& scene, const Eddy2DOptions& opt)
{
    profile::Scope scope("eddy2d");
    MESH_BEM_CHECK(mesh->dim == 2, "eddy2d needs a 2D mesh (line segments in the xy-plane)");
    for (const auto& c : scene.conductors)
    {
        const auto ds = mesh->domains();
        MESH_BEM_CHECK(std::find(ds.begin(), ds.end(), c.domain) != ds.end(),
                       "eddy2d: conductor domain " + std::to_string(c.domain) + " is not in the mesh");
    }
    Eddy2DSolution r;
    // 1. the physics as a transmission problem: domains (alpha, k, constants) and sources
    r.domains = eddy2d_domains(*mesh, scene);
    r.excitations = eddy2d_excitations(scene);
    // 2. the single-trace formulation
    r.traces = transmission_stf(mesh, r.domains, r.excitations, {opt.solver});
    // 3. currents, voltages, losses and the output fields
    finalize_eddy2d(r, *mesh, scene);
    return r;
}

} // namespace mesh_tools::bem
