// scaling_study: one run of the 3D eddy current benchmark (conducting sphere in a uniform
// field, analytic reference), printed as one CSV line, so that a driver can run every case in
// a fresh process (clean peak memory) with any thread count:
//
//   scaling_study <full|sibc> <dense|hmatrix> <icosphere level> [a/delta]
//
// columns: model,solver,level,threads,cells,unknowns,assembly_s,solve_s,total_s,peak_rss_mb,
//          error_dipole,error_losses,gmres_iterations
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/drivers/eddy3d_hpsi.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mesh_bem/core/omp.hpp>
#include <string>

using namespace mesh_tools::bem;

int main(int argc, char** argv)
{
    if (argc < 4)
    {
        std::fprintf(stderr, "usage: scaling_study <full|sibc> <dense|hmatrix> <level> [a/delta]\n");
        return 1;
    }
    const std::string model = argv[1], solver = argv[2];
    const int level = std::atoi(argv[3]);
    const double a_over_delta = argc > 4 ? std::atof(argv[4]) : 10.0;

    const double a = 0.05, sigma = 1e6, H0 = 1.0;
    const double delta = a / a_over_delta;
    const double frequency = 1.0 / (pi * mu0 * sigma * delta * delta);
    const double omega = 2 * pi * frequency;
    const cplx k = wavenumber_from_k2(cplx(0, -omega * mu0 * sigma));
    const cplx ka = k * a;
    const cplx D_exact = -0.5 * a * a * a * H0 * (1.0 - 3.0 / (ka * ka) + 3.0 / (ka * std::tan(ka)));
    const double P_exact = -2 * pi * omega * mu0 * H0 * D_exact.imag();

    const Mesh sphere = gen::icosphere(a, level);
    EddyScene cfg;
    cfg.frequency = frequency;
    cfg.conductors = {{.domain = 1, .sigma = sigma, .impedance_bc = model == "sibc"}};
    cfg.source_spec.uniform_H = CVec3{{0.0, 0.0, H0}};
    HPsiOptions opt;
    opt.solver.hmatrix = solver == "hmatrix";
    opt.solver.hopt.eps = 1e-5;
    opt.solver.gopt.tol = 1e-7;

    const auto t0 = std::chrono::steady_clock::now();
    const EddySolution r = eddy3d_hpsi(sphere, cfg, opt);
    const double total = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const double z = 4 * a;
    const cplx D = air_potential(r, {vec3(0, 0, z)})[0] * z * z;
    std::printf("%s,%s,%d,%d,%zu,%d,%.4f,%.4f,%.4f,%.1f,%.4e,%.4e,%d\n", model.c_str(), solver.c_str(), level,
                omp_get_max_threads(), sphere.num_cells(), r.unknowns, r.assembly_seconds, r.solve_seconds, total,
                profile::peak_rss_mb(), std::abs(D - D_exact) / std::abs(D_exact),
                std::abs(r.conductors[0].power - P_exact) / P_exact, r.iterations);
    if (std::getenv("MESH_BEM_PROFILE"))
    {
        std::fprintf(stderr, "%s", profile::report().c_str());
    }
    return 0;
}
