// Conducting permeable sphere (a = 0.05 m, sigma = 2e6 S/m, mu_r = 10) inside an equatorial
// circular current loop (R = 0.065 m, I = 1e3 A, f = 1e4 Hz, omega = 2 pi * 1e4 rad/s).
//
// Tests the low-level operator API (mesh_bem/api/operators.hpp + Eigen) alongside solve_eddy3d,
// with both analytical circular-loop Biot-Savart (loop_coil_field) and line-mesh Biot-Savart
// (line_mesh_coil_field).
//
// Fast vs slow split:
//   TEST (runs in --quick, ~0.2 s):  128-element octasphere (level 2) low-level API vs solve_eddy3d
//                                    + analytical vs line-mesh Biot-Savart + element-count checks.
//   SLOW_TEST (~22 s total):         full convergence study on 128, 512, 2048, 8192 triangles
//                                    (octasphere levels 2..5) against the analytical multipole series.
#include "test.hpp"

#include <mesh_bem/api/eigen.hpp>
#include <mesh_bem/api/operators.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/drivers/eddy3d_hpsi.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace mesh_tools::bem;

namespace
{

constexpr double kSphereRadius = 0.05;
constexpr double kCoilRadius = 0.065;
constexpr double kCoilCurrent = 1e3;
constexpr double kSigma = 2e6;
constexpr double kMuR = 10.0;
constexpr double kFreq = 1e4;
constexpr double kOmega = 2.0 * pi * kFreq;

struct AnalyticalSphereLoop
{
    cplx kappa{};
    std::vector<cplx> A, B;
    double power = 0.0;
};

AnalyticalSphereLoop compute_analytical(int L = 60)
{
    AnalyticalSphereLoop out;
    const double mu = mu0 * kMuR;
    out.kappa = std::sqrt(cplx(0.0, kOmega * kSigma * mu)); // Re(kappa) > 0
    const cplx k = cplx(0.0, 1.0) * out.kappa;              // k^2 = -i omega mu sigma, Im(k) > 0
    const cplx ka = k * kSphereRadius;

    // On-axis source field H_z(z) = I R^2 / (2 (R^2 + z^2)^(3/2)); Taylor coefficients via Cauchy integral
    const int M = 512;
    const double rho = 0.5 * kCoilRadius;
    std::vector<cplx> coef(L + 1, 0.0);
    for (int j = 0; j < M; ++j)
    {
        const double t = 2.0 * pi * j / M;
        const cplx zz = rho * std::exp(cplx(0.0, t));
        const cplx hz = kCoilCurrent * kCoilRadius * kCoilRadius /
                        (2.0 * std::pow(kCoilRadius * kCoilRadius + zz * zz, 1.5));
        for (int n = 0; n <= L; ++n)
        {
            coef[n] += hz * std::exp(cplx(0.0, -n * t)) / double(M) / std::pow(rho, n);
        }
    }

    out.A.assign(L + 1, 0.0);
    out.B.assign(L + 1, 0.0);
    double sum_im = 0.0;
    for (int l = 1; l <= L; ++l)
    {
        out.A[l] = -coef[l - 1] / double(l);
        cplx rl = 0.0;
        for (int n = l + 80; n >= l; --n)
        {
            rl = ka / (2.0 * n + 1.0 - ka * rl);
        }
        const cplx g = ka / rl - double(l);
        out.B[l] = -out.A[l] * std::pow(kSphereRadius, 2 * l + 1) * double(l) * (kMuR * (l + 1.0) - g) /
                   ((l + 1.0) * (kMuR * l + g));
        sum_im += std::imag(std::conj(out.A[l]) * out.B[l]);
    }
    out.power = 2.0 * pi * kOmega * mu0 * sum_im;
    return out;
}

cplx eval_reaction_psi(const Vec3& x, const std::vector<cplx>& B)
{
    const double r = norm(x);
    const double ct = std::clamp(x[2] / r, -1.0, 1.0);
    const int L = int(B.size()) - 1;
    double p_prev = 1.0, p_cur = ct;
    cplx psi = B[1] * std::pow(r, -2) * p_cur;
    for (int l = 2; l <= L; ++l)
    {
        const double p_next = ((2 * l - 1) * ct * p_cur - (l - 1) * p_prev) / double(l);
        psi += B[l] * std::pow(r, -l - 1) * p_next;
        p_prev = p_cur;
        p_cur = p_next;
    }
    return psi;
}

CVec3 eval_reaction_H(const Vec3& x, const std::vector<cplx>& B)
{
    const double r = norm(x);
    const double ct = std::clamp(x[2] / r, -1.0, 1.0);
    const double st = std::sqrt(std::max(0.0, 1.0 - ct * ct));
    const double phi = std::atan2(x[1], x[0]);
    const int L = int(B.size()) - 1;
    std::vector<double> P(L + 1, 0.0), dP(L + 1, 0.0);
    P[0] = 1.0;
    P[1] = ct;
    dP[1] = 1.0;
    for (int l = 2; l <= L; ++l)
    {
        P[l] = ((2 * l - 1) * ct * P[l - 1] - (l - 1) * P[l - 2]) / double(l);
        dP[l] = ((2 * l - 1) * (P[l - 1] + ct * dP[l - 1]) - (l - 1) * dP[l - 2]) / double(l);
    }
    cplx Hr = 0.0, Ht = 0.0;
    for (int l = 1; l <= L; ++l)
    {
        const double rl2 = std::pow(r, -l - 2);
        Hr += double(l + 1) * B[l] * rl2 * P[l];
        Ht += B[l] * rl2 * st * dP[l];
    }
    const Vec3 er = (1.0 / r) * x;
    const Vec3 et = vec3(ct * std::cos(phi), ct * std::sin(phi), -st);
    return CVec3{{Hr * er[0] + Ht * et[0], Hr * er[1] + Ht * et[1], Hr * er[2] + Ht * et[2]}};
}

struct LowLevelResult
{
    Eigen::VectorXcd e, psi;
    double power = 0.0;
    double seconds = 0.0;
};

// Assemble and solve the E-psi system directly via mesh_bem/api/operators.hpp + Eigen.
LowLevelResult solve_low_level_dense(const Mesh& raw_mesh, const FieldFn& H_fn)
{
    const auto t0 = std::chrono::steady_clock::now();
    auto mesh = std::make_shared<Mesh>(raw_mesh);
    auto topo = std::make_shared<Topology>(build_topology(*mesh));
    auto P0 = make_space(mesh, SpaceKind::P0, {}, topo);
    auto P1 = make_space(mesh, SpaceKind::P1, {}, topo);
    auto RWG = make_space(mesh, SpaceKind::RWG, {}, topo);

    const double mu = mu0 * kMuR;
    const cplx k = wavenumber_from_k2(cplx(0.0, -kOmega * mu * kSigma));

    const Eigen::MatrixXcd E = to_eigen(assemble_dense(OperatorKind::MaxwellEFIE, RWG, RWG, k));
    const Eigen::MatrixXcd Mf = to_eigen(assemble_dense(OperatorKind::MaxwellMFIE, RWG, RWG, k));
    const Eigen::SparseMatrix<double> Tw = to_eigen(mass(*RWG, *RWG, /*twisted=*/true));
    const Eigen::MatrixXcd Ac = 0.5 * Tw.toDense().cast<cplx>() + Mf;

    const Eigen::SparseMatrix<double> G = to_eigen(gradient_matrix(*P1, *RWG));
    const Eigen::SparseMatrix<double> D = to_eigen(divergence_matrix(*RWG, *P0));
    const Eigen::MatrixXcd K = to_eigen(assemble_dense(OperatorKind::DoubleLayer, P0, P1));
    const Eigen::SparseMatrix<double> M01 = to_eigen(mass(*P0, *P1));
    const Eigen::MatrixXcd B = (0.5 * M01.toDense().cast<cplx>() + K).transpose();
    const Eigen::MatrixXcd W = to_eigen(assemble_dense(OperatorKind::Hypersingular, P1, P1));

    const auto m_std = basis_integrals(*P1);
    Eigen::VectorXd m(P1->ndofs);
    for (int i = 0; i < P1->ndofs; ++i)
    {
        m[i] = m_std[i];
    }
    const double alpha = W.diagonal().cwiseAbs().maxCoeff() / m.squaredNorm() * double(P1->ndofs);

    const BatchFieldFn bf = batch(H_fn);
    const auto hs_std = edge_circulations(*RWG, bf);
    const auto qs_std = normal_components(*P0, bf);
    Eigen::VectorXcd hs(RWG->ndofs), qs(P0->ndofs);
    for (int i = 0; i < RWG->ndofs; ++i)
    {
        hs[i] = hs_std[i];
    }
    for (int i = 0; i < P0->ndofs; ++i)
    {
        qs[i] = qs_std[i];
    }

    const int ne = RWG->ndofs, nv = P1->ndofs;
    const cplx iwmu(0.0, kOmega * mu);
    const cplx inv_iwmu0(0.0, 1.0 / (kOmega * mu0));

    Eigen::MatrixXcd A(ne + nv, ne + nv);
    A.topLeftCorner(ne, ne) = E;
    A.topRightCorner(ne, nv) = -iwmu * (Ac * G.toDense().cast<cplx>());
    A.bottomLeftCorner(nv, ne) = inv_iwmu0 * (B * D.toDense().cast<cplx>());
    A.bottomRightCorner(nv, nv) = W + (alpha * (m * m.transpose())).cast<cplx>();

    Eigen::VectorXcd rhs(ne + nv);
    rhs.head(ne) = -iwmu * (Ac * hs);
    rhs.tail(nv) = -B * qs;

    const Eigen::VectorXcd x = A.partialPivLu().solve(rhs);
    LowLevelResult out;
    out.e = x.head(ne);
    out.psi = x.tail(nv);
    const Eigen::VectorXcd h = hs - G.cast<cplx>() * out.psi;
    const cplx s = out.e.transpose() * (Tw.cast<cplx>() * (-h).conjugate());
    out.power = -0.5 * s.real();
    out.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return out;
}

double rel_diff_vec(const Eigen::VectorXcd& a, const std::vector<cplx>& b)
{
    double err = 0.0, nrm = 0.0;
    for (int i = 0; i < a.size(); ++i)
    {
        err += std::norm(a[i] - b[i]);
        nrm += std::norm(b[i]);
    }
    return std::sqrt(err / nrm);
}

} // namespace

// Fast check (runs in `mesh_bem_test --quick`): 128-triangle octasphere (~0.2 s),
// verifying low-level operator API vs solve_eddy3d for both analytical and line-mesh Biot-Savart.
TEST(sphere_loop_low_level_api_fast)
{
    CHECK(gen::octasphere(kSphereRadius, 2).num_cells() == 128);
    CHECK(gen::octasphere(kSphereRadius, 3).num_cells() == 512);
    CHECK(gen::octasphere(kSphereRadius, 4).num_cells() == 2048);
    CHECK(gen::octasphere(kSphereRadius, 5).num_cells() == 8192);

    const auto exact = compute_analytical();
    const FieldFn H_loop = loop_coil_field(vec3(0, 0, 0), vec3(0, 0, 1), kCoilRadius, kCoilCurrent);
    const Mesh coil_mesh = gen::circle(kCoilRadius, 256);
    const FieldFn H_line = line_mesh_coil_field(coil_mesh, kCoilCurrent);

    // Check line-mesh Biot-Savart vs analytical circular loop
    const std::vector<Vec3> pts = {vec3(0, 0, 0.10), vec3(0.08, 0, 0.06), vec3(0.05, 0.05, 0.08)};
    double bs_err = 0.0, bs_nrm = 0.0;
    for (const Vec3& p : pts)
    {
        const CVec3 a = H_loop(p), b = H_line(p);
        for (int d = 0; d < 3; ++d)
        {
            bs_err += std::norm(a[d] - b[d]);
            bs_nrm += std::norm(a[d]);
        }
    }
    CHECK(std::sqrt(bs_err / bs_nrm) < 1e-3);

    const Mesh sphere = gen::octasphere(kSphereRadius, 2); // 128 triangles
    EddyScene cfg;
    cfg.frequency = kFreq;
    cfg.conductors = {{.domain = 1, .sigma = kSigma, .mu_r = kMuR}};
    cfg.source = H_loop;
    HPsiOptions opt;
    opt.solver.hmatrix = false;
    const auto sol_loop = eddy3d_hpsi(sphere, cfg, opt);
    const auto low_loop = solve_low_level_dense(sphere, H_loop);

    CHECK(rel_diff_vec(low_loop.e, sol_loop.e) < 1e-6);
    CHECK(rel_diff_vec(low_loop.psi, sol_loop.psi) < 1e-6);
    CHECK_NEAR(low_loop.power, sol_loop.conductors[0].power, 1e-6 * low_loop.power);
    CHECK_NEAR(low_loop.power, exact.power, 0.15 * exact.power);

    // Line-mesh excitation matches analytical loop within 0.05%
    const auto low_line = solve_low_level_dense(sphere, H_line);
    CHECK_NEAR(low_line.power, low_loop.power, 5e-4 * low_loop.power);

    std::printf("    kappa = %.4f %+.4fi 1/m, 128 tri: P_low = %.3f W (exact %.3f W), %.2fs\n",
                exact.kappa.real(), exact.kappa.imag(), low_loop.power, exact.power, low_loop.seconds);
}

// Slow convergence study across 128, 512, 2048, 8192 triangles (octasphere levels 2..5).
SLOW_TEST(sphere_loop_convergence_low_level_and_eddy3d)
{
    const auto exact = compute_analytical();
    const double delta = 1.0 / exact.kappa.real();
    std::printf("    kappa = %.6f %+.6fi 1/m, delta = %.4f mm, P_exact = %.6f W\n",
                exact.kappa.real(), exact.kappa.imag(), delta * 1e3, exact.power);

    const FieldFn H_loop = loop_coil_field(vec3(0, 0, 0), vec3(0, 0, 1), kCoilRadius, kCoilCurrent);
    const std::vector<Vec3> eval_pts = {
        vec3(0.0, 0.0, 0.10), vec3(0.0, 0.0, -0.10), vec3(0.08, 0.0, 0.06),
        vec3(0.0, 0.09, -0.04), vec3(0.05, 0.05, 0.08),
    };
    std::vector<CVec3> Hr_exact;
    for (const Vec3& p : eval_pts)
    {
        Hr_exact.push_back(eval_reaction_H(p, exact.B));
    }

    double prev_err_P = 0.0, prev_err_Hr = 0.0;
    for (int level : {2, 3, 4, 5})
    {
        const Mesh sphere = gen::octasphere(kSphereRadius, level);
        EddyScene cfg;
        cfg.frequency = kFreq;
        cfg.conductors = {{.domain = 1, .sigma = kSigma, .mu_r = kMuR}};
        cfg.source = H_loop;
        HPsiOptions opt;
        opt.solver.hmatrix = (level >= 4);
        opt.solver.hopt.eps = 1e-6;
        opt.solver.gopt.tol = 1e-6;

        const auto sol = eddy3d_hpsi(sphere, cfg, opt);
        const double P_bem = sol.conductors[0].power;
        const double err_P = std::abs(P_bem - exact.power) / exact.power;

        const auto sample = sample_fields(sol, cfg, eval_pts, FieldPart::Reaction);
        double hr_e = 0.0, hr_n = 0.0;
        for (size_t i = 0; i < eval_pts.size(); ++i)
        {
            for (int d = 0; d < 3; ++d)
            {
                hr_e += std::norm(sample.H[i][d] - Hr_exact[i][d]);
                hr_n += std::norm(Hr_exact[i][d]);
            }
        }
        const double err_Hr = std::sqrt(hr_e / hr_n);

        double psi_e = 0.0, psi_n = 0.0;
        for (int i = 0; i < sol.p1->ndofs; ++i)
        {
            const cplx ex = eval_reaction_psi(sol.p1->dof_points[i], exact.B);
            psi_e += std::norm(sol.psi[i] - ex);
            psi_n += std::norm(ex);
        }
        const double err_psi = std::sqrt(psi_e / psi_n);

        double t_low = -1.0;
        if (level <= 3)
        {
            const auto low = solve_low_level_dense(sphere, H_loop);
            t_low = low.seconds;
            CHECK(rel_diff_vec(low.e, sol.e) < 1e-6);
            CHECK(rel_diff_vec(low.psi, sol.psi) < 1e-6);
            CHECK_NEAR(low.power, P_bem, 1e-6 * P_bem);
        }

        std::printf("    N=%4zu: P=%.4f W (err %.3e), err_Hr=%.3e, err_psi=%.3e, t_e3d=%.2fs",
                    sphere.num_cells(), P_bem, err_P, err_Hr, err_psi, sol.assembly_seconds + sol.solve_seconds);
        if (t_low >= 0.0)
        {
            std::printf(", t_low=%.2fs", t_low);
        }
        std::printf("\n");

        if (prev_err_P > 0.0)
        {
            CHECK(err_P < 0.4 * prev_err_P);
            CHECK(err_Hr < 0.4 * prev_err_Hr);
        }
        prev_err_P = err_P;
        prev_err_Hr = err_Hr;
    }
    CHECK(prev_err_P < 5e-3);
    CHECK(prev_err_Hr < 5e-3);
}
