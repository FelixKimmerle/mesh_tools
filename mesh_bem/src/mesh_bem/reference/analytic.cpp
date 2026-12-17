#include "analytic.hpp"

#include <mesh_bem/kernel/kernels.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace mesh_tools::bem::reference
{

namespace
{
constexpr double pi = std::numbers::pi;

// spherical coordinates of x: r, cos theta, sin theta, phi
struct Spherical
{
    double r, c, s, phi;
};
Spherical spherical(const Vec3& x)
{
    const double r = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
    const double c = std::clamp(x[2] / r, -1.0, 1.0);
    return {r, c, std::sqrt(std::max(0.0, 1.0 - c * c)), std::atan2(x[1], x[0])};
}

// P_l(c) and dP_l/dc for l = 0 .. L
void legendre(int L, double c, std::vector<double>& P, std::vector<double>& dP)
{
    P.assign(L + 1, 0.0);
    dP.assign(L + 1, 0.0);
    P[0] = 1.0;
    if (L >= 1)
    {
        P[1] = c;
        dP[1] = 1.0;
    }
    for (int l = 2; l <= L; ++l)
    {
        P[l] = ((2 * l - 1) * c * P[l - 1] - (l - 1) * P[l - 2]) / l;
        dP[l] = ((2 * l - 1) * (P[l - 1] + c * dP[l - 1]) - (l - 1) * dP[l - 2]) / l;
    }
}

CVec3 e_r(const Spherical& p)
{
    return CVec3{p.s * std::cos(p.phi), p.s * std::sin(p.phi), p.c};
}
CVec3 e_theta(const Spherical& p)
{
    return CVec3{p.c * std::cos(p.phi), p.c * std::sin(p.phi), -p.s};
}
CVec3 e_phi(const Spherical& p)
{
    return CVec3{-std::sin(p.phi), std::cos(p.phi), 0.0};
}

SphereSolution solve(double a, double sigma, double mu_r, double omega, double mu0, std::vector<cplx> A)
{
    SphereSolution s;
    s.a = a, s.sigma = sigma, s.mu_r = mu_r, s.omega = omega, s.mu0 = mu0;
    s.k = wavenumber_from_k2(cplx(0, -omega * mu_r * mu0 * sigma));
    const cplx ka = s.k * a;
    const int L = int(A.size()) - 1;
    s.B.assign(L + 1, 0.0);
    for (int l = 1; l <= L; ++l)
    {
        // r_l = j_l(ka) / j_{l-1}(ka) by a backward continued fraction; g_l = ka / r_l - l
        cplx rl = 0.0;
        for (int n = l + 80; n >= l; --n)
        {
            rl = ka / (2.0 * n + 1.0 - ka * rl);
        }
        const cplx g = ka / rl - double(l);
        s.B[l] = -A[l] * std::pow(a, 2 * l + 1) * (double(l) * (mu_r * (l + 1) - g)) / (double(l + 1) * (mu_r * l + g));
    }
    s.A = std::move(A);
    return s;
}
} // namespace

double SphereSolution::losses() const
{
    double sum = 0;
    for (size_t l = 1; l < A.size(); ++l)
    {
        sum += std::imag(std::conj(A[l]) * B[l]);
    }
    return 2 * pi * omega * mu0 * sum;
}

std::vector<cplx> SphereSolution::psi_reaction(const std::vector<Vec3>& x) const
{
    const int L = int(B.size()) - 1;
    std::vector<cplx> out(x.size(), 0.0);
    std::vector<double> P, dP;
    for (size_t i = 0; i < x.size(); ++i)
    {
        const Spherical p = spherical(x[i]);
        legendre(L, p.c, P, dP);
        for (int l = 1; l <= L; ++l)
        {
            out[i] += B[l] * std::pow(p.r, -l - 1) * P[l];
        }
    }
    return out;
}

std::vector<CVec3> SphereSolution::H_reaction(const std::vector<Vec3>& x) const
{
    const int L = int(B.size()) - 1;
    std::vector<CVec3> out(x.size());
    std::vector<double> P, dP;
    for (size_t i = 0; i < x.size(); ++i)
    {
        const Spherical p = spherical(x[i]);
        legendre(L, p.c, P, dP);
        cplx Hr = 0, Ht = 0;
        for (int l = 1; l <= L; ++l)
        {
            const double rl2 = std::pow(p.r, -l - 2);
            Hr += double(l + 1) * B[l] * rl2 * P[l];
            Ht += B[l] * rl2 * p.s * dP[l];
        }
        const CVec3 er = e_r(p), et = e_theta(p);
        for (int d = 0; d < 3; ++d)
        {
            out[i][d] = Hr * er[d] + Ht * et[d];
        }
    }
    return out;
}

void SphereSolution::surface_traces(const std::vector<Vec3>& x, std::vector<CVec3>& E_t, std::vector<CVec3>& H_t) const
{
    const int L = int(B.size()) - 1;
    E_t.assign(x.size(), CVec3{});
    H_t.assign(x.size(), CVec3{});
    std::vector<double> P, dP;
    for (size_t i = 0; i < x.size(); ++i)
    {
        const Spherical p = spherical(x[i]);
        legendre(L, p.c, P, dP);
        cplx Ephi = 0, Htheta = 0;
        for (int l = 1; l <= L; ++l)
        {
            const double dP_dtheta = -p.s * dP[l];
            Htheta += -(A[l] * std::pow(a, l - 1) + B[l] * std::pow(a, -l - 2)) * dP_dtheta;
            const cplx c = cplx(0, -omega * mu0) * a / double(l * (l + 1)) *
                           (double(l) * A[l] * std::pow(a, l - 1) - double(l + 1) * B[l] * std::pow(a, -l - 2));
            Ephi += c * dP_dtheta;
        }
        const CVec3 ep = e_phi(p), et = e_theta(p);
        for (int d = 0; d < 3; ++d)
        {
            E_t[i][d] = Ephi * ep[d];
            H_t[i][d] = Htheta * et[d];
        }
    }
}

SphereSolution sphere_in_uniform_field(double a, double sigma, double mu_r, double omega, cplx H0, double mu0, int L)
{
    std::vector<cplx> A(std::max(L, 1) + 1, 0.0);
    A[1] = -H0; // psi_s = -H0 z = -H0 r P_1
    return solve(a, sigma, mu_r, omega, mu0, std::move(A));
}

SphereSolution sphere_in_loop_coil(double a, double sigma, double mu_r, double omega, double R, double z0, cplx I,
                                   double mu0, int L)
{
    // Taylor coefficients of the on-axis field H_z(z) = I R^2 / (2 (R^2 + (z - z0)^2)^(3/2)) at 0
    // (Cauchy integral on a circle of half the distance to the singularities)
    const double rho = 0.5 * std::hypot(R, z0);
    const int M = 512;
    std::vector<cplx> coef(L + 1, 0.0);
    for (int j = 0; j < M; ++j)
    {
        const double t = 2 * pi * j / M;
        const cplx z = rho * std::exp(cplx(0, t));
        const cplx h = I * R * R / (2.0 * std::pow(R * R + (z - z0) * (z - z0), 1.5));
        for (int n = 0; n <= L; ++n)
        {
            coef[n] += h * std::exp(cplx(0, -n * t)) / double(M) / std::pow(rho, n);
        }
    }
    // on the axis H_z = -d psi_s / dz = -sum_l l A_l z^(l-1)
    std::vector<cplx> A(L + 1, 0.0);
    for (int l = 1; l <= L; ++l)
    {
        A[l] = -coef[l - 1] / double(l);
    }
    return solve(a, sigma, mu_r, omega, mu0, std::move(A));
}

RingCircuit ring_in_axial_field(double R, double r, double sigma, double omega, cplx H0, double mu0)
{
    RingCircuit c;
    c.R_dc = 2 * pi * R / (sigma * pi * r * r);
    c.L = mu0 * R * (std::log(8 * R / r) - 1.75);
    c.current = cplx(0, -omega * mu0 * pi * R * R) * H0 / cplx(c.R_dc, omega * c.L);
    c.losses = 0.5 * c.R_dc * std::norm(c.current);
    return c;
}

} // namespace mesh_tools::bem::reference
