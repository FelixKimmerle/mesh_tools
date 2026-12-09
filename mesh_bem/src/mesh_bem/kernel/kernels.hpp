#pragma once
// Fundamental solutions. Each kernel provides, for d = x - y and r = |d|,
//   eval(r, G, dG_over_r):
//     G            the fundamental solution G(r)
//     dG_over_r    G'(r) / r, so that grad_x G = dG_over_r * d  and grad_y G = -dG_over_r * d
//   k2             k^2 of the PDE  -Laplace u - k^2 u = 0  (used by hypersingular forms)
//
//   Laplace3     G = 1/(4 pi r)
//   Helmholtz3   G = exp(i k r)/(4 pi r)        k complex, Im k >= 0
//                (eddy currents: k^2 = -i omega mu sigma)
//   Laplace2     G = -log(r)/(2 pi)
//   Helmholtz2   G = (i/4) H0(k r) = K0(-i k r)/(2 pi)
#include <mesh_bem/core/vec.hpp>
#include <mesh_bem/kernel/bessel.hpp>

namespace mesh_tools::bem
{

struct Laplace3
{
    using T = double;
    static constexpr int dim = 3;
    double k2 = 0;
    void eval(double r, T& G, T& dG_over_r) const
    {
        G = 1.0 / (4 * pi * r);
        dG_over_r = -G / (r * r);
    }
};

struct Helmholtz3
{
    using T = cplx;
    static constexpr int dim = 3;
    cplx k{};
    cplx k2{};
    explicit Helmholtz3(cplx k_ = {}) : k(k_), k2(k_ * k_)
    {
    }
    void eval(double r, T& G, T& dG_over_r) const
    {
        G = std::exp(cplx(0, 1) * k * r) / (4 * pi * r);
        dG_over_r = G * (cplx(0, 1) * k - 1.0 / r) / r;
    }
};

struct Laplace2
{
    using T = double;
    static constexpr int dim = 2;
    double k2 = 0;
    void eval(double r, T& G, T& dG_over_r) const
    {
        G = -std::log(r) / (2 * pi);
        dG_over_r = -1.0 / (2 * pi * r * r);
    }
};

struct Helmholtz2
{
    using T = cplx;
    static constexpr int dim = 2;
    cplx k{};
    cplx k2{};
    cplx gamma{}; // -i k, Re gamma >= 0
    // K0, K1 along the ray gamma r (r > 0): fast tabulated evaluation, shared by copies
    std::shared_ptr<const BesselK01Ray> bessel;
    double gamma_abs = 0;
    explicit Helmholtz2(cplx k_ = {}) : k(k_), k2(k_ * k_), gamma(cplx(0, -1) * k_), gamma_abs(std::abs(gamma))
    {
        if (gamma_abs > 0)
        {
            bessel = std::make_shared<const BesselK01Ray>(gamma);
        }
    }
    void eval(double r, T& G, T& dG_over_r) const
    {
        cplx k0, k1;
        bessel->eval(gamma_abs * r, k0, k1);
        G = k0 / (2 * pi);
        dG_over_r = -gamma * k1 / (2 * pi * r); // d/dr K0(gamma r) = -gamma K1(gamma r)
    }
};

// the root of k^2 with Im k >= 0 (decaying / outgoing)
inline cplx wavenumber_from_k2(cplx k2)
{
    cplx k = std::sqrt(k2);
    if (k.imag() < 0 || (k.imag() == 0 && k.real() < 0))
    {
        k = -k;
    }
    return k;
}

} // namespace mesh_tools::bem
