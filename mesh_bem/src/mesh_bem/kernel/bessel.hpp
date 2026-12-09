#pragma once
// Modified Bessel functions K0, K1 of complex argument (Re z >= 0, z != 0): power series
// for |z| <= 2, Steed's continued fraction (Temme / Numerical Recipes "bessik",
// extended to complex z) otherwise. Accuracy ~1e-15 relative, checked against SciPy.
#include <mesh_bem/core/types.hpp>

#include <array>
#include <memory>
#include <vector>

namespace mesh_tools::bem
{
void bessel_k01(cplx z, cplx& k0, cplx& k1);

// K0, K1 along one ray z = s * direction (s > 0, Re direction >= 0, |direction| = 1), as
// needed by a 2D Helmholtz kernel G(r) = K0(gamma r) / (2 pi) with a fixed gamma. About
// 20x faster than bessel_k01, same accuracy (~1e-14 relative):
//   s <= 2        power series in q = z^2 / 4 with precomputed real coefficients (Horner)
//   2 < s <= 32   Chebyshev expansions of K_n(z) e^z on [2,4], [4,8], [8,16], [16,32],
//                 tabulated once per ray (from bessel_k01; 4 x 21 evaluations)
//   s > 32        asymptotic expansion K_n(z) ~ sqrt(pi / 2z) e^-z sum_k a_k(n) / z^k
class BesselK01Ray
{
  public:
    explicit BesselK01Ray(cplx direction);
    void eval(double s, cplx& k0, cplx& k1) const;

    static constexpr int degree = 20;   // Chebyshev degree per interval
    static constexpr int intervals = 4; // [2,4], [4,8], [8,16], [16,32]

  private:
    cplx direction_;
    // coefficients of K0 e^z and K1 e^z per interval
    std::array<std::array<cplx, degree + 1>, intervals> c0_, c1_;
};

// the small-argument series of bessel_k01 (|z| <= 2), Horner form
void bessel_k01_series(cplx z, cplx& k0, cplx& k1);
// I0, I1 (entire functions), power series / asymptotics
void bessel_i01(cplx z, cplx& i0, cplx& i1);
} // namespace mesh_tools::bem
