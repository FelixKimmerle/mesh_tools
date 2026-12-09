#include "bessel.hpp"

#include <cmath>

namespace mesh_tools::bem
{

static constexpr double euler_gamma = 0.57721566490153286060651209;

void bessel_i01(cplx z, cplx& i0, cplx& i1)
{
    // series converges everywhere; fine for the moderate |z| used in tests/analytics
    const cplx q = 0.25 * z * z;
    cplx t0 = 1.0, t1 = 0.5 * z;
    i0 = t0;
    i1 = t1;
    for (int m = 1; m < 500; ++m)
    {
        t0 *= q / double(m * m);
        t1 *= q / double(m * (m + 1));
        i0 += t0;
        i1 += t1;
        if (std::abs(t0) < 1e-17 * std::abs(i0) && std::abs(t1) < 1e-17 * std::abs(i1))
        {
            break;
        }
    }
}

namespace
{
// Real coefficients of the four power series in q = z^2 / 4 behind K0, K1 (|z| <= 2):
//   I0 = sum q^m / (m!)^2                       I1 = z/2 sum q^m / (m! (m+1)!)
//   P0 = sum H_m q^m / (m!)^2                    (H_m = 1 + 1/2 + ... + 1/m)
//   P1 = sum (psi(m+1) + psi(m+2)) q^m / (m! (m+1)!)
//   K0 = -(log(z/2) + gamma_E) I0 + P0,   K1 = 1/z + log(z/2) I1 - z/4 P1
// With |q| <= 1 the terms fall like 1/(m!)^2: 16 terms reach double precision.
struct SeriesCoefficients
{
    static constexpr int terms = 16;
    double i0[terms], i1[terms], p0[terms], p1[terms];
    SeriesCoefficients()
    {
        double fact_m = 1, fact_m1 = 1; // m!, (m+1)!
        double harmonic = 0, psi1 = -euler_gamma, psi2 = 1.0 - euler_gamma;
        for (int m = 0; m < terms; ++m)
        {
            if (m > 0)
            {
                fact_m *= m;
                harmonic += 1.0 / m;
                psi1 += 1.0 / m;
                psi2 += 1.0 / (m + 1);
            }
            fact_m1 = fact_m * (m + 1);
            i0[m] = 1.0 / (fact_m * fact_m);
            i1[m] = 1.0 / (fact_m * fact_m1);
            p0[m] = harmonic / (fact_m * fact_m);
            p1[m] = (psi1 + psi2) / (fact_m * fact_m1);
        }
    }
};
const SeriesCoefficients series_coefficients;

cplx horner(const double* c, int n, cplx q)
{
    cplx s = c[n - 1];
    for (int m = n - 2; m >= 0; --m)
    {
        s = s * q + c[m];
    }
    return s;
}

// a_k(n) of the asymptotic expansion: a_0 = 1, a_k = a_{k-1} (4 n^2 - (2k-1)^2) / (8 k)
struct AsymptoticCoefficients
{
    static constexpr int terms = 26;
    double a0[terms], a1[terms];
    AsymptoticCoefficients()
    {
        a0[0] = a1[0] = 1;
        for (int k = 1; k < terms; ++k)
        {
            const double odd2 = double(2 * k - 1) * (2 * k - 1);
            a0[k] = a0[k - 1] * (0 - odd2) / (8.0 * k);
            a1[k] = a1[k - 1] * (4 - odd2) / (8.0 * k);
        }
    }
};
const AsymptoticCoefficients asymptotic_coefficients;

constexpr double interval_lo[4] = {2, 4, 8, 16};
constexpr double interval_hi[4] = {4, 8, 16, 32};
} // namespace

void bessel_k01_series(cplx z, cplx& k0, cplx& k1)
{
    const SeriesCoefficients& c = series_coefficients;
    const cplx q = 0.25 * z * z;
    const cplx log_half_z = std::log(0.5 * z);
    const cplx i0 = horner(c.i0, c.terms, q);
    const cplx i1 = 0.5 * z * horner(c.i1, c.terms, q);
    k0 = -(log_half_z + euler_gamma) * i0 + horner(c.p0, c.terms, q);
    k1 = 1.0 / z + log_half_z * i1 - 0.25 * z * horner(c.p1, c.terms, q);
}

BesselK01Ray::BesselK01Ray(cplx direction) : direction_(direction / std::abs(direction))
{
    // Chebyshev interpolation at the Chebyshev points of the first kind:
    //   c_j = 2/(N+1) sum_l f(x_l) cos(j theta_l),  x_l = cos(theta_l), theta_l = pi (l+1/2)/(N+1)
    constexpr int n = degree + 1;
    for (int interval = 0; interval < intervals; ++interval)
    {
        const double lo = interval_lo[interval], hi = interval_hi[interval];
        std::array<cplx, n> f0, f1;
        for (int l = 0; l < n; ++l)
        {
            const double theta = pi * (l + 0.5) / n;
            const double s = 0.5 * (lo + hi) + 0.5 * (hi - lo) * std::cos(theta);
            const cplx z = s * direction_;
            cplx k0, k1;
            bessel_k01(z, k0, k1);
            f0[l] = k0 * std::exp(z);
            f1[l] = k1 * std::exp(z);
        }
        for (int j = 0; j < n; ++j)
        {
            cplx a = 0, b = 0;
            for (int l = 0; l < n; ++l)
            {
                const double w = std::cos(j * pi * (l + 0.5) / n);
                a += w * f0[l];
                b += w * f1[l];
            }
            c0_[interval][j] = (j == 0 ? 1.0 : 2.0) / n * a;
            c1_[interval][j] = (j == 0 ? 1.0 : 2.0) / n * b;
        }
    }
}

void BesselK01Ray::eval(double s, cplx& k0, cplx& k1) const
{
    const cplx z = s * direction_;
    if (s <= 2.0)
    {
        bessel_k01_series(z, k0, k1);
        return;
    }
    if (s > 32.0)
    {
        const AsymptoticCoefficients& a = asymptotic_coefficients;
        const cplx w = 1.0 / z;
        cplx sum0 = a.a0[a.terms - 1], sum1 = a.a1[a.terms - 1];
        for (int k = a.terms - 2; k >= 0; --k)
        {
            sum0 = sum0 * w + a.a0[k];
            sum1 = sum1 * w + a.a1[k];
        }
        const cplx prefactor = std::sqrt(pi / (2.0 * z)) * std::exp(-z);
        k0 = prefactor * sum0;
        k1 = prefactor * sum1;
        return;
    }
    const int interval = s <= 4 ? 0 : (s <= 8 ? 1 : (s <= 16 ? 2 : 3));
    const double lo = interval_lo[interval], hi = interval_hi[interval];
    const double x = (2 * s - lo - hi) / (hi - lo); // in [-1, 1]
    // Clenshaw recurrence for sum_j c_j T_j(x)
    cplx b1_0 = 0, b2_0 = 0, b1_1 = 0, b2_1 = 0;
    for (int j = degree; j >= 1; --j)
    {
        const cplx t0 = 2 * x * b1_0 - b2_0 + c0_[interval][j];
        const cplx t1 = 2 * x * b1_1 - b2_1 + c1_[interval][j];
        b2_0 = b1_0, b1_0 = t0;
        b2_1 = b1_1, b1_1 = t1;
    }
    const cplx decay = std::exp(-z);
    k0 = (x * b1_0 - b2_0 + c0_[interval][0]) * decay;
    k1 = (x * b1_1 - b2_1 + c1_[interval][0]) * decay;
}

void bessel_k01(cplx z, cplx& k0, cplx& k1)
{
    if (std::abs(z) <= 2.0)
    {
        const cplx q = 0.25 * z * z;
        const cplx lz = std::log(0.5 * z);
        cplx i0, i1;
        bessel_i01(z, i0, i1);
        // K0 = -(log(z/2) + gamma) I0 + sum_{m>=1} H_m q^m / (m!)^2
        cplx s0 = 0, t = 1.0;
        double h = 0;
        // K1 = 1/z + log(z/2) I1 - z/4 sum_{k>=0} (psi(k+1) + psi(k+2)) q^k / (k! (k+1)!)
        cplx s1 = 0, u = 1.0;
        double psi1 = -euler_gamma, psi2 = 1.0 - euler_gamma;
        s1 = (psi1 + psi2) * u;
        for (int m = 1; m < 60; ++m)
        {
            h += 1.0 / m;
            t *= q / double(m * m);
            s0 += h * t;
            u *= q / double(m * (m + 1));
            psi1 += 1.0 / m;
            psi2 += 1.0 / (m + 1);
            s1 += (psi1 + psi2) * u;
            if (std::abs(t) < 1e-18 && std::abs(u) < 1e-18)
            {
                break;
            }
        }
        k0 = -(lz + euler_gamma) * i0 + s0;
        k1 = 1.0 / z + lz * i1 - 0.25 * z * s1;
        return;
    }
    // Steed's algorithm for CF2 (nu = 0)
    const double eps = 1e-16;
    cplx b = 2.0 * (1.0 + z);
    cplx d = 1.0 / b;
    cplx h = d, delh = d;
    cplx q1 = 0.0, q2 = 1.0;
    const double a1 = 0.25;
    cplx q = a1, c = a1;
    double a = -a1;
    cplx s = 1.0 + q * delh;
    for (int i = 2; i < 100000; ++i)
    {
        a -= 2 * (i - 1);
        c = -a * c / double(i);
        const cplx qnew = (q1 - b * q2) / a;
        q1 = q2;
        q2 = qnew;
        q += c * qnew;
        b += 2.0;
        d = 1.0 / (b + a * d);
        delh = (b * d - 1.0) * delh;
        h += delh;
        const cplx dels = q * delh;
        s += dels;
        if (std::abs(dels) < eps * std::abs(s))
        {
            break;
        }
    }
    h = a1 * h;
    k0 = std::sqrt(pi / (2.0 * z)) * std::exp(-z) / s;
    k1 = k0 * (z + 0.5 - h) / z;
}

} // namespace mesh_tools::bem
