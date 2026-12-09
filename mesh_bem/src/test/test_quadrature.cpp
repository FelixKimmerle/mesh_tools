#include "test.hpp"

#include <mesh_bem/quadrature/rules.hpp>

using namespace mesh_tools::bem;

TEST(gauss_legendre_exact)
{
    for (int n = 1; n <= 12; ++n)
    {
        const auto& g = quad::gauss_legendre(n);
        for (int p = 0; p <= 2 * n - 1; ++p)
        {
            double s = 0;
            for (size_t i = 0; i < g.size(); ++i)
            {
                s += g.w[i] * std::pow(g.x[i], p);
            }
            CHECK_NEAR(s, 1.0 / (p + 1), 1e-14);
        }
    }
}

TEST(graded_gauss_log)
{
    const auto& g = quad::graded_gauss(16, 18);
    double s = 0;
    for (size_t i = 0; i < g.size(); ++i)
    {
        s += g.w[i] * std::log(g.x[i]);
    }
    CHECK_NEAR(s, -1.0, 1e-11);
}

static double tri_monomial(int a, int b)
{
    // int_T x^a y^b = a! b! / (a+b+2)!
    return std::tgamma(a + 1) * std::tgamma(b + 1) / std::tgamma(a + b + 3);
}

TEST(triangle_rules_exact)
{
    for (int deg = 1; deg <= 14; ++deg)
    {
        const auto& r = quad::triangle(deg);
        for (int a = 0; a <= deg; ++a)
        {
            for (int b = 0; a + b <= deg; ++b)
            {
                double s = 0;
                for (size_t i = 0; i < r.size(); ++i)
                {
                    s += r.w[i] * std::pow(r.x[i][0], a) * std::pow(r.x[i][1], b);
                }
                CHECK_NEAR(s, tri_monomial(a, b), 1e-13);
            }
        }
    }
}

// The Sauter–Schwab maps must cover T x T exactly once: check polynomials of x and y.
TEST(sauter_schwab_polynomials)
{
    using quad::Adjacency;
    for (auto a : {Adjacency::Vertex, Adjacency::Edge, Adjacency::Coincident})
    {
        const auto& r = quad::sauter_schwab_triangle(a, 6);
        for (int p = 0; p <= 2; ++p)
        {
            for (int q = 0; q <= 2; ++q)
            {
                for (int s = 0; s <= 1; ++s)
                {
                    for (int u = 0; u <= 1; ++u)
                    {
                        double sum = 0;
                        for (size_t i = 0; i < r.size(); ++i)
                        {
                            sum += r.w[i] * std::pow(r.x[i][0], p) * std::pow(r.x[i][1], q) * std::pow(r.y[i][0], s) *
                                   std::pow(r.y[i][1], u);
                        }
                        CHECK_NEAR(sum, tri_monomial(p, q) * tri_monomial(s, u), 1e-12);
                    }
                }
            }
        }
    }
}

// Vertex / edge rules: the singular point set must be where the cells touch. With
// x(0,0) = y(0,0) (vertex) the integral of 1/|x-y| over two triangles in different
// planes converges fast; compare against a much finer rule.
TEST(sauter_schwab_singular_convergence)
{
    using quad::Adjacency;
    auto run = [](Adjacency a, int n) {
        const auto& r = quad::sauter_schwab_triangle(a, n);
        // physical maps: triangle X = (0,0,0),(1,0,0),(0,1,0)
        //                triangle Y shares vertex 0 (and edge 0-1 for Edge)
        Vec3 X0 = vec3(0, 0, 0), X1 = vec3(1, 0, 0), X2 = vec3(0, 1, 0);
        Vec3 Y0 = X0, Y1 = a == Adjacency::Vertex ? vec3(-1, 0, 0.3) : X1, Y2 = vec3(0.2, -0.8, 0.5);
        if (a == Adjacency::Coincident)
        {
            Y1 = X1, Y2 = X2;
        }
        double s = 0;
        for (size_t i = 0; i < r.size(); ++i)
        {
            const Vec3 x = X0 + r.x[i][0] * (X1 - X0) + r.x[i][1] * (X2 - X0);
            const Vec3 y = Y0 + r.y[i][0] * (Y1 - Y0) + r.y[i][1] * (Y2 - Y0);
            s += r.w[i] / norm(x - y);
        }
        return s;
    };
    for (auto a : {Adjacency::Vertex, Adjacency::Edge, Adjacency::Coincident})
    {
        const double ref = run(a, 16);
        CHECK_NEAR(run(a, 5), ref, 5e-5 * std::abs(ref));
        CHECK_NEAR(run(a, 10), ref, 1e-8 * std::abs(ref));
    }
}

TEST(segment_pair_rules)
{
    using quad::Adjacency;
    // coincident: int int log|s-t| = -3/2
    {
        const auto& r = quad::segment_pair(Adjacency::Coincident, 8);
        double s = 0, one = 0;
        for (size_t i = 0; i < r.size(); ++i)
        {
            s += r.w[i] * std::log(std::abs(r.x[i] - r.y[i])), one += r.w[i];
        }
        CHECK_NEAR(one, 1.0, 1e-13);
        CHECK_NEAR(s, -1.5, 1e-9);
    }
    // vertex, collinear continuation: int int log(s+t) = 2 log 2 - 3/2
    {
        const auto& r = quad::segment_pair(Adjacency::Vertex, 8);
        double s = 0;
        for (size_t i = 0; i < r.size(); ++i)
        {
            s += r.w[i] * std::log(r.x[i] + r.y[i]);
        }
        CHECK_NEAR(s, 2 * std::log(2.0) - 1.5, 1e-9);
    }
}
