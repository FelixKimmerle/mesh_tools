#include "rules.hpp"

#include <array>
#include <atomic>
#include <cmath>
#include <map>
#include <mutex>

namespace mesh_tools::bem::quad
{

namespace
{
std::recursive_mutex cache_mutex; // rules are built from other cached rules

Rule1D make_gauss(int n)
{
    // Newton iteration on the Legendre polynomial on [-1,1], then mapped to [0,1].
    Rule1D r;
    r.x.resize(n);
    r.w.resize(n);
    for (int i = 0; i < n; ++i)
    {
        double z = std::cos(pi * (i + 0.75) / (n + 0.5));
        double dp = 0;
        for (int it = 0; it < 100; ++it)
        {
            double p0 = 1, p1 = 0;
            for (int j = 1; j <= n; ++j)
            {
                const double p2 = p1;
                p1 = p0;
                p0 = ((2.0 * j - 1.0) * z * p1 - (j - 1.0) * p2) / j;
            }
            dp = n * (z * p0 - p1) / (z * z - 1.0);
            const double dz = p0 / dp;
            z -= dz;
            if (std::abs(dz) < 1e-16)
            {
                break;
            }
        }
        {
            double p0 = 1, p1 = 0;
            for (int j = 1; j <= n; ++j)
            {
                const double p2 = p1;
                p1 = p0;
                p0 = ((2.0 * j - 1.0) * z * p1 - (j - 1.0) * p2) / j;
            }
            dp = n * (z * p0 - p1) / (z * z - 1.0);
        }
        r.x[n - 1 - i] = 0.5 * (1.0 + z);
        r.w[n - 1 - i] = 1.0 / ((1.0 - z * z) * dp * dp); // 2/((1-z^2)p'^2) * 1/2
    }
    return r;
}

// Rules are built on first use and then looked up lock-free: `table[key]` holds a
// pointer to the finished rule (published with release / acquire ordering). The lookup
// happens once per pair of cells, so it must not take a lock.
template <class R, size_t N, class Make>
const R& lookup(std::array<std::atomic<const R*>, N>& table, int key, Make make)
{
    MESH_BEM_CHECK(key >= 0 && size_t(key) < N, "quadrature order out of range");
    if (const R* p = table[key].load(std::memory_order_acquire))
    {
        return *p;
    }
    std::lock_guard lock(cache_mutex);
    if (const R* p = table[key].load(std::memory_order_relaxed))
    {
        return *p;
    }
    const R* p = new R(make()); // lives as long as the program
    table[key].store(p, std::memory_order_release);
    return *p;
}

template <class Map, class Key, class Make> const auto& cached(Map& m, const Key& k, Make make)
{
    std::lock_guard lock(cache_mutex);
    auto it = m.find(k);
    if (it == m.end())
    {
        it = m.emplace(k, make()).first;
    }
    return it->second; // std::map nodes are stable
}

Rule2D symmetric_triangle(int degree)
{
    Rule2D r;
    auto add = [&](double x, double y, double w) {
        r.x.push_back(vec2(x, y));
        r.w.push_back(0.5 * w); // weights below are normalised to area 1
    };
    auto orbit3 = [&](double a, double w) {
        const double b = 1.0 - 2.0 * a;
        add(a, a, w);
        add(b, a, w);
        add(a, b, w);
    };
    if (degree <= 1)
    {
        add(1.0 / 3, 1.0 / 3, 1.0);
    }
    else if (degree == 2)
    {
        orbit3(1.0 / 6, 1.0 / 3);
    }
    else if (degree <= 4)
    {
        orbit3(0.445948490915965, 0.223381589678011);
        orbit3(0.091576213509771, 0.109951743655322);
    }
    else
    {
        const double s15 = std::sqrt(15.0);
        add(1.0 / 3, 1.0 / 3, 0.225);
        orbit3((6.0 - s15) / 21.0, (155.0 - s15) / 1200.0);
        orbit3((6.0 + s15) / 21.0, (155.0 + s15) / 1200.0);
    }
    return r;
}

Rule2D collapsed_triangle(int n)
{
    // Duffy: x = u, y = (1-u) v, dA = (1-u) du dv. Exact for total degree 2n-2.
    const auto& g = gauss_legendre(n);
    Rule2D r;
    for (int i = 0; i < n; ++i)
    {
        for (int j = 0; j < n; ++j)
        {
            const double u = g.x[i], v = g.x[j];
            r.x.push_back(vec2(u, (1.0 - u) * v));
            r.w.push_back(g.w[i] * g.w[j] * (1.0 - u));
        }
    }
    return r;
}

// Sauter–Schwab, book "Boundary Element Methods" (2011), Sect. 5.2.1. The formulas use
// the reference triangle {0 <= y <= x <= 1}; we convert to the standard one by
// (x, y) -> (x - y, y), which maps (0,0),(1,0),(1,1) to (0,0),(1,0),(0,1) with unit
// Jacobian, so the vertex/edge conventions are preserved.
PairRule2D make_sauter_schwab(Adjacency a, int n)
{
    const auto& g = gauss_legendre(n);
    PairRule2D r;
    auto push = [&](double x1, double x2, double y1, double y2, double w) {
        r.x.push_back(vec2(x1 - x2, x2));
        r.y.push_back(vec2(y1 - y2, y2));
        r.w.push_back(w);
    };
    for (int i0 = 0; i0 < n; ++i0)
    {
        for (int i1 = 0; i1 < n; ++i1)
        {
            for (int i2 = 0; i2 < n; ++i2)
            {
                for (int i3 = 0; i3 < n; ++i3)
                {
                    const double xi = g.x[i0], e1 = g.x[i1], e2 = g.x[i2], e3 = g.x[i3];
                    const double w = g.w[i0] * g.w[i1] * g.w[i2] * g.w[i3];
                    switch (a)
                    {
                    case Adjacency::Coincident: {
                        const double wc = w * xi * xi * xi * e1 * e1 * e2;
                        push(xi, xi * (1 - e1 + e1 * e2), xi * (1 - e1 * e2 * e3), xi * (1 - e1), wc);
                        push(xi * (1 - e1 * e2 * e3), xi * (1 - e1), xi, xi * (1 - e1 + e1 * e2), wc);
                        push(xi, xi * e1 * (1 - e2 + e2 * e3), xi * (1 - e1 * e2), xi * e1 * (1 - e2), wc);
                        push(xi * (1 - e1 * e2), xi * e1 * (1 - e2), xi, xi * e1 * (1 - e2 + e2 * e3), wc);
                        push(xi * (1 - e1 * e2 * e3), xi * e1 * (1 - e2 * e3), xi, xi * e1 * (1 - e2), wc);
                        push(xi, xi * e1 * (1 - e2), xi * (1 - e1 * e2 * e3), xi * e1 * (1 - e2 * e3), wc);
                        break;
                    }
                    case Adjacency::Edge: {
                        const double w1 = w * xi * xi * xi * e1 * e1;
                        const double w2 = w1 * e2;
                        push(xi, xi * e1 * e3, xi * (1 - e1 * e2), xi * e1 * (1 - e2), w1);
                        push(xi, xi * e1, xi * (1 - e1 * e2 * e3), xi * e1 * e2 * (1 - e3), w2);
                        push(xi * (1 - e1 * e2), xi * e1 * (1 - e2), xi, xi * e1 * e2 * e3, w2);
                        push(xi * (1 - e1 * e2 * e3), xi * e1 * e2 * (1 - e3), xi, xi * e1, w2);
                        push(xi * (1 - e1 * e2 * e3), xi * e1 * (1 - e2 * e3), xi, xi * e1 * e2, w2);
                        break;
                    }
                    case Adjacency::Vertex: {
                        const double wv = w * xi * xi * xi * e2;
                        push(xi, xi * e1, xi * e2, xi * e2 * e3, wv);
                        push(xi * e2, xi * e2 * e3, xi, xi * e1, wv);
                        break;
                    }
                    default:
                        break;
                    }
                }
            }
        }
    }
    return r;
}

PairRule1D make_segment_pair(Adjacency a, int n)
{
    PairRule1D r;
    const auto& gg = graded_gauss(2 * n + 2, std::min(2 * n + 2, 10), 0.15);
    const auto& g = gauss_legendre(n);
    if (a == Adjacency::Coincident)
    {
        // (s,t) in [0,1]^2 split at the diagonal; t = s(1-w) and s = t(1-w): weight s.
        for (size_t i = 0; i < gg.size(); ++i)
        {
            for (size_t j = 0; j < gg.size(); ++j)
            {
                const double s = gg.x[i], w = gg.x[j];
                const double wt = gg.w[i] * gg.w[j] * s;
                r.x.push_back(s), r.y.push_back(s * (1 - w)), r.w.push_back(wt);
                r.x.push_back(s * (1 - w)), r.y.push_back(s), r.w.push_back(wt);
            }
        }
    }
    else if (a == Adjacency::Vertex)
    {
        // singular at (0,0): t = s u (t < s) and s = t u.
        for (size_t i = 0; i < gg.size(); ++i)
        {
            for (size_t j = 0; j < g.size(); ++j)
            {
                const double s = gg.x[i], u = g.x[j];
                const double wt = gg.w[i] * g.w[j] * s;
                r.x.push_back(s), r.y.push_back(s * u), r.w.push_back(wt);
                r.x.push_back(s * u), r.y.push_back(s), r.w.push_back(wt);
            }
        }
    }
    else
    {
        for (size_t i = 0; i < g.size(); ++i)
        {
            for (size_t j = 0; j < g.size(); ++j)
            {
                r.x.push_back(g.x[i]), r.y.push_back(g.x[j]), r.w.push_back(g.w[i] * g.w[j]);
            }
        }
    }
    return r;
}

} // namespace

const Rule1D& gauss_legendre(int n)
{
    static std::array<std::atomic<const Rule1D*>, 128> table{};
    return lookup(table, n, [n] { return make_gauss(n); });
}

const Rule1D& graded_gauss(int n, int levels, double sigma)
{
    static std::map<std::tuple<int, int, double>, Rule1D> cache;
    return cached(cache, std::tuple{n, levels, sigma}, [&] {
        // gauss_legendre takes the lock too: build it before (it is cached afterwards)
        // hp-grading: n points on the largest interval, one less on each smaller one
        Rule1D r;
        double hi = 1.0;
        for (int k = 0; k <= levels; ++k)
        {
            const double lo = (k == levels) ? 0.0 : hi * sigma;
            const Rule1D g = make_gauss(std::max(2, n - k));
            for (size_t i = 0; i < g.size(); ++i)
            {
                r.x.push_back(lo + (hi - lo) * g.x[i]);
                r.w.push_back((hi - lo) * g.w[i]);
            }
            hi = lo;
        }
        return r;
    });
}

const Rule2D& triangle(int degree)
{
    static std::array<std::atomic<const Rule2D*>, 128> table{};
    degree = std::max(degree, 1);
    return lookup(table, degree, [degree] {
        return degree <= 5 ? symmetric_triangle(degree) : collapsed_triangle((degree + 2) / 2 + 1);
    });
}

const Rule2D& square(int n)
{
    static std::array<std::atomic<const Rule2D*>, 64> table{};
    return lookup(table, n, [n] {
        const auto& g = gauss_legendre(n);
        Rule2D r;
        for (int i = 0; i < n; ++i)
        {
            for (int j = 0; j < n; ++j)
            {
                r.x.push_back(vec2(g.x[i], g.x[j]));
                r.w.push_back(g.w[i] * g.w[j]);
            }
        }
        return r;
    });
}

const Rule2D& segment(int n)
{
    static std::array<std::atomic<const Rule2D*>, 128> table{};
    return lookup(table, n, [n] {
        const auto& g = gauss_legendre(n);
        Rule2D r;
        for (int i = 0; i < n; ++i)
        {
            r.x.push_back(vec2(g.x[i], 0.0));
            r.w.push_back(g.w[i]);
        }
        return r;
    });
}

const PairRule2D& sauter_schwab_triangle(Adjacency a, int n)
{
    static std::array<std::atomic<const PairRule2D*>, 4 * 32> table{};
    MESH_BEM_CHECK(n > 0 && n < 32, "Sauter-Schwab order out of range");
    return lookup(table, int(a) * 32 + n, [a, n] { return make_sauter_schwab(a, n); });
}

const PairRule1D& segment_pair(Adjacency a, int n)
{
    static std::array<std::atomic<const PairRule1D*>, 4 * 32> table{};
    MESH_BEM_CHECK(n > 0 && n < 32, "segment rule order out of range");
    return lookup(table, int(a) * 32 + n, [a, n] { return make_segment_pair(a, n); });
}

} // namespace mesh_tools::bem::quad
