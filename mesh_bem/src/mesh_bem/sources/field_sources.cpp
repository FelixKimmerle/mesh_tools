#include "field_sources.hpp"

#include <mesh_bem/quadrature/rules.hpp>

namespace mesh_tools::bem
{

FieldFn uniform_field(CVec3 H0)
{
    return [H0](const Vec3&) { return H0; };
}

void elliptic_ke(double m, double& K, double& E)
{
    // arithmetic-geometric mean (Abramowitz & Stegun 17.6)
    double a = 1.0, b = std::sqrt(1.0 - m), c = std::sqrt(m);
    double sum = 0.5 * c * c, pow2 = 0.5;
    for (int i = 0; i < 64 && std::abs(c) > 1e-16; ++i)
    {
        const double an = 0.5 * (a + b);
        c = 0.5 * (a - b);
        b = std::sqrt(a * b);
        a = an;
        pow2 *= 2;
        sum += pow2 * c * c;
    }
    K = pi / (2 * a);
    E = K * (1.0 - sum);
}

FieldFn loop_coil_field(Vec3 center, Vec3 axis, double R, cplx I)
{
    axis = normalized(axis);
    // local frame: e3 = axis
    Vec3 e1 = std::abs(axis[0]) < 0.9 ? vec3(1, 0, 0) : vec3(0, 1, 0);
    e1 = normalized(e1 - dot(e1, axis) * axis);
    const Vec3 e2 = cross(axis, e1);
    return [=](const Vec3& x) {
        const Vec3 d = x - center;
        const double z = dot(d, axis);
        const Vec3 radial = d - z * axis;
        const double rho = norm(radial);
        // Simpson et al., "Simple analytic expressions for the magnetic field of a
        // circular current loop" (NASA, 2001), with H = B / mu0
        const double r2 = rho * rho + z * z;
        const double alpha2 = R * R + r2 - 2 * R * rho;
        const double beta2 = R * R + r2 + 2 * R * rho;
        const double beta = std::sqrt(beta2);
        const double m = 1.0 - alpha2 / beta2;
        double K, E;
        elliptic_ke(m, K, E);
        const double c = 1.0 / pi; // mu0 I / pi divided by mu0
        const double hz = c / (2 * alpha2 * beta) * ((R * R - r2) * E + alpha2 * K);
        double hrho = 0;
        if (rho > 1e-14 * R)
        {
            hrho = c * z / (2 * alpha2 * beta * rho) * ((R * R + r2) * E - alpha2 * K);
        }
        const Vec3 er = rho > 1e-14 * R ? (1.0 / rho) * radial : Vec3{};
        const Vec3 h = hrho * er + hz * axis;
        (void)e2;
        return CVec3{{I * h[0], I * h[1], I * h[2]}};
    };
}

FieldFn uniform_field_potential(CVec3 H0)
{
    return [H0](const Vec3& x) {
        return CVec3{{0.5 * (H0[1] * x[2] - H0[2] * x[1]), 0.5 * (H0[2] * x[0] - H0[0] * x[2]),
                      0.5 * (H0[0] * x[1] - H0[1] * x[0])}};
    };
}

FieldFn loop_coil_potential(Vec3 center, Vec3 axis, double R, cplx I)
{
    axis = normalized(axis);
    return [=](const Vec3& x) {
        const Vec3 d = x - center;
        const double z = dot(d, axis);
        const Vec3 radial = d - z * axis;
        const double rho = norm(radial);
        if (rho < 1e-14 * R)
        {
            return CVec3{};
        }
        // A_phi = 1/(pi k) sqrt(R/rho) [(1 - k^2/2) K - E],  k^2 = 4 R rho / ((R + rho)^2 + z^2)
        // (Jackson, Classical Electrodynamics, Sect. 5.5, divided by mu0)
        const double m = 4 * R * rho / ((R + rho) * (R + rho) + z * z);
        double K, E;
        elliptic_ke(m, K, E);
        const double k = std::sqrt(m);
        const double aphi = 1.0 / (pi * k) * std::sqrt(R / rho) * ((1 - 0.5 * m) * K - E);
        const Vec3 ephi = (1.0 / rho) * cross(axis, radial);
        return CVec3{{I * aphi * ephi[0], I * aphi * ephi[1], I * aphi * ephi[2]}};
    };
}

FieldFn sum_fields(std::vector<FieldFn> fs)
{
    return [fs = std::move(fs)](const Vec3& x) {
        CVec3 h{};
        for (const auto& f : fs)
        {
            h += f(x);
        }
        return h;
    };
}

FieldFn polygon_coil_field(std::vector<Vec3> pts, cplx I)
{
    return [pts = std::move(pts), I](const Vec3& x) {
        // straight segment a->b: H = I/(4 pi) (a' x b')/(|a'||b'|(|a'||b'| + a'.b')) (|a'| + |b'|)
        Vec3 h{};
        for (size_t k = 0; k < pts.size(); ++k)
        {
            const Vec3 a = pts[k] - x, b = pts[(k + 1) % pts.size()] - x;
            const double na = norm(a), nb = norm(b);
            const double den = na * nb * (na * nb + dot(a, b));
            if (den <= 1e-300)
            {
                continue;
            }
            h += ((na + nb) / den) * cross(a, b);
        }
        const double f = 1.0 / (4 * pi);
        return CVec3{{I * f * h[0], I * f * h[1], I * f * h[2]}};
    };
}

namespace
{
// vector potential (divided by mu0, per unit current) of the straight segment a -> b at x
Vec3 segment_potential(const Vec3& a, const Vec3& b, const Vec3& x)
{
    const Vec3 t = b - a;
    const double L = norm(t);
    const double s = norm(x - a) + norm(x - b);
    if (L <= 0 || s - L <= 1e-14 * L)
    {
        return Vec3{}; // on the segment: singular (thin wire), left out
    }
    return (std::log((s + L) / (s - L)) / (4 * pi * L)) * t;
}
} // namespace

FieldFn polygon_coil_potential(std::vector<Vec3> pts, cplx I)
{
    return [pts = std::move(pts), I](const Vec3& x) {
        Vec3 a{};
        for (size_t k = 0; k < pts.size(); ++k)
        {
            a += segment_potential(pts[k], pts[(k + 1) % pts.size()], x);
        }
        return CVec3{{I * a[0], I * a[1], I * a[2]}};
    };
}

FieldFn line_segments_field(std::vector<std::pair<Vec3, Vec3>> segments, cplx I)
{
    return [segments = std::move(segments), I](const Vec3& x) {
        Vec3 h{};
        for (const auto& [p0, p1] : segments)
        {
            const Vec3 a = p0 - x, b = p1 - x;
            const double na = norm(a), nb = norm(b);
            const double den = na * nb * (na * nb + dot(a, b));
            if (den <= 1e-300)
            {
                continue;
            }
            h += ((na + nb) / den) * cross(a, b);
        }
        const double f = 1.0 / (4 * pi);
        return CVec3{{I * f * h[0], I * f * h[1], I * f * h[2]}};
    };
}

FieldFn line_segments_potential(std::vector<std::pair<Vec3, Vec3>> segments, cplx I)
{
    return [segments = std::move(segments), I](const Vec3& x) {
        Vec3 a{};
        for (const auto& [p0, p1] : segments)
        {
            a += segment_potential(p0, p1, x);
        }
        return CVec3{{I * a[0], I * a[1], I * a[2]}};
    };
}

std::vector<std::vector<double>> wire_inductance(const std::vector<WireSpec>& wires, double mu0)
{
    const size_t n = wires.size();
    std::vector<std::vector<double>> L(n, std::vector<double>(n, 0.0));
    // points on each half segment graded towards its end (the potential of a neighbouring
    // segment has a log singularity at the shared corner)
    const auto& gg = quad::graded_gauss(6, 6, 0.2);
    for (size_t v = 0; v < n; ++v)
    {
        const auto& pv = wires[v].points;
        MESH_BEM_CHECK(pv.size() >= 3, "a wire loop needs at least 3 points");
        for (size_t w = 0; w < n; ++w)
        {
            const auto& pw = wires[w].points;
            double s = 0;
            for (size_t i = 0; i < pv.size(); ++i)
            {
                const Vec3 a = pv[i], b = pv[(i + 1) % pv.size()];
                for (size_t j = 0; j < pw.size(); ++j)
                {
                    const Vec3 c = pw[j], d = pw[(j + 1) % pw.size()];
                    if (v == w && i == j)
                    {
                        const double l = norm(b - a);
                        s += l / (2 * pi) * (std::log(2 * l / wires[v].radius) - 0.75); // / mu0
                        continue;
                    }
                    for (int half = 0; half < 2; ++half)
                    {
                        for (size_t q = 0; q < gg.size(); ++q)
                        {
                            const double t = half ? 1.0 - 0.5 * gg.x[q] : 0.5 * gg.x[q];
                            s += 0.5 * gg.w[q] * dot(segment_potential(c, d, a + t * (b - a)), b - a);
                        }
                    }
                }
            }
            L[v][w] = mu0 * s;
        }
    }
    // symmetrise (the quadrature errors of L_vw and L_wv differ slightly)
    for (size_t v = 0; v < n; ++v)
    {
        for (size_t w = 0; w < v; ++w)
        {
            L[v][w] = L[w][v] = 0.5 * (L[v][w] + L[w][v]);
        }
    }
    return L;
}

FieldFn SourceSpec::field() const
{
    std::vector<FieldFn> parts{uniform_field(uniform_H)};
    for (const auto& c : coils)
    {
        parts.push_back(loop_coil_field(c.center, c.axis, c.radius, c.current));
    }
    for (const auto& w : wires)
    {
        parts.push_back(polygon_coil_field(w.points, w.current));
    }
    return sum_fields(std::move(parts));
}

FieldFn SourceSpec::potential() const
{
    std::vector<FieldFn> parts{uniform_field_potential(uniform_H)};
    for (const auto& c : coils)
    {
        parts.push_back(loop_coil_potential(c.center, c.axis, c.radius, c.current));
    }
    for (const auto& w : wires)
    {
        parts.push_back(polygon_coil_potential(w.points, w.current));
    }
    return sum_fields(std::move(parts));
}

} // namespace mesh_tools::bem
