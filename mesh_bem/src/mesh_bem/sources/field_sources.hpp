#pragma once
// Prescribed magnetic source fields H_s(x) for the 3D eddy current solver: they act in
// the air and must be curl free there (their currents flow outside the conductors).
//
//   uniform field        H = H0
//   circular loop coil   exact field of a thin circular loop (elliptic integrals)
//   any sum of the above, or a user callback
#include <mesh_bem/core/vec.hpp>

#include <functional>
#include <memory>
#include <vector>

namespace mesh_tools::bem
{

using FieldFn = std::function<CVec3(const Vec3&)>;

FieldFn uniform_field(CVec3 H0);

// thin circular loop: center c, unit axis a (current circulates counter-clockwise around a),
// radius R, current I (complex amplitude). Returns H in A/m.
FieldFn loop_coil_field(Vec3 center, Vec3 axis, double radius, cplx current);

FieldFn sum_fields(std::vector<FieldFn> fs);

// vector potentials A with curl A = H (needed for conductors with holes, where the flux
// of the source through the hole enters Faraday's law)
FieldFn uniform_field_potential(CVec3 H0); // A = 1/2 H0 x r
FieldFn loop_coil_potential(Vec3 center, Vec3 axis, double radius, cplx current);

// complete elliptic integrals K(m), E(m), parameter m = k^2 in [0, 1)
void elliptic_ke(double m, double& K, double& E);

// H of a closed polygonal current loop by Biot–Savart (for tests / arbitrary coils)
FieldFn polygon_coil_field(std::vector<Vec3> points, cplx current);

// A source described by data (so it can be stored with a result): a uniform field plus
// thin circular coils. field() / potential() give H and A (curl A = H).
struct CoilSpec
{
    Vec3 center{};
    Vec3 axis{{0.0, 0.0, 1.0}};
    double radius = 1.0;
    cplx current = 1.0;
};

struct SourceSpec
{
    CVec3 uniform_H{};
    std::vector<CoilSpec> coils;

    bool empty() const
    {
        return coils.empty() && std::abs(uniform_H[0]) + std::abs(uniform_H[1]) + std::abs(uniform_H[2]) == 0;
    }
    FieldFn field() const;
    FieldFn potential() const;
};

} // namespace mesh_tools::bem
