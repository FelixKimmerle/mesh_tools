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
#include <string>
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

// H of a closed polygonal current loop by Biot–Savart (exact for straight segments), and its
// vector potential (curl A = H): per segment a -> b, with R_a, R_b the distances to the ends,
//   A = I / (4 pi) t ln((R_a + R_b + L) / (R_a + R_b - L)),  t = (b - a) / L
FieldFn polygon_coil_field(std::vector<Vec3> points, cplx current);
FieldFn polygon_coil_potential(std::vector<Vec3> points, cplx current);

// H (and A) of arbitrary oriented straight segments (a -> b) by Biot–Savart
FieldFn line_segments_field(std::vector<std::pair<Vec3, Vec3>> segments, cplx current);
FieldFn line_segments_potential(std::vector<std::pair<Vec3, Vec3>> segments, cplx current);

// A thin wire coil: a closed polygon (the last point connects back to the first), e.g. from
// a line mesh. Either the current is prescribed, or (voltage_driven) the voltage across its
// terminals: then the solver finds the current from
//   V = R I + i omega Phi,   Phi = the total flux through the loop (own field, the other
//   sources and the reaction of the conductors), V, I in the loop's direction.
// The wire must stay outside the conductors.
struct WireSpec
{
    std::vector<Vec3> points;
    cplx current = 1.0;      // prescribed current [A] (the solution's current if voltage_driven)
    double radius = 1e-3;    // wire radius [m]: self inductance (thin wire, ln(L / radius) behaviour)
    double resistance = 0.0; // series resistance of the loop [Ohm]
    bool voltage_driven = false;
    cplx voltage = 0.0; // [V], if voltage_driven
    std::string name;
};

// Inductance matrix [H] of thin closed wires: Neumann's formula between different segments
// (mu0 times the line integral of the exact segment potential), and for each segment its
// partial self inductance with uniform current, mu0 l / (2 pi) (ln(2 l / a) - 3/4) (Grover).
std::vector<std::vector<double>> wire_inductance(const std::vector<WireSpec>& wires, double mu0 = bem::mu0);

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
    std::vector<WireSpec> wires; // field() / potential() use their `current`

    bool empty() const
    {
        return coils.empty() && wires.empty() && std::abs(uniform_H[0]) + std::abs(uniform_H[1]) + std::abs(uniform_H[2]) == 0;
    }
    FieldFn field() const;
    FieldFn potential() const;
};

} // namespace mesh_tools::bem
