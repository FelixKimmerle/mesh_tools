#pragma once
// 2D eddy currents in the frequency domain (time convention exp(+i omega t)), currents
// along z, magnetic vector potential A = A_z(x, y): the scene, the solution and its evaluation.
// The driver that solves it is drivers/eddy2d.{hpp,cpp} (Python: mesh_bem.drivers.eddy2d).
//
//   conductor k:  -1/mu_k Laplace A + i omega sigma_k A = sigma_k V_k     (V_k: applied
//                 voltage per unit length, unknown if the current I_k is prescribed)
//   air:          Laplace A = 0  (plus given sources: uniform field, line currents)
//   interfaces:   A and 1/mu dA/dn continuous
//
// Substituting u = A - V_k / (i omega) in conductor k gives the homogeneous Helmholtz
// equation with k^2 = -i omega mu_k sigma_k; the constant V_k/(i omega) is a "floating
// constant" of the transmission problem, the prescribed current I_k = -oint 1/mu dA/dn_k
// its constraint. A conductor with a hole simply has two boundary curves, the hole is
// another (bounded) air domain. Everything is pure BEM: only the boundary curves are
// meshed. See mesh_bem/doc/manual (chapter "Eddy currents in 2D").
#include <mesh_bem/transmission/problem.hpp>

namespace mesh_tools::bem
{

struct Conductor2D
{
    int domain = 1;
    double sigma = 5.8e7; // S/m
    double mu_r = 1.0;
    enum class Drive
    {
        Current, // total current prescribed (0 = passive, only induced eddy currents)
        Voltage  // voltage per unit length prescribed
    } drive = Drive::Current;
    cplx value = 0.0; // A or V/m (amplitude)
    std::string name;
};

struct LineCurrent2D // a filament current along z, located in an air domain
{
    Vec3 position;
    cplx current = 1.0;
    int domain = 0;
};

struct Eddy2DScene
{
    double frequency = 50.0; // Hz
    std::vector<Conductor2D> conductors;
    // air (non-conducting) domains: all domains of the mesh that are not conductors
    std::vector<double> air_mu_r; // optional per air domain (by order of appearance), default 1
    Vec3 uniform_B{};             // external uniform field (Bx, By) in domain 0 [T]
    std::vector<LineCurrent2D> line_currents;
    double mu0 = bem::mu0; // vacuum permeability [H/m]
};

// the conductor of a domain (nullptr: air)
const Conductor2D* find_conductor(const Eddy2DScene& scene, int domain);

// the sources of the scene as incident fields A_inc of the transmission problem: the uniform
// field (A = Bx y - By x in domain 0) and the line currents (A = -mu0 I / (2 pi) ln r in their domain)
std::vector<Excitation> eddy2d_excitations(const Eddy2DScene& scene);

struct ConductorResult2D
{
    int domain = 0;
    std::string name;
    cplx current = 0.0;   // A
    cplx voltage = 0.0;   // V/m
    cplx impedance = 0.0; // Ohm/m (V/I; meaningful for driven conductors)
    double power = 0.0;   // time-averaged losses, W/m
};

struct Eddy2DSolution
{
    TransmissionResult traces; // A (P1) and 1/mu dA/dn (P0, mesh normal)
    std::vector<TransmissionDomain> domains;
    std::vector<Excitation> excitations;
    std::vector<ConductorResult2D> conductors;
    Fields fields; // A, B_normal, B_tangential, flux, ... on the boundary mesh
    double omega = 0;
};

// The conductor quantities (current, voltage, impedance, losses per metre) and the output fields
// on the boundary mesh, from the traces, domains and excitations a driver filled in.
void finalize_eddy2d(Eddy2DSolution& r, const Mesh& mesh, const Eddy2DScene& scene);

// Free space evaluation of a result at points off the boundary: A (representation
// formula), J = sigma (V - i omega A) in conductors, and B = (dA/dy, -dA/dx)
// (central differences of the representation, step 1e-6 of the mesh size).
struct FieldSample2D
{
    std::vector<int> domain;
    std::vector<cplx> A, J, Bx, By;
};
FieldSample2D sample_eddy2d(const Eddy2DSolution& r, MeshPtr mesh, const Eddy2DScene& scene,
                            const std::vector<Vec3>& points);

// A receiver "coil" in 2D: a conductor pair along z, the go conductor at `go`, the return
// at `back`. Flux per metre = A(go) - A(back), EMF per metre = -i omega flux.
struct CoilSignal2D
{
    cplx flux = 0, emf = 0;
};
CoilSignal2D eddy2d_coil(const Eddy2DSolution& r, MeshPtr mesh, const Eddy2DScene& scene, Vec3 go, Vec3 back);

} // namespace mesh_tools::bem
