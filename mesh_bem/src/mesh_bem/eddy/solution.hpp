#pragma once
// 3D eddy currents, pure BEM, frequency domain (exp(+i omega t)), conductors in air.
//
//   conductor c:  curl curl E - k_c^2 E = 0,  k_c^2 = -i omega mu_c sigma_c,  H = (i/(omega mu)) curl E
//   air:          H = H_s - grad psi   (H_s: prescribed source field, psi: reaction potential)
//   interface:    n x H continuous, mu H.n continuous
//
// Unknowns on the conductor surfaces Gamma (normal n pointing into the air):
//   e   = n x E          (RWG, flux normalised)
//   psi                  (P1, reaction scalar potential of the air)
// Equations (mesh_bem/doc/manual (chapter "Eddy currents in 3D")):
//   Maxwell–Calderón identity of each conductor (EFIE form tested with RWG):
//       E_c e + (1/2 T + M_c) j = 0,   j = n x curl E = i omega mu_c (h_s - D0 psi)
//   exterior Laplace identity, hypersingular form tested with P1:
//       W psi + (1/2 M + K)^T q = 0,   q = dn psi = H_s.n + i/(omega mu0) div_Gamma e
// where h is the tangential H as an edge cochain (line integrals of H along the mesh
// edges) and D0 the node-to-edge incidence (the discrete surface gradient, whose
// rotated version is exactly the surface curl of P1 in the RWG basis).
//
// Excitation: the source field H_s (uniform field, circular coils, closed wire loops by
// Biot–Savart; sources/field_sources.hpp), with wires driven by current or by voltage (circuit
// equation V = R I + i omega flux, solved by superposition: one solve per voltage-driven wire
// at unit current), and driven rings (a prescribed handle current instead of Faraday's law).
//
// Topology: conductors must have air on the outside. Conductors with handles (rings)
// make the air multiply connected: the tangential air field then has a cohomology part
//   h = h_s - D0 psi + sum_a I_a Z_a
// with one unknown net current I_a per handle and closed, non-exact cochains Z_a
// (topology/cohomology.hpp). The extra equations are Faraday's law along the loops that
// bound outside the conductor (around the hole):  oint E . dl = -i omega Phi_hole, where
// the flux is a line integral of the air vector potential, itself a surface potential of
// the traces (mesh_bem/doc/manual (chapter "Eddy currents in 3D")).
#include <mesh_bem/io/vtu.hpp>
#include <mesh_bem/transmission/problem.hpp>
#include <mesh_bem/sources/field_sources.hpp>

namespace mesh_tools::bem
{

struct Conductor3D
{
    int domain = 1;
    double sigma = 5.8e7;
    double mu_r = 1.0;
    std::string name;
    // Surface impedance boundary condition instead of the full conductor model: valid for
    // skin depths much smaller than the size and the curvature radii of the conductor
    // (error ~ delta / R). Much cheaper: no Helmholtz operators for this conductor.
    bool impedance_bc = false;
    // A driven ring (genus 1): its net current is prescribed instead of following from
    // Faraday's law; `current` circulates counter-clockwise about `axis`.
    bool driven = false;
    cplx current = 0.0;
    Vec3 axis{{0.0, 0.0, 1.0}};
};

struct EddyScene
{
    double frequency = 50.0;
    std::vector<Conductor3D> conductors;
    int air_domain = 0;
    FieldFn source; // H_s in A/m
    // optional data description of the source; if set (and `source` is empty) it defines
    // source / source_potential, and it is stored with saved results (save_solution)
    SourceSpec source_spec;
    FieldFn source_potential; // A_s with curl A_s = H_s; needed if a conductor has holes
    double mu0 = bem::mu0;    // vacuum permeability [H/m]
};

struct ConductorResult3D
{
    int domain = 0;
    std::string name;
    double power = 0; // time averaged losses [W]
};

struct WireResult3D
{
    std::string name;
    cplx current = 0; // [A]
    cplx flux = 0;    // total flux through the loop [Wb] (own field, other sources, reaction)
    cplx voltage = 0; // terminal voltage R I + i omega flux [V]
};

struct EddySolution
{
    MeshPtr surface; // conductor boundaries, normals pointing into the air
    SpacePtr p1, p0;
    std::vector<SpacePtr> rwg;   // one per conductor (cells of that conductor)
    std::vector<int> rwg_offset; // position of conductor c's e in the vector e
    std::vector<cplx> e;         // n x E (RWG, concatenated)
    std::vector<cplx> psi;       // reaction potential (P1)
    std::vector<cplx> q;         // dn psi (P0)
    std::vector<cplx> h;         // tangential H as edge circulations, per RWG dof (concatenated)
    std::vector<cplx> hs;        // the same for the source field alone
    std::vector<ConductorResult3D> conductors;
    int genus = 0;
    std::vector<cplx> loop_currents; // net current around each handle (one per genus)
    std::vector<Vec3> loop_axes;     // a positive loop current circulates counter-clockwise about it
    std::vector<int> loop_conductor; // index (into cfg.conductors) of the conductor of each handle
    std::vector<WireResult3D> wires; // terminal quantities of the wire sources (source_spec.wires)
    Fields fields;
    double omega = 0;
    double mu0 = bem::mu0; // of the scene that was solved
    int unknowns = 0, iterations = 0;
    double assembly_seconds = 0, solve_seconds = 0;
};

// Formulation-neutral completion of a solution: a driver sets the surfaces and spaces, e (n x E
// per conductor, RWG) and h (tangential H including the source, as edge circulations per RWG dof;
// optionally psi, loop_currents, ...). finalize_solution stores the source data hs / qs, the
// normal trace q = H_s.n + i/(omega mu0) div_Gamma e (P0), the losses per conductor and the
// output fields on the surfaces (psi if set, E_tangential, H_tangential, J_surface_density,
// B_normal). Everything else (sample_fields, coil_signal, save_solution) needs only these.
std::vector<cplx> normal_trace(const EddySolution& r, const std::vector<cplx>& qs);
void finalize_solution(EddySolution& r, const EddyScene& scene, const std::vector<cplx>& hs,
                       const std::vector<cplx>& qs);

// cfg with the wire currents of a solution (voltage-driven wires), for evaluating its fields
EddyScene with_solved_wire_currents(EddyScene cfg, const EddySolution& r);

// reaction potential psi at points in the air (simply connected air only)
std::vector<cplx> air_potential(const EddySolution& r, const std::vector<Vec3>& points);

// Fields at arbitrary points off the surfaces ("free space evaluation" of a result):
//   air:        H = H_s + H_r,  H_r = curl S(n x H_r) - grad S(n . H_r)      (any topology)
//               A = A_s + mu0 S(n x H) + i/omega curl S(e)   (B = curl A, needs source_potential)
//   conductor:  E = -curl S_k(e) - S_k(j) - 1/k^2 grad S_k(div j),  j = n x curl E,
//               H = i/(omega mu) curl E,  J = sigma E
// (S, S_k: single layers with the Laplace / conductor Helmholtz kernel). A is gauge dependent
// inside conductors and left zero there.
struct FieldSample3D
{
    std::vector<int> domain; // air domain or conductor domain of each point
    std::vector<CVec3> H, B, A, E, J;
};
// Which part of H, B, A: the total field, the reaction of the conductors (total minus the
// source), or the source alone (H_s, mu0 H_s, mu0 A_s, as in free space). E and J are always
// the total fields (the source has no E in this model); A stays zero inside conductors.
enum class FieldPart
{
    Total,
    Reaction,
    Source
};
FieldPart field_part_from_string(const std::string& s); // "total", "reaction", "source"
FieldSample3D sample_fields(const EddySolution& r, const EddyScene& cfg, const std::vector<Vec3>& points,
                            FieldPart part = FieldPart::Total);

// A receiver coil: a closed polygon in the air. flux = oint A . dl (source and reaction
// part), emf = -i omega flux (the voltage induced in an open-circuit coil, exp(i omega t)).
struct CoilSignal
{
    cplx flux_source = 0, flux_reaction = 0, flux = 0, emf = 0;
};
CoilSignal coil_signal(const EddySolution& r, const EddyScene& cfg, const std::vector<Vec3>& loop,
                       int points_per_segment = 4);

// Results as self-contained files: the VTU of the conductor surfaces with the output fields
// plus the solution coefficients, the materials and the source (as VTU field data), so that
// fields and receiver coils can be evaluated later without solving again. Needs
// cfg.source_spec (sources given only as functions cannot be stored).
void save_solution(const std::string& path, const EddySolution& r, const EddyScene& cfg,
                 const MeshWriteOptions& options = {});
std::pair<EddySolution, EddyScene> load_solution(const std::string& path);
// The same in memory: the output fields plus the state save_solution stores (VTU field data),
// and a result from such a mesh + fields (`what` names it in error messages).
Fields solution_state(const EddySolution& r, const EddyScene& cfg);
std::pair<EddySolution, EddyScene> load_solution(Mesh mesh, const Fields& fields,
                                                  const std::string& what = "the mesh");

// a circle as a closed polygon with n corners (counter-clockwise about axis)
std::vector<Vec3> circle_polygon(Vec3 center, Vec3 axis, double radius, int n);

} // namespace mesh_tools::bem
