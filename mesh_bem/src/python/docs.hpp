#pragma once
// Docstrings and typed signatures of mesh_bem._core (module.cpp, operators.cpp). The signatures
// (nb::sig) are what help() and the .pyi stubs show; keep their parameter names and defaults in
// sync with the nb::arg()s of the bindings.

#define BEM_MESH "Mesh | mesh_io.Mesh"
#define BEM_DICTS "typing.Sequence[typing.Mapping[str, typing.Any]]"
#define BEM_OPTS "typing.Mapping[str, typing.Any]"
#define BEM_CPLX3 "numpy.typing.NDArray[numpy.complex128]"

namespace mesh_bem_doc
{

inline constexpr const char* module = R"(mesh_bem's compiled core (use the package mesh_bem, which re-exports it).

Conventions: SI units; time-harmonic quantities are complex amplitudes (peak values) of
u(t) = Re(u exp(i omega t)); losses are time averages.)";

// ------------------------------------------------------------------------------- solvers

inline constexpr const char* solve_eddy3d = R"(Solves a 3D eddy current problem with boundary elements.

The conductors are closed surfaces of the mesh; air fills the rest of space. Fields come from
uniform fields, circular coils and polygonal wire loops; rings (genus 1 conductors) may also
carry a prescribed current.

Parameters
----------
mesh : Mesh or mesh_io.Mesh
    Triangles / quads with the integer cell data ``dom_minus`` / ``dom_plus`` (the domain on
    each side; the normal points from dom_minus into dom_plus, out of the conductors). Domains
    not listed in ``conductors`` are air (usually 0).
frequency : float
    [Hz]
conductors : list of dict
    One dict per conductor domain:

    - ``domain`` (int, required): its domain id
    - ``sigma`` (float, default 5.8e7): conductivity [S/m]
    - ``mu_r`` (float, default 1): relative permeability
    - ``impedance_bc`` (bool, default False): a surface impedance model instead of the full
      conductor (valid for skin depths much smaller than its size and curvature radii; much
      cheaper)
    - ``name`` (str): shown in the results
    - ``current`` (complex): drives a ring with this net current [A], counter-clockwise about
      ``axis`` (default (0, 0, 1)); without it the conductor is passive
uniform_H : (float, float, float), optional
    A uniform applied field [A/m].
coils : list of (cx, cy, cz, ax, ay, az, radius, current), optional
    Thin circular loops: center [m], axis, radius [m], current [A] (counter-clockwise about
    the axis).
wires : list of dict, optional
    Closed polygonal wire loops:

    - ``points`` ((n, 3) array, required): the corners [m] (mesh_bem.wire_loops() makes them
      from a line mesh)
    - ``current`` (complex) [A], or ``voltage`` (complex) [V]: then the current follows from
      V = R I + i omega flux
    - ``radius`` (float, default 1e-3): wire radius [m] (self inductance)
    - ``resistance`` (float, default 0): series resistance [Ohm]
    - ``name`` (str)
solver : dict, optional
    - ``hmatrix`` (bool, default False): H-matrices and GMRES instead of dense matrices and
      LU (for large meshes)
    - ``aca_eps`` (float, default 1e-6): H-matrix accuracy
    - ``eta`` (float, default 3): H-matrix admissibility
    - ``tol`` (float, default 1e-8): GMRES relative residual
    - ``verbose`` (bool, default False)

Returns
-------
Eddy3DSolution
    Losses, handle currents and wire impedances (``summary``), fields anywhere
    (``fields()``, ``evaluate_on()``), receiver coils (``coil()``), the surface result
    (``to_mesh()``).

Examples
--------
>>> sol = mesh_bem.solve_eddy3d(mesh_io.read("ring.vtu"), frequency=50,
...                             conductors=[dict(domain=1, sigma=3.5e7)], uniform_H=(0, 0, 1))
>>> sol["conductors"][0]["loss_W"]
)";

inline constexpr const char* solve_eddy2d = R"(Solves a 2D eddy current problem (long conductors along z) with boundary elements.

Parameters
----------
mesh : Mesh or mesh_io.Mesh
    Line cells in the z = 0 plane: the conductor outlines, with the integer cell data
    ``dom_minus`` / ``dom_plus``; domains not listed in ``conductors`` are air (usually 0).
frequency : float
    [Hz]
conductors : list of dict
    One dict per conductor domain:

    - ``domain`` (int, required)
    - ``sigma`` (float, default 5.8e7): conductivity [S/m]
    - ``mu_r`` (float, default 1)
    - ``current`` (complex): net current [A]; or ``voltage`` (complex): voltage per length
      [V/m]; neither: passive (only induced currents)
uniform_B : (float, float), optional
    A uniform applied field (Bx, By) [T].
line_currents : list of (x, y, current), optional
    Filament currents along z in the air [m, m, A].
solver : dict, optional
    As for solve_eddy3d (``hmatrix``, ``aca_eps``, ``eta``, ``tol``, ``verbose``).

Returns
-------
Eddy2DSolution
    Per conductor current, voltage, impedance and losses per metre (``summary``), fields at
    points (``fields()``, ``evaluate_on()``).
)";

// ------------------------------------------------------------------------------ solutions

inline constexpr const char* Eddy3DSolution = R"(A solved 3D eddy current problem (from solve_eddy3d() or load_solution()).

``sol["key"]`` reads ``sol.summary["key"]``.
)";
inline constexpr const char* Eddy3DSolution_summary = R"(The results as a dict:

- ``conductors``: per conductor ``domain``, ``name``, ``loss_W`` (time-averaged losses [W])
- ``genus``, ``handle_currents`` (complex [A]), ``handle_axes``, ``handle_domains``: the net
  currents around the handles (rings) of the conductors, counter-clockwise about their axis
- ``wires``: per wire ``name``, ``current`` [A], ``voltage`` [V], ``flux`` [Wb],
  ``impedance`` [Ohm]
- ``unknowns``: the number of unknowns
- ``surface``: the conductor surface (Mesh)
- ``point_data``, ``cell_data``: the surface fields (also in to_mesh())
)";
inline constexpr const char* Eddy3DSolution_getitem = "``summary[key]``.";
inline constexpr const char* Eddy3DSolution_coefficients =
    "The discrete solution: e (RWG coefficients per conductor, concatenated), psi (P1), q = dn psi (P0), h / hs "
    "(tangential H / source H as edge circulations), loop_currents.";
inline constexpr const char* Eddy3DSolution_fields = R"(The fields at points off the surfaces.

Parameters
----------
points : array_like, shape (n, 3)
part : {"total", "reaction", "source"}, default "total"
    For H, B, A: the whole field, the field of the induced currents only, or the field of the
    sources alone; E and J are always total.

Returns
-------
dict
    ``domain`` (n,) the domain of each point; ``H`` [A/m], ``B`` [T], ``A`` [Wb/m] in the air,
    ``E`` [V/m], ``J`` [A/m^2], ``H``, ``B`` in the conductors: complex (n, 3) arrays.
)";
inline constexpr const char* Eddy3DSolution_coil = R"(A receiver coil: the flux through and EMF around a closed polygon.

Parameters
----------
loop : array_like, shape (m, 3)
    The corners [m].
points_per_segment : int, default 4
    Quadrature points per segment.

Returns
-------
dict
    ``flux_source``, ``flux_reaction``, ``flux`` [Wb] and ``emf`` [V] (complex).
)";
inline constexpr const char* Eddy3DSolution_coil_circle = R"(A circular receiver coil: flux and EMF, as coil().

Parameters
----------
center : (float, float, float)
axis : (float, float, float)
    The positive direction (counter-clockwise about it).
radius : float
corners : int, default 128
    The polygon approximating the circle.
)";
inline constexpr const char* Eddy3DSolution_save = "Saves the result as a self-contained .vtu file (fields and solver state), for load_solution().";
inline constexpr const char* Eddy3DSolution_to_mesh =
    "The conductor surfaces with the result fields (complex arrays) and the solver state as a mesh_io.Mesh: "
    "what save() writes; load_solution() takes it back.";
inline constexpr const char* Eddy3DSolution_evaluate_on = R"(The fields on the points of another mesh.

Parameters
----------
mesh : mesh_io.Mesh
    Any cells: a plane, a line, a volume mesh of the air, ...; its points must be off the
    surfaces.
part : {"total", "reaction", "source"}, default "total"
    See fields().

Returns
-------
mesh_io.Mesh
    A copy with H, B, A (air), E, J (conductors) as complex (n, 3) point data and the domain
    of every point.
)";

inline constexpr const char* Eddy2DSolution = R"(A solved 2D eddy current problem (from solve_eddy2d()).

``sol["key"]`` reads ``sol.summary["key"]``.
)";
inline constexpr const char* Eddy2DSolution_summary = R"(The results as a dict:

- ``conductors``: per conductor ``domain``, ``current`` [A], ``voltage_per_m`` [V/m],
  ``impedance_per_m`` [Ohm/m], ``loss_W_per_m`` (time-averaged losses [W/m])
- ``unknowns``: the number of unknowns
- ``point_data``, ``cell_data``: the boundary fields (also in to_mesh())
)";
inline constexpr const char* Eddy2DSolution_fields = R"(The fields at points off the boundary.

Parameters
----------
points : array_like, shape (n, 2)

Returns
-------
dict
    ``domain`` (n,), ``A`` [Wb/m] (the z component), ``J`` [A/m^2] (conductors), ``Bx``, ``By``
    [T]: complex (n,) arrays.
)";
inline constexpr const char* Eddy2DSolution_coil =
    "Flux and EMF per metre of a pair of conductors along z (going through `go`, returning through `back`): dict "
    "flux_per_m [Wb/m], emf_per_m [V/m].";
inline constexpr const char* Eddy2DSolution_to_mesh = "The boundary mesh with the result fields (complex arrays) as a mesh_io.Mesh.";
inline constexpr const char* Eddy2DSolution_evaluate_on =
    "A copy of the mesh_io.Mesh `mesh` (any cells, e.g. a grid in the z = 0 plane) with A, J and B (complex, B with 3 "
    "components) and the domain of every point as point data.";

// ------------------------------------------------------------------------------------ Mesh

inline constexpr const char* Mesh = R"(A boundary mesh: segments (2D) or triangles / quads (3D) with the domain on each side.

Every function taking a Mesh also takes a mesh_io.Mesh (converted with from_mesh_io()).
)";
inline constexpr const char* Mesh_init_arrays = R"(Creates a mesh from arrays.

Parameters
----------
nodes : array_like, shape (n, 3)
cells : array_like of int, shape (m, 2), (m, 3) or (m, 4)
    Node indices; in a 4-column array -1 in the last column marks a triangle.
dom_minus, dom_plus : array_like of int, shape (m,)
    The domain behind / in front of each cell (the normal points into dom_plus).
dim : int, default 3
    2 for line cells in the z = 0 plane.
)";
inline constexpr const char* Mesh_init_io =
    "Converts a mesh_io.Mesh (domains from the cell data dom_minus / dom_plus, or region). See from_mesh_io() for "
    "other field names.";
inline constexpr const char* Mesh_to_mesh_io =
    "As a mesh_io.Mesh (cells grouped by type, dom_minus / dom_plus as cell data), with the given point and cell data "
    "(dicts name -> array).";
inline constexpr const char* Mesh_dim = "2 (line cells) or 3 (surfaces).";
inline constexpr const char* Mesh_num_nodes = "The number of nodes.";
inline constexpr const char* Mesh_num_cells = "The number of cells.";
inline constexpr const char* Mesh_nodes = "(nodes, 3) coordinates.";
inline constexpr const char* Mesh_cells = "(cells, 4) node indices; -1 for unused columns (segments, triangles).";
inline constexpr const char* Mesh_types = "(cells,) the CellType of each cell as int.";
inline constexpr const char* Mesh_dom_minus = "(cells,) the domain behind each cell.";
inline constexpr const char* Mesh_dom_plus = "(cells,) the domain in front of each cell (the normal points into it).";
inline constexpr const char* Mesh_domains = "The domain ids that occur, sorted.";
inline constexpr const char* CellType = "The cell types of a Mesh: Seg2 (line), Tri3 (triangle), Quad4 (quadrilateral).";

// ---------------------------------------------------------------------- mesh functions

inline constexpr const char* read_mesh =
    "Reads a boundary mesh file (any format mesh_io reads), with the domains from the given cell data names.";
inline constexpr const char* write_mesh = R"(Writes a Mesh with point and cell data (dicts name -> array) as .vtu.

format: "ascii", "binary" or "appended"; compress: zlib.)";

// ---------------------------------------------------------------------------- operators

inline constexpr const char* HMatrix = R"(A compressed Galerkin matrix (hierarchical matrix with ACA blocks).

Made by assemble_hmatrix() (or this constructor on a Mesh); ``as_linear_operator()`` gives a
scipy LinearOperator for iterative solvers.
)";
inline constexpr const char* HMatrix_init = R"(Assembles an H-matrix of a boundary integral operator on a mesh.

Parameters
----------
operator : str
    single_layer, double_layer, adjoint_double_layer, hypersingular (or V, K, Kp, W), ...
mesh : Mesh or mesh_io.Mesh
test, trial : {"P0", "P1", "RWG"}, default "P0"
k : complex, default 0
    Wave number (0: Laplace).
eps : float, default 1e-6
    Accuracy of the compressed blocks.
eta : float, default 2
    Admissibility: blocks with min(diameter) <= eta * distance are compressed.
leaf_size : int, default 32
)";
inline constexpr const char* HMatrix_shape = "(rows, columns).";
inline constexpr const char* HMatrix_compression = "Memory of the H-matrix relative to the dense matrix.";
inline constexpr const char* HMatrix_max_rank = "The largest rank of a compressed block.";
inline constexpr const char* HMatrix_memory_mb = "The memory of the H-matrix [MB].";
inline constexpr const char* HMatrix_matvec = "The product with a complex vector (columns,).";

inline constexpr const char* Surface_num_cells = "The number of cells.";
inline constexpr const char* Surface_num_nodes = "The number of nodes.";
inline constexpr const char* Surface_num_edges = "The number of edges (the RWG dofs of a closed surface).";
inline constexpr const char* Surface_closed = "Whether the surface has no boundary edges.";
inline constexpr const char* Surface_edges = "(edges, 2) node ids of each edge (the direction of the RWG dofs).";
inline constexpr const char* Surface_init = "The surface of a Mesh (or mesh_io.Mesh) with its edge numbering.";
inline constexpr const char* Space_kind = "'P0', 'P1' or 'RWG'.";
inline constexpr const char* Space_ndofs = "The number of degrees of freedom.";
inline constexpr const char* Space_cells = "The cells the space lives on.";
inline constexpr const char* Space_dof_points = "(ndofs, 3) a point for each dof: node (P1), edge midpoint (RWG), cell center (P0).";

// ------------------------------------------------------------------------------ utilities

inline constexpr const char* help = "The command line tool's help: the list of commands, or the options of `command`.";
inline constexpr const char* memory_mb = "(current, peak) memory of this process [MB].";
inline constexpr const char* profile_report = "The timings collected so far, as text (nested timers of assembly and solve).";
inline constexpr const char* profile_reset = "Clears the collected timings.";

} // namespace mesh_bem_doc
