# mesh_tools tutorial

A walk through the whole project: building it, reading and writing meshes, looking at them,
computing on them, and solving a physics problem on them, from Python and from C++. Work
through it top to bottom the first time; later, jump to the part you need.

**[TUTORIAL.ipynb](TUTORIAL.ipynb) is this tutorial as a Jupyter notebook, run, with the pictures**
(mesh_viewer figures of every step). This file keeps the text for now.

Who it is for:

- **you, the user**: every command and snippet here runs as written (from the repository root,
  Python snippets in one session, one after another);
- **physicists and engineers** who use gmsh, ParaView and meshio today: mesh_io reads and writes
  the same files as meshio, mesh_viewer opens what ParaView opens (and shows unstructured meshes
  more honestly), mesh_bem solves eddy current and potential problems on the surfaces gmsh makes;
- **developers** who want to change things: the last part explains the layout, the build and how
  to add a format, a function or a binding.

Contents

1. [What is in the box](#1-what-is-in-the-box)
2. [Building and installing](#2-building-and-installing)
3. [mesh_io: reading and writing meshes](#3-mesh_io-reading-and-writing-meshes)
4. [mesh_viewer: looking at meshes and results](#4-mesh_viewer-looking-at-meshes-and-results)
5. [mesh_proc: geometry, topology, fields](#5-mesh_proc-geometry-topology-fields)
6. [mesh_bem: boundary element simulations](#6-mesh_bem-boundary-element-simulations)
7. [The whole pipeline](#7-the-whole-pipeline)
8. [C++](#8-c)
9. [For developers](#9-for-developers)
10. [Troubleshooting](#10-troubleshooting)

---

## 1. What is in the box

```
            files (VTU, VTK, Exodus II, Gmsh, PVD, STL, OBJ)
                               |
                           mesh_io            read / write, time series        (C++, Python)
                               |
                 mesh_io.Mesh / mesh_tools::Mesh  -- the one mesh type everything shares
                    /          |             \
              mesh_proc     mesh_bem      mesh_viewer
          math on meshes   BEM solvers    looking at it all
          (C++, Python)   (C++, Python,   (application)
                          CLI, MCP)
```

| module | what it does | you use it instead of |
|---|---|---|
| **mesh_io** | Mesh data structure and file formats, incl. time series; a drop-in replacement for `meshio` | meshio |
| **mesh_proc** | Surfaces, topology (ids, adjacency, incidence matrices, genus, homology / cohomology), generators, gradients, time-harmonic fields and DFT | hand-written NumPy, VTK filters |
| **mesh_bem** | Boundary element methods: Laplace / Helmholtz / Maxwell operators, H-matrices, solvers for transmission problems and 2D / 3D eddy currents, optional GPU | — (a research code you can read) |
| **mesh_viewer** | Fast viewer for unstructured meshes: exploded view, ids, time series, complex fields, picking | ParaView for everyday looking |
| mesh_common | logging and parallel loops shared by all of them | — |

Everything is C++23; mesh_io, mesh_proc and mesh_bem also have Python modules that pass the
same `mesh_io.Mesh` objects around without conversion code.

## 2. Building and installing

### Prerequisites

- a C++23 compiler: GCC 14+ or Clang 18+ (Linux), MSVC 2022 / clang-cl (Windows)
- `git` and `cmake` (third-party libraries are fetched and built once, automatically)
- Python 3.10+ with development headers, `numpy` (and `pytest` for the tests)
- OpenMP (comes with GCC) for parallel BEM assembly
- for the viewer: the Vulkan SDK (headers, loader, `glslc`)
- optional: ROCm (`hipcc`) or CUDA (`nvcc`) for the BEM GPU offload; without them everything
  runs on the CPU

### Build everything

The build tool is [nobcpp](https://github.com/FelixKimmerle/nobcpp): the build is a C++ program,
`nobcpp.cpp`, that rebuilds itself when it changes.

```sh
c++ -std=c++20 -o nobcpp nobcpp.cpp     # once
./nobcpp release                        # everything (first time: also zlib, HDF5, netCDF, SEACAS, SDL3, ...)
```

The first build fetches and compiles the third-party libraries (a few minutes, once). After that
a clean build of the project's own code takes about a minute on a desktop, an edit a few seconds.
The results land in `build/nob/release/`: executables (`mesh_viewer`, `mesh_bem`, tests,
examples) and, in `build/nob/release/python/`, the Python modules.

Useful commands:

```sh
./nobcpp help                         # all commands and options
./nobcpp release run mesh_viewer      # build, then run
./nobcpp release run mesh_io_test     # build, then run a test
./nobcpp stats                        # compile time per file
./nobcpp release --gpu=off            # mesh_bem without GPU offload (own build directory)
./nobcpp release --no-exodus          # mesh_io without Exodus II (no HDF5 / netCDF to build)
```

### Use the Python modules

Either point Python at the build:

```sh
export PYTHONPATH=$PWD/build/nob/release/python
python3 -c "import mesh_io, mesh_proc, mesh_bem; print('ok')"
```

or install them as one package, `mesh-tools`, into your environment (built with the same build):

```sh
pip install .                                 # or: uv pip install .
pip install -e .                              # editable: uses build/nob/release/python
pip install . --config-settings=gpu=off       # without the GPU offload
```

### Check that everything works

```sh
./nobcpp release run mesh_io_test
./nobcpp release run mesh_proc_test
./nobcpp release run mesh_bem_test            # BEM validation against analytic solutions, ~1 min
PYTHONPATH=build/nob/release/python python3 -m pytest mesh_io/src/python mesh_proc/src/python mesh_bem/src/python/tests
```

Windows builds, cross-compiling from Linux and the packaging details are in the
[README](README.md#building).

## 3. mesh_io: reading and writing meshes

If you know meshio you know mesh_io: the same names, the same layout of the data, many times
faster, and time series (Exodus II, PVD) on top. For these examples, start Python in an empty
directory with `PYTHONPATH` set as above and `res/` of the repository at hand (the snippets
assume the repository root as working directory; scratch files go to `tmp/`).

### Read, inspect, write

```python
import os
import numpy as np
import mesh_io

os.makedirs("tmp/tutorial", exist_ok=True)
mesh = mesh_io.read("res/heart_coarse.vtu")
print(mesh.points.shape)                         # (5470, 3): a NumPy view, no copy
print([(b.type, len(b)) for b in mesh.cells])    # [('tetra', 17821)]
print(list(mesh.point_data.keys()))              # point data arrays, like meshio
tets = mesh.cells_dict["tetra"]                  # (17821, 4) node ids, VTK node order

mesh_io.write("tmp/tutorial/heart.msh", mesh)                                # Gmsh 4.1
mesh_io.write("tmp/tutorial/heart.vtu", mesh, binary=True, compression="zlib")

import mesh_proc                                 # section 5: geometry and topology
surface = mesh_proc.extract_surface(mesh)        # the boundary triangles of the tetrahedra
mesh_io.write("tmp/tutorial/heart.stl", surface) # STL / OBJ hold surfaces only
```

The format comes from the file extension: `.vtu`, `.vtk`, `.msh`, `.exo` / `.e`, `.pvd`, `.stl`,
`.obj`. STL and OBJ store surfaces only: a volume mesh is written as its boundary
(`mesh_proc.extract_surface`, the unshared faces) or as every face of every cell
(`mesh_proc.extract_cell_surfaces`); writing a mesh with only volume cells to them is an error,
and volume cells next to surface cells are skipped with a warning.

### Build a mesh from NumPy arrays

```python
points = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0.5, 0.5, 1]], dtype=float)
pyramid = mesh_io.Mesh(points, [("pyramid", [[0, 1, 2, 3, 4]])],
                       point_data={"height": points[:, 2]},
                       cell_data={"id": [np.array([7], dtype=np.int32)]})
mesh_io.write("tmp/tutorial/pyramid.vtu", pyramid)
print(mesh_io.read("tmp/tutorial/pyramid.vtu").cell_data["id"])    # [array([7], dtype=int32)]
```

Data keeps its exact type (int8 stays int8, complex stays complex). Complex arrays are written as
`<name>_real` / `<name>_imag` pairs (VTU has no complex type); read them back as one complex
array with `mesh_io.read(path, merge_complex=True)`.

### Time series

A time series stores the geometry once and the fields per step (Exodus II: one file; PVD: one
VTU per step plus a `.pvd` list, both readable by ParaView).

```python
with mesh_io.TimeSeriesWriter("tmp/tutorial/wave.exo") as writer:
    writer.write_points_cells(mesh.points, mesh.cells)
    for k, t in enumerate(np.linspace(0, 1, 8)):
        u = np.sin(2 * np.pi * (mesh.points[:, 0] / 20 - t))
        writer.write_data(t, point_data={"u": u})

with mesh_io.TimeSeriesReader("tmp/tutorial/wave.exo") as reader:
    pts, cells = reader.read_points_cells()
    t, point_data, cell_data = reader.read_data(3)
    print(t, point_data["u"].shape)
```

The full Python API (node orders, zero-copy rules, all options) is in
[mesh_io/README.md](mesh_io/README.md).

## 4. mesh_viewer: looking at meshes and results

```sh
./build/nob/release/mesh_viewer res/heart_coarse.vtu
./build/nob/release/mesh_viewer res/heart_wave.exo --color wave     # a time series
./build/nob/release/mesh_viewer tmp/tutorial/wave.exo --color u     # the one you just wrote
```

Or *File > Open* (`Ctrl+O`). The essentials:

| input | action |
|---|---|
| right / middle mouse drag, wheel | rotate / pan / zoom; `F` focus the selection, `Shift+F` fit all, `T` isometric |
| `Ctrl+Space` | exploded view: every cell shrunk towards its center, to see inside a volume mesh |
| left click | select the object, click again for the cell under the cursor |
| `N` / `E` / `G` / `C` | node / edge / face / cell id labels |
| `Space`, `Left` / `Right` | play / step a time series |
| toolbar coloring combo | color by a point (dot) or cell (square) array; component and complex part |
| `F12` | screenshot of the 3D view |

Things that matter for simulation results:

- **Complex fields** (frequency-domain results) are shown as one array with a part combo: Abs,
  Real, Imag, Phase. *Properties > Coloring > Animate one period* plays them as time steps
  u(t) = Re(u e^{iωt}) on the normal timeline, with a fixed color range.
- **Orientation**: *Settings > Display > Tint back faces* draws faces seen from behind in
  magenta. On a closed surface with outward normals you see none, so magenta faces are flipped
  cells: check this before giving a mesh to a BEM solver.
- **Several files**: give several paths, or open more with `Ctrl+O`.

For scripts and reports: `--screenshot out.png` renders once everything is loaded and quits,
e.g. `mesh_viewer res/heart_wave.exo --color wave --step 3 --screenshot tmp/tutorial/wave.png`.
All options: `mesh_viewer --help` and [mesh_viewer/README.md](mesh_viewer/README.md).

From Python and notebooks, the viewer renders images offscreen (no window or display needed):

```python
import mesh_viewer as mv

fig = mv.Figure(size=(720, 420))
heart = fig.add("res/heart_wave.exo", color="wave", cmap="viridis", step=3)
fig.explode = 0.3
fig.highlight(heart.cells([3000, 9000, 15000]))
fig.camera(view="-y", focus=heart.cells([3000, 9000, 15000]), zoom=1.2)
fig.save("tmp/tutorial/heart_wave.png")       # in a notebook: just `fig`
```

See the notebook for the pictures and [docs/python_viewer.md](docs/python_viewer.md) for what
comes next (an interactive window, several views, highlighted nodes / edges).

## 5. mesh_proc: geometry, topology, fields

mesh_proc takes and returns `mesh_io.Mesh` objects. It is the "correct and explicit" reference
for the math on meshes; the viewer and the solvers build on it.

### Surfaces, subsets, geometry, gradients

```python
import mesh_proc

surface = mesh_proc.extract_surface(mesh)              # outer surface of the tetrahedra
print([(b.type, len(b)) for b in surface.cells])        # [('triangle', 11892)]
print(list(surface.cells[0].cell_data.keys()))         # original_block_id, original_cell_id
lo, hi = mesh_proc.bounds(mesh)
h = mesh_proc.mean_edge_length(mesh)                   # a typical element size
centers = mesh_proc.cell_centers(mesh)[0]              # (17821, 3)
first_ten = mesh_proc.extract_cells(mesh, np.array([[0, c] for c in range(10)], dtype=np.int64))

mesh.point_data["x"] = mesh.points[:, 0].copy()
name = mesh_proc.add_gradient(mesh, "x")               # adds point data 'grad(x)' to `mesh`
print(name, mesh.point_data[name][:2])                 # grad(x) [[1. 0. 0.] [1. 0. 0.]]
mesh_io.write("tmp/tutorial/heart_grad.vtu", mesh)     # the tetrahedra with x and grad(x)
mesh_io.write("tmp/tutorial/surface.vtu", surface)     # extracted before x existed: no x / grad
```

### Topology: ids, adjacency, Euler characteristic

`topology()` numbers every node, edge, face and element (cell) once and relates them, as NumPy
arrays (CSR pairs `offsets, items` for relations):

```python
t = mesh_proc.topology(mesh)
print(t.num_nodes, t.num_edges, t.num_faces, t.num_elements)
offsets, volumes = t.face_volumes()                     # elements on each side of each face
boundary_faces = np.flatnonzero(np.diff(offsets) == 1)  # faces with one element: the surface
edges = t.edge_nodes()                                  # (edges, 2)
```

### Surface meshes: generators, orientation, genus, cohomology

Surface meshes (lines in 2D, triangles / quads in 3D) carry the region on each side of every
cell as cell data `dom_minus` / `dom_plus`: the normal points out of `dom_minus` into `dom_plus`.
This is what BEM needs, and also what gmsh physical surfaces describe.

```python
ring = mesh_proc.generate.torus(R=0.1, r=0.01, nu=48, nv=12)     # inside 1, outside 0
sphere = mesh_proc.generate.icosphere(0.02, 3, center=(0, 0, 0.05))
both = mesh_proc.merge(ring, mesh_proc.with_domains(sphere, 2, 0))

st = mesh_proc.surface_topology(both)
print(st.num_components, st.consistently_oriented)               # 2 True
print([(c["genus"], c["closed"]) for c in st.components()])      # [(1, True), (0, True)]
print(mesh_proc.enclosed_volume(both, 1))                         # volume of the ring
row, col, val, shape = st.cell_edge_incidence()                   # for scipy.sparse.coo_matrix
```

A ring has a hole. Currents can circulate around it, which a solver must know about: that is the
cohomology of the surface.

```python
c = mesh_proc.surface_cohomology(ring)
print(c["genus"], c["current_fields"].shape)       # 1 (1, edges): a closed edge cochain per hole
```

Other generators: `icosphere`, `cubesphere`, `box`, `torus`, `uv_sphere`, and the 2D curves
`circle`, `annulus`, `rectangle`; operations: `flip_orientation`, `merge`, `transformed`,
`refine_uniform`, `with_domains`, `triangulate`.

### Time-harmonic fields

A complex field u holds the amplitude of a sinusoidal quantity u(t) = Re(u e^{iωt}).

```python
m = mesh_proc.generate.icosphere(1.0, 2)
m.point_data["u"] = m.points[:, 0] + 1j * m.points[:, 1]
series = mesh_proc.harmonic_time_series(m, steps_per_period=24, frequency=50.0)
mesh_io.write_time_series("tmp/tutorial/u_t.exo", series)         # play it in the viewer
h = mesh_proc.harmonics_of(series, 2)                             # back: u_h0, u_h1 (= u), u_h2
samples = np.random.default_rng(0).standard_normal((16, 3))
assert np.allclose(mesh_proc.idft(mesh_proc.dft(samples, 8), 16), samples)
```

## 6. mesh_bem: boundary element simulations

mesh_bem solves problems where only **surfaces** are meshed: the space around them (air) is
represented exactly by integral operators. That is ideal for eddy currents in conductors
surrounded by air: induction heating, shielding, coils and rings, bus bars, sensors.

It solves, in the frequency domain,

- **2D eddy currents** (long conductors, currents along z): impedance per metre, losses, J and B;
- **3D eddy currents** (E-ψ formulation): conductors with or without holes, uniform fields and
  circular coils as sources, losses, induced currents, H / B / A / E / J anywhere afterwards,
  receiver coils; optionally the surface impedance condition for thin skin depths;
- **transmission problems** (Laplace / Helmholtz on several domains) from the command line.

The math, derivations and validation are in the [manual](mesh_bem/doc/manual/manual.pdf);
the [examples](mesh_bem/examples) go from easy to hard and explain the physics of each case.

### The command line

```sh
B=./build/nob/release/mesh_bem
cd tmp/tutorial
../../$B generate --shape torus --R 0.1 --r 0.01 --nu 48 --nv 12 --out ring.vtu
../../$B info --mesh ring.vtu                       # domains, genus, orientation
../../$B eddy3d --mesh ring.vtu --frequency 50 --conductor domain=1,sigma=5.8e7 \
             --coil 0,0,-0.01,0,0,1,0.08,100 --out ring_result.vtu
../../$B time-series --in ring_result.vtu --steps 24 --out ring_t.exo
cd ../..
```

Every command prints a JSON summary (here: losses about 0.049 W) and writes VTU files.
`mesh_bem help` lists all commands and options.

### From Python

```python
import mesh_bem

ring = mesh_proc.generate.torus(0.1, 0.01, 48, 12)
sol = mesh_bem.solve_eddy3d(ring, frequency=50,
                            conductors=[dict(domain=1, sigma=5.8e7)],     # copper
                            coils=[(0, 0, -0.01, 0, 0, 1, 0.08, 100.0)])  # center, axis, radius, current
print(sol["conductors"][0]["loss_W"], sol["genus"])

mesh_io.write("tmp/tutorial/ring_result.vtu", sol.to_mesh())             # surface + solution
print(sol.fields(np.array([[0.0, 0.0, 0.05]]))["B"])                      # B at a point (complex)
print(sol.coil_circle((0, 0, 0.03), (0, 0, 1), 0.05)["emf"])              # voltage in a pickup coil

n = 61                                                                    # fields on a plane
xs = np.linspace(-0.15, 0.15, n)
X, Z = np.meshgrid(xs, xs)
i = np.arange(n * n).reshape(n, n)
quads = np.c_[i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, 1:].ravel(), i[1:, :-1].ravel()]
plane = mesh_io.Mesh(np.c_[X.ravel(), 0 * X.ravel(), Z.ravel()], [("quad", quads)])
mesh_io.write("tmp/tutorial/plane.vtu", sol.evaluate_on(plane))           # H, B, A, E, J
again = mesh_bem.load_eddy3d(mesh_io.read("tmp/tutorial/ring_result.vtu"))  # no new solve needed
```

Then: `mesh_viewer tmp/tutorial/plane.vtu tmp/tutorial/ring_result.vtu --color B`, and *Animate
one period*.

### Excitation: coils, wire loops, driven rings

The 3D solver is driven by a source field H_s whose currents flow outside the conductors, plus
optionally rings with a prescribed current:

- `uniform_H=(Hx, Hy, Hz)`: a uniform field.
- `coils=[(cx, cy, cz, ax, ay, az, radius, current)]`: thin circular loops (exact field).
- `wires=[dict(points=(n, 3), current=I | voltage=V, radius, resistance, name)]`: closed wire
  loops of any shape, e.g. from a line mesh (gmsh curve) with `mesh_bem.wire_loops(line_mesh)`.
  Field and vector potential by Biot–Savart (exact for straight segments). With `voltage` the
  current is solved for from V = R I + iω Φ (Φ: the total flux through the loop, its own
  inductance with the wire `radius` included); `sol["wires"]` reports current, voltage, flux and
  impedance of every wire.
- a conductor with `current=I, axis=(…)`: a driven ring (one hole), I counter-clockwise about axis.

`sol.fields(points, part=...)` and `sol.evaluate_on(mesh, part=...)` return the `"total"` field
(default), the `"reaction"` of the conductors, or the `"source"` field alone (as in free
space); E and J are always total.

```python
import numpy as np, mesh_bem, mesh_io, mesh_proc
g = mesh_proc.generate
mesh = mesh_proc.merge(mesh_proc.merge(g.icosphere(0.02, 2, [-0.03, 0, 0], inside=1),
                                       g.icosphere(0.02, 2, [0.03, 0, 0], inside=2)),
                       g.torus(0.08, 0.008, 32, 8, inside=3))
t = 2 * np.pi * np.arange(64) / 64                       # a coil as a line mesh (e.g. from gmsh)
pts = np.column_stack([0.06 * np.cos(t), 0.06 * np.sin(t), np.full(64, 0.02)])
coil = mesh_io.Mesh(pts, [("line", np.column_stack([np.arange(64), (np.arange(64) + 1) % 64]))])
loop = mesh_bem.wire_loops(coil)[0]
sol = mesh_bem.solve_eddy3d(mesh, 1000.0,
                            [dict(domain=1, sigma=5.8e7), dict(domain=2, sigma=1e6), dict(domain=3, sigma=5.8e7)],
                            wires=[dict(points=loop, voltage=0.5, radius=1e-3, resistance=0.05, name="coil")])
print(sol["wires"][0]["current"], sol["wires"][0]["impedance"])
print([c["loss_W"] for c in sol["conductors"]], sol["handle_currents"], sol["handle_axes"])
H = sol.fields(np.array([[0.0, 0.0, 0.05]]), part="reaction")["H"]   # the conductors' field only
```



Mesh the conductor surfaces in gmsh and put each conductor's surface into a physical group whose
tag is the domain id (1, 2, ...; the air is 0). Make the surface normals point out of the
conductor (gmsh orients closed surfaces of volumes outward), save as `.msh`. mesh_io reads the
tags as the cell data `gmsh:physical`, which mesh_bem takes as `dom_minus` (with `dom_plus` = 0):

```python
coil_ring = mesh_proc.generate.torus(0.1, 0.01, 48, 12)       # stand-in for a gmsh file:
b = coil_ring.cells[0]                                        # a physical tag per cell
b.cell_data["gmsh:physical"] = np.ones(len(b), dtype=np.int32)
del b.cell_data["dom_minus"], b.cell_data["dom_plus"]
mesh_io.write("tmp/tutorial/ring.msh", coil_ring)

from_gmsh = mesh_io.read("tmp/tutorial/ring.msh")
print(list(from_gmsh.cells[0].cell_data.keys()))              # gmsh:physical, gmsh:geometrical
solver_mesh = mesh_bem.from_mesh_io(from_gmsh, region="gmsh:physical")
print(mesh_proc.surface_topology(from_gmsh).consistently_oriented)
```

Check the orientation (`consistently_oriented`, the viewer's *Tint back faces*) before solving:
it is the most common input error. On the command line the same is `--region-field gmsh:physical`.

### Operators and H-matrices directly: write your own formulation

The solvers are built from pieces you can use yourself: Galerkin matrices of the boundary
integral operators (dense NumPy, or H-matrices as SciPy `LinearOperator`s), the sparse matrices
that couple the spaces (SciPy), the data of a field on the surface, and the cohomology of
surfaces with handles. Custom boundary element formulations can be built as block systems of these operators.

```python
import numpy as np, mesh_bem, mesh_proc
surf = mesh_bem.Surface(mesh_proc.generate.icosphere(0.05, 3))   # any surface mesh
P0, P1, RWG = surf.P0(), surf.P1(), surf.RWG()    # spaces (P0 / RWG also on a subset: cells=[...])

V  = mesh_bem.assemble("V", P0, P0)               # Laplace single layer (k = 0), complex NumPy
K  = mesh_bem.assemble("K", P0, P1)               # double layer, test P0 x trial P1
k  = mesh_bem.wavenumber_from_k2(-1j * 2*np.pi*2000 * 4e-7*np.pi * 1e6)   # conductor: k^2 = -i w mu sigma
E  = mesh_bem.assemble("maxwell_efie", RWG, RWG, k=k)                     # Maxwell single layer
Vh = mesh_bem.assemble_hmatrix("V", P0, P0, eps=1e-6).as_linear_operator()  # compressed

T  = mesh_bem.gradient_matrix(P1, RWG)            # scipy.sparse: grad P1 -> edge circulations
D  = mesh_bem.divergence_matrix(RWG, P0)          # div RWG -> P0  (D @ T == 0)
M  = mesh_bem.mass(RWG, RWG, twisted=True)        # <f_i, f_j x n>
m  = mesh_bem.basis_integrals(P1)                 # <phi_i, 1>, for mean-value constraints

H  = lambda x: np.tile([0, 0, 1.0], (len(x), 1))  # a field: (n, 3) points -> (n, 3) values
hs = mesh_bem.edge_circulations(RWG, H)           # tangential data per edge
qs = mesh_bem.normal_components(P0, H)            # H . n per cell
c  = mesh_bem.handle_fields(surf.RWG())           # genus, handle fields Z_a, classified loops
```

Operator names, kernels and how they map to the notation of the papers:
`mesh_bem/src/mesh_bem/api/operators.hpp`. `mesh_bem/src/python/tests/test_operators.py`
rebuilds the library's own E-psi eddy current solver from these pieces in about 20 lines and
checks that it gives the same solution; C++: example 9 (`mesh_bem_example_09_operator_api`,
results as Eigen matrices through `mesh_bem/api/eigen.hpp`).

### GPU

Built with ROCm or CUDA (`--gpu=auto`, the default, picks what is installed), the near-field
integrals of 3D triangle meshes run on the GPU; results agree with the CPU to round-off.
`MESH_BEM_GPU=0` switches it off at run time. Details: [mesh_bem/README.md](mesh_bem/README.md).

## 7. The whole pipeline

[mesh_bem/examples/python/pipeline.py](mesh_bem/examples/python/pipeline.py) does it all in
~60 lines: generate (or read) a mesh, check it with mesh_proc, solve with mesh_bem, write the
surface result and the fields on a plane with mesh_io, and print the viewer command:

```sh
PYTHONPATH=build/nob/release/python python3 mesh_bem/examples/python/pipeline.py tmp/tutorial/pipeline
./build/nob/release/mesh_viewer tmp/tutorial/pipeline/ring_result.vtu tmp/tutorial/pipeline/plane.vtu
```

## 8. C++

All of the above is C++ underneath; the Python modules are thin bindings. The same pipeline in
C++ is [examples/cpp_pipeline/main.cpp](examples/cpp_pipeline/main.cpp):

```sh
mkdir -p tmp/tutorial/cpp && cd tmp/tutorial/cpp
../../../build/nob/release/mesh_tools_example      # ring.vtu, ring_result.vtu, ring_t.exo
cd ../../..
./build/nob/release/mesh_viewer tmp/tutorial/cpp/ring_t.exo --color J_surface_density
```

The pieces, in short:

```cpp
#include <mesh_io.hpp>                                  // mesh_tools::io::read / write
#include "core/generators/surface_generators.hpp"       // mesh_tools::proc::gen::torus, ...
#include "core/surface/surface_topology.hpp"            // proc::build_surface_topology, component_info
#include <mesh_bem/mesh/proc_bridge.hpp>                 // solver mesh <-> Mesh64
#include <mesh_bem/solver/eddy3d.hpp>                    // bem::solve_eddy3d

mesh_tools::DynamicMesh m = mesh_tools::io::read("ring.vtu");          // any type of index / coordinate
mesh_tools::proc::Mesh64 m64 = m.cast<int64_t, double>();              // what mesh_proc computes on
mesh_tools::bem::Mesh solver_mesh = mesh_tools::bem::from_mesh_io(m);  // what mesh_bem computes on
```

- **mesh_io** (`mesh_io/src/core`): `Mesh<Index, Coords>` with cell blocks, point / cell / field
  data (`Field`: name, components, a `std::variant` of typed vectors); `io::read`, `io::write`,
  `io::open_time_series_reader / writer`, `read_time_series / write_time_series`.
- **mesh_proc** (`mesh_proc/src/core`): free functions on `Mesh64`, grouped by topic:
  `surface.hpp`, `topology/`, `surface/`, `generators/`, `filters/`, `harmonic.hpp`, ...
- **mesh_bem** (`mesh_bem/src/mesh_bem`): its own compact solver mesh; `mesh/proc_bridge.hpp`
  converts. Solvers in `solver/`, operators in `assembly/`, H-matrices in `hmatrix/`.

To make your own program: copy `examples/cpp_pipeline` and add three lines to `nobcpp.cpp`
(next to `mesh_tools_example`): `b.executable("my_tool", "examples/my_tool")->link(bem_targets.core);`
(link `io_targets.core` or `proc_targets.core` if you need less). To use the libraries from
another nobcpp project, include their build modules (`*_build.hpp`) and call
`add_mesh_io(b.scope("path/to/mesh_io"), ...)` etc.; see the [README](README.md).

## 9. For developers

### Layout

```
nobcpp.cpp, nobcpp.hpp   the build (composes the modules below), the build tool
mesh_common/             logging, parallel loops                 mesh_common_build.hpp
mesh_io/                 src/core (library), src/python, src/test, test_meshes   mesh_io_build.hpp
mesh_proc/               src/core, src/python, src/test          mesh_proc_build.hpp
mesh_bem/                src/mesh_bem (library), src/gpu, src/cli, src/python, src/test,
                         examples, doc (manual)                  mesh_bem_build.hpp
mesh_viewer/             src (app, scene, render, ui, shaders, ...)   mesh_viewer_build.hpp
packaging/               PEP 517 backend for `pip install .` (builds only the Python modules)
examples/cpp_pipeline/   the C++ example above
docs/                    design notes, roadmap, review, nobcpp notes
```

Where code goes ([docs/mesh_proc_boundary.md](docs/mesh_proc_boundary.md)):
mesh_io is data and files only; anything a solver, a converter or Python could use is mesh_proc
(correct and explicit first, faster variants tested against it); the viewer owns everything that
only exists to draw fast; mesh_bem owns what only the BEM needs and uses mesh_proc for the rest
([docs/mesh_bem_integration.md](docs/mesh_bem_integration.md)).

### The edit-build-test loop

```sh
./nobcpp release run mesh_proc_test        # builds only what changed, then runs
./nobcpp release run mesh_bem_test -- hmatrix   # one group of tests (name filter)
./nobcpp stats                             # which files are slow to compile
./nobcpp release asan run mesh_proc_test   # with AddressSanitizer + UBSan (own build directory)
```

Before a larger commit, run the test suites once with `asan`: GCC at `-O3` can hide undefined
behaviour that crashes elsewhere (a null access in mesh_proc only showed up in the Windows
build). `./nobcpp release --win` plus `wine build/nob/release-win/<test>.exe` checks the
Windows side from Linux.

`compile_commands.json` is written to the repository root on every build (clangd, IDEs).
Code style: `.clang-format` (run `clang-format -i` on what you touch); comments say what happens
and why; functions short enough to read in one go.

### Typical changes

- **A file format**: `mesh_io/src/core/formats/io_<name>.{hpp,cpp}` with `read_<name>` /
  `write_<name>` and `register_format()`, registered in `mesh_io.cpp`; a round-trip test in
  `mesh_io/src/test`.
- **A mesh algorithm**: a free function on `Mesh64` in `mesh_proc/src/core/<topic>`, a test in
  `mesh_proc/src/test`, a binding in `mesh_proc/src/python/module.cpp` and a pytest in
  `mesh_proc/src/python/test_mesh_proc.py`.
- **A viewer filter**: `mesh_viewer/src/pipeline/` (see `gradient_filter.cpp`); the math goes into
  mesh_proc first.
- **A BEM operator or solver**: see the "Software design" chapter of the manual; kernels are
  templates instantiated in `assembly/inst_*.cpp` (one unit per kernel family keeps builds fast).

Notes on the build tool and open review items: [docs/nobcpp_notes.md](docs/nobcpp_notes.md),
[docs/review_2026-12.md](docs/review_2026-12.md), [docs/roadmap.md](docs/roadmap.md).

## 10. Troubleshooting

| problem | fix |
|---|---|
| `ModuleNotFoundError: mesh_io` | `export PYTHONPATH=$PWD/build/nob/release/python`, or `pip install .` |
| `No reader registered for extension 'exo'` | built with `--no-exodus`; build without it |
| a complex field shows up as `B_real` / `B_imag` | `mesh_io.read(path, merge_complex=True)` (the viewer merges automatically) |
| mesh_bem: "a cell must separate two different domains" | the mesh has no `dom_minus` / `dom_plus`: pass `region="gmsh:physical"` (Python) or `--region-field gmsh:physical` (CLI) |
| mesh_bem: wrong signs, nonsense losses | flipped cells: `mesh_proc.surface_topology(m).consistently_oriented`, *Tint back faces* in the viewer |
| first build is slow | the third-party libraries build once; `./nobcpp release --no-exodus` skips HDF5 / netCDF / SEACAS |
| viewer does not start | Vulkan driver / SDK missing: `vulkaninfo` must work |
