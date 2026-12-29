# mesh_bem

A C++23 boundary element library for **eddy currents in the frequency domain** and related
potential / wave problems, with **pure BEM** (only surfaces are meshed), several subdomains,
conductors with holes (cohomology), 2D and 3D, H-matrix compression and OpenMP parallelism.
Part of mesh_tools: meshes come in and results go out through `mesh_io`, results are viewed in
`mesh_viewer`. Templates are kept where they pay off (innermost quadrature loops) and stopped
there (explicit instantiation, one translation unit per kernel family) so builds stay fast and
incremental.

| | |
|---|---|
| **Manual** (math foundations, derivations, references) | [`doc/manual/manual.pdf`](doc/manual/manual.pdf) (source: [`manual.typ`](doc/manual/manual.typ), Typst) |
| **Examples** (from easy to hard, each explains the physics and the PDE) | [`examples/`](examples) |

## What it can do

- **Operators** (Galerkin, P0 / P1 / RWG spaces, triangles, quads, mixed meshes, segments in 2D):
  single layer, double layer, adjoint double layer, hypersingular (Laplace and Helmholtz with complex
  wave number, 2D and 3D), Maxwell EFIE / MFIE forms, vector single layer.
- **Singular quadrature**: Sauter–Schwab for every pair of touching cells; triangle/quad pairs are
  handled by splitting quads into reference triangles. Graded Duffy rules for log singularities in 2D.
- **Fast methods**: cluster trees, η-admissibility, ACA with QR/SVD recompression, restarted GMRES
  with a near-field preconditioner (ILUT or sparse LU of the H-matrix near field), parallel
  assembly (every near-field cell pair integrated once) and matrix-vector products; dense LU (Eigen)
  for small problems.
- **Free space evaluation** of results at arbitrary points: H, B, A in the air, E, J inside
  conductors (3D); A, J, B (2D, B from exact gradients); **receiver coils** (flux and EMF). Fast:
  all potentials in one pass, ACA far field, exact near-surface quadrature (30 000 points around
  a 3D ring in 5 s, 72 000 points of a 2D problem in 3 s). 3D results are self-contained files
  (solution + materials + source as VTU field data) that can be evaluated later.
- **Time domain**: complex results → time steps over a period (VTU series + `.pvd`).
- **2D and transmission drivers** (Python `mesh_bem.drivers.*`, C++ `src/mesh_bem/drivers/*`, the same steps):
  - `transmission_stf`: scalar transmission problems on any number of domains (single-trace
    formulation), Laplace or Helmholtz per domain, incident fields, floating constants.
  - `eddy2d`: 2D eddy currents (multiple conductors, holes, current or voltage driven,
    uniform fields, line currents) as a transmission problem: impedance, losses, A and J anywhere.
- **3D eddy currents as drivers** (every step written out; Python `mesh_bem.drivers.*` with a
  command line, the same steps in C++ `src/mesh_bem/drivers/*`, also `mesh_bem eddy3d --formulation`):
  - `eddy3d_hpsi`: Maxwell–Calderón in the conductors, magnetic scalar potential ψ in the air,
    **conductors with holes** through surface cohomology (tree–cotree + classification by linking
    numbers) and Faraday constraints. Per conductor optionally the **surface impedance condition**
    (model error 6 % at a/δ = 3, 0.1 % at a/δ = 10 against the full model), driven rings,
    voltage-driven wires.
  - `eddy3d_ephi`: the E-based BEM–BEM coupling (Hiptmair 2007): all 2g cohomology
    fields as unknowns, **no inside/outside classification** — solves conductors where the
    classification fails (thin walls, CAD slivers). Per conductor optionally the **surface impedance
    condition** (the same model as in H-ψ; the full model stays the default for conductors the field
    penetrates).
  - `eddy3d_compare`: both on one scene, compared on gauge-invariant quantities, with convergence
    rates of the differences.
  - Both return the formulation-neutral `EddySolution` (surface traces): losses, fields anywhere,
    receiver coils, save / load.
- **Topology** of surface meshes: components, Euler characteristic, genus, homology generators,
  inside/outside classification of loops, cohomology fields — from mesh_proc, like the mesh
  generators and operations (`mesh/proc_bridge` converts the solver mesh).
- **I/O**: VTU through mesh_tools' `mesh_io`; results are the mesh plus named (complex) fields.
- **Interfaces**: command line tool (`mesh_bem`), JSON configs, Python module (nanobind).
- **Profiling**: nested timers and memory (RSS, peak, matrix sizes) with `--profile`.

### Validation (all in `src/test`, run with `./nobcpp release run mesh_bem_test`)

| test | reference | result |
|---|---|---|
| Laplace V, K, K', W on the sphere | spherical harmonic eigenvalues | < 0.3 % on coarse meshes, tri and quad |
| Calderón identities (Laplace, Helmholtz complex k, 2D K0 kernel) | exact fields | O(h²) convergence |
| permeable sphere in uniform field (transmission) | 3/(μr+2) H0 | 3·10⁻⁶ at 1922 unknowns |
| round wire impedance (2D eddy) | Bessel I0/I1 | 2·10⁻⁴ (R), losses = ½RI² |
| tube with hole (2D eddy) | Bessel I/K | 1·10⁻⁴ |
| cylinder in transverse field (shielding) | Bessel | < 1 % |
| conducting sphere in uniform field (3D eddy) | Landau–Lifshitz dipole | 1 % at 2562 unknowns, O(h²); losses 0.7 % |
| conducting sphere + circular loop coil (3D eddy) | multipole series | 0.8 %, O(h²) |
| field evaluation: sphere, H outside / E inside / coil flux | dipole field / j₁(kr) mode / dipole flux | 1 % / 1.7 % / 1 % |
| thin ring in axial field (3D eddy, genus 1) | RL circuit model | 4 % (polygonal cross-section), losses 1.3 % |
| impedance condition vs full model (sphere, a/δ = 1, 3, 10, 30) | full BEM, analytic | model error 400 %, 6 %, 0.1 %, 0.004 % |
| impedance condition on a ring, r/δ = 10 | inductive limit | 3 % |
| H-matrix vs dense | | matvec error ~10⁻⁷ at ε = 10⁻⁶ |

## Building

mesh_bem is built with the rest of mesh_tools (see the [top-level README](../README.md#building)):
a C++23 compiler (GCC 14+), `git`, `cmake` and OpenMP; Eigen, zlib, nanobind and mesh_io's
dependencies are fetched. From the repository root:

```sh
./nobcpp release                                   # everything, including mesh_bem
./nobcpp release run mesh_bem_test                 # C++ validation tests (about 1 min on 32 threads)
./nobcpp release run mesh_bem_test -- --quick      # without the long solves (SLOW_TEST; what CI runs)
PYTHONPATH=build/nob/release/python python3 -m pytest mesh_bem/src/python/tests   # Python tests (numpy, pytest)
```

Build options (`./nobcpp help`):

- `--gpu=auto|hip|cuda|off`, `--gpu-arch=`, `--cuda-host-cxx=`: GPU offload, see below. Each
  `--gpu` value builds into its own directory (`build/nob/release-gpu_cuda`, ...).
- `--no-openmp`: serial assembly and H-matrix.
- `--blas=openblas|mkl`: Eigen forwards dense GEMM / LU / QR / SVD to OpenBLAS + LAPACKE or MKL
  (pkg-config); dense complex LU about 3x faster on 4 cores (58 vs 18 GFlop/s).

To embed mesh_bem in another nobcpp project, include `mesh_bem_build.hpp` after the mesh_common,
mesh_io and mesh_proc build modules and call
`mesh_tools_build::add_mesh_bem(b.scope("path/to/mesh_bem"), io_targets, proc_targets)`.

**GPU.** The near field and dense assembly can run on an AMD or NVIDIA GPU from one source
(`src/gpu/pair_engine.cu`, HIP or CUDA through `src/gpu/gpu_compat.hpp`). `--gpu=auto` (default) builds
with HIP if ROCm is found (`$ROCM_PATH` or `/opt/rocm`; built for the AMD GPU in this machine, without one name
it with `--gpu-arch=gfx1201` or use `--gpu=cuda` / `--gpu=off`), else with CUDA if
`nvcc` is found (`$CUDA_PATH`, `$CUDA_HOME`, `/opt/cuda`, `/usr/local/cuda` or `PATH`; built for the
oldest NVIDIA GPU in this machine, without one for nvcc's default; newer cards run it too), else without GPU, so no GPU toolkit is ever required. Pascal (`sm_61`, GTX 10xx) needs CUDA 12.x
(CUDA 13 dropped it), e.g. in a micromamba environment:
`CUDA_PATH=~/micromamba/envs/cuda12 ./nobcpp release --gpu=cuda` (conda's g++ next to `nvcc` is used as
host compiler, or `--cuda-host-cxx=`; the device code only sees the plain C++17 header
`mesh_bem/gpu/gpu.hpp`). At run time: `MESH_BEM_GPU=0` uses the CPU only,
`MESH_BEM_GPU_FP32_FAR=1` evaluates well separated pairs in single precision (faster on consumer cards,
errors ≈ 10⁻⁷ relative, below the ACA tolerance), `MESH_BEM_GPU_TIMING=1` prints kernel times. The first use
tries a tiny kernel: if the GPU does not run it (e.g. built for another one), the CPU does the work, and
`gpu::device_info()` says why. So it does for AMD chips on which HIP would abort the program: those of the
`gfx9` family whose driver does not say whether they retry page faults ("xnack"), like `gfx90c` in Ryzen 5000 laptops.
These can be talked into it with kernels for a similar chip (`--gpu-arch=gfx900`, and `HSA_OVERRIDE_GFX_VERSION=9.0.0` at
run time). The results are right, but a Ryzen 7 PRO 5850U takes 1.6 times as long as with its CPU alone. Supported
on the GPU: 3D Laplace / Helmholtz / Maxwell forms on triangle meshes (P0, P1, RWG); quads and 2D stay
on the CPU. Speed-ups in [doc/benchmarks](doc/benchmarks/README.md#gpu-offload-rx-9070-xt-gtx-1080-ti).

## Usage

### Command line

```sh
B=build/nob/release/mesh_bem
$B help
$B generate --shape torus --R 0.1 --r 0.01 --nu 48 --nv 12 --out ring.vtu
$B info --mesh ring.vtu                                  # domains, genus, orientation
$B eddy3d --mesh ring.vtu --frequency 50 --conductor domain=1,sigma=3.5e7 \
          --coil 0,0,-0.01,0,0,1,0.08,100 --out ring_result.vtu --profile
$B generate --shape annulus --radius 0.01 --inner-radius 0.007 --n 128 --out tube.vtu
$B eddy2d --mesh tube.vtu --frequency 2000 --conductor domain=1,sigma=3.5e7,current=1 \
          --grid tube_J.vtu --grid-box -0.012,-0.012,0.012,0.012
$B run config.json                                       # the same options as a JSON object

# evaluate a saved 3D result without solving again
$B evaluate --result ring_result.vtu --probe 0,0,0.05 --receiver 0,0,0.02,0,0,1,0.04 \
            --field-grid plane.vtu --grid-origin -0.1,0,-0.1 --grid-u 0.2,0,0 --grid-v 0,0,0.2
# complex amplitudes -> 24 time steps of one period (open plane_t.pvd in ParaView)
$B time-series --in plane.vtu --steps 24 --out plane_t       # plane_t.pvd + plane_t_NNNN.vtu
$B time-series --in plane.vtu --steps 24 --out plane_t.exo   # or one Exodus II file
```

Solver options: `--hmatrix` (H-matrix + GMRES), `--preconditioner ilu|lu|none` (near-field
preconditioner, default ilu), `--aca-eps`, `--eta`, `--tol`, `--threads`, `--profile`.

Every command prints a JSON summary (impedances, losses, handle currents, timings) and writes a
VTU file with the results (complex fields as `<name>_real` / `<name>_imag`, plus `<name>_abs`).
Meshes: VTU with line cells (2D, z = 0) or triangle / quad cells (3D); the integer cell data
`dom_minus` / `dom_plus` give the domain on each side (the normal points from `dom_minus` into
`dom_plus`; domain 0 is the unbounded air). A single `region` field (e.g. from gmsh) is used as
`dom_minus` with `dom_plus = 0`; the field names are options (`--dom-minus-field` ...).

Look at results with mesh_tools' `mesh_viewer` (or ParaView): `mesh_viewer ring_result.vtu`.

### Python

`pip install .` from the repository root, or `PYTHONPATH=build/nob/release/python` after
`./nobcpp release`. Every function taking a mesh also takes a `mesh_io.Mesh` (domains from the cell
data `dom_minus` / `dom_plus`, or `region`; `mesh_bem.from_mesh_io(mesh, dom_minus=..., ...)` for
other names), and results come back as `mesh_io.Mesh` objects: `sol.to_mesh()` (the surface with
the solution, `mesh_bem.load_solution(mesh)` takes it back) and `sol.evaluate_on(mesh)` (a copy of
any mesh with the fields at its points). The whole pipeline (mesh_io, mesh_proc, mesh_bem, viewer):
[`examples/python/pipeline.py`](examples/python/pipeline.py).

```python
import mesh_bem, mesh_io, mesh_proc, numpy as np

from mesh_bem.drivers import eddy3d_hpsi, eddy3d_ephi

mesh = mesh_proc.generate.icosphere(0.05, 3)      # any mesh_io.Mesh (tags, or bodies from the geometry)
scene = mesh_bem.EddyScene(2000, [dict(domain=1, sigma=1e6)], coils=[(0, 0, 0.1, 0, 0, 1, 0.075, 1.0)])
sol = eddy3d_hpsi.run(mesh, scene)                # or eddy3d_ephi.run(...); mesh_bem.cpp_drivers.* in C++
print(sol["conductors"][0]["loss_W"])
f = sol.fields(np.array([[0, 0, 0.15], [0.01, 0, 0]]))     # H, B, A (air), E, J (inside)
print(sol.coil_circle((0, 0, 0.12), (0, 0, 1), 0.05))       # receiver: flux, EMF
sol.save("sphere_result.vtu"); again = mesh_bem.load_solution("sphere_result.vtu")
mesh_bem.time_series("sphere_result.vtu", "sphere_t", steps=24)

print(mesh_bem.run("eddy2d", mesh="tube.vtu", frequency=50, conductor=["domain=1,sigma=5.8e7,current=1"]))
print(mesh_bem.profile_report())
```

Excitation (`mesh_bem.EddyScene`): `uniform_H`, circular `coils`, `wires=[dict(points, current | voltage,
radius, resistance)]` (closed wire loops of any shape, `mesh_bem.wire_loops(line_mesh)` from a line
mesh; voltage-driven wires get their current from V = R I + iω Φ), and driven rings
(`dict(domain=..., current=I, axis=...)`). `sol.fields(pts, part="total" | "reaction" | "source")`.
Voltage-driven wires: both H-ψ drivers (by superposition: one solve per wire with unit current, then
the circuit equations with `scene.wire_inductance()` and the reaction flux); the command line tool
knows `uniform_H` and circular coils.

Building blocks (your own formulation from the library's pieces, as the drivers do; C++:
`src/mesh_bem/api/operators.hpp`, `linalg/linear_operator.hpp`):

```python
surf = mesh_bem.Surface(mesh); P0, P1, RWG = surf.P0(), surf.P1(), surf.RWG()
hm = mesh_bem.HMatrix(eps=1e-6)                                  # or mesh_bem.Dense()
E = mesh_bem.assemble("maxwell_efie", RWG, RWG, k=k, compression=hm)   # an Operator (C++)
T, D = mesh_bem.gradient_matrix(P1, RWG), mesh_bem.divergence_matrix(RWG, P0)  # sparse Operators
Z = mesh_bem.cochain_matrix(mesh_proc.surface_cohomology(mesh), RWG)   # cohomology as RWG
S = mesh_bem.block([[E, E @ T], [T.T @ E, T.T @ E @ T + mesh_bem.rank_one(m, m)]])  # composed in C++
x, info = mesh_bem.gmres(S, b, M=mesh_bem.preconditioner(S, "ilu"))   # or mesh_bem.lu_factor(S).solve(b)
```

### Examples

`./nobcpp release run mesh_bem_example_05_skin_effect_wire` etc. (run from any directory; they write VTU files
into the current directory).

| # | example | physics | method |
|---|---|---|---|
| 1 | meshes and topology | domains, genus | mesh generators, Euler characteristic, linking numbers |
| 2 | capacitance (sphere, cube) | electrostatics, diffusion | Laplace, first-kind equation, dense LU |
| 3 | permeable sphere | magnetic shielding, dielectrics | two-domain transmission (STF) |
| 4 | H-matrix scaling | — | ACA, compression, time and memory |
| 5 | skin effect in a wire | AC resistance | 2D eddy currents, Bessel reference |
| 6 | proximity effect, bus bars | power electronics | 2D eddy currents, current density maps |
| 7 | induction heating of a sphere | induction heating, NDT | 3D eddy currents, coil source |
| 8 | Thomson jumping ring | shorted turns, Lenz's law | 3D eddy currents with cohomology |
| 9 | operator API | capacitance, de Rham sequence | matrices out (Eigen), own formulation |

`mesh_bem/examples/python/plot_eddy_currents.py` solves a 2D proximity-effect problem (two wires, ±1 A,
10 kHz) and a copper ring under a coil (3D, with cohomology) from Python and renders current
densities, |B| and field lines with pyvista (`pip install pyvista`; `xvfb-run -a` on machines without
display). Images go to `build/plots/`.

## Layout

```
mesh_bem_build.hpp  nobcpp build module: add_mesh_bem()
src/mesh_bem/   the library (#include <mesh_bem/...>, namespace mesh_tools::bem)
  core/         vectors, types, profiling
  quadrature/   Gauss, graded rules, Sauter–Schwab
  mesh/         the solver mesh, its bridge to mesh_proc, and adapters for mesh_proc's
                generators, operations and topology
  topology/     cohomology (mesh_proc's, on solver meshes)
  geometry/     reference cells -> physical cells (templates)
  space/        P0, P1, RWG
  kernel/       fundamental solutions, complex Bessel K0/K1
  assembly/     forms, pair integrator (templates), evaluators, inst_*.cpp (explicit instantiation),
                layer potentials
  hmatrix/      cluster tree, block partition, ACA, H-matrix
  linalg/       dense matrices (Eigen backed), sparse, operator algebra, GMRES
  transmission/ transmission problem data, TransmissionSolution evaluation, domain_traces
  eddy2d/       Eddy2DScene, Eddy2DSolution: 2D eddy current sources, results, evaluation
  eddy/         EddyScene, EddySolution: formulation-neutral 3D eddy current results
  drivers/      eddy3d_hpsi, eddy3d_ephi, eddy2d, transmission_stf (formulations composed from the
                building blocks)
  reference/    analytic solutions (sphere in a field / coil, thin ring)
  sources/      uniform fields, loop coils (field and vector potential)
  io/           VTU via mesh_io, fields, JSON
  app/          command layer shared by CLI and Python
  gpu/          plain C++ interface of the GPU offload (gpu.hpp), CPU stub without a GPU backend
src/gpu/        device code: one source for HIP and CUDA (pair_engine.cu, gpu_compat.hpp)
src/cli/        command line tool mesh_bem
src/python/     nanobind module mesh_bem_core (module.cpp), package mesh_bem/, tests
src/test/       unit and validation tests (mesh_bem_test)
src/bench/      mesh_bem_bench
src/scaling_study/  scaling study of the 3D eddy current solver (driver: run_study.py)
examples/       8 example programs (mesh_bem_example_NN_name) and a Python plotting example
doc/            manual (Typst), benchmarks
```

Code style: mesh_tools' `.clang-format` (Microsoft based, braces everywhere, 120 columns).

### Benchmarks

`./nobcpp release run mesh_bem_bench` (or `mesh_bem_bench quick`) prints dense vs H-matrix assembly times,
compression, memory and matvec times for P0/P1 operators, GMRES iterations with and without
preconditioner, and the profiler table (time and memory per step).

The scaling study of the 3D eddy current solver (sizes, threads, accuracy, memory) and the
profiling-driven speed-ups are in [doc/benchmarks/README.md](doc/benchmarks/README.md): full BEM
with 10k unknowns went from 150 s / 4.7 GB to 37 s / 0.9 GB on 4 threads.

## Status and limitations

See the last chapter of the manual: 3D conductors must be surrounded by air (no touching conductors
yet), no permeable non-conducting regions in 3D, low frequency breakdown of the EFIE part for
|k|h ≪ 1, flat cells only; the near-field preconditioner is algebraic (no Calderón preconditioning). The
GPU offload covers the cell pairs of the near field and dense assembly; ACA, matrix-vector products and the
solver are still on the CPU (see the manual).
