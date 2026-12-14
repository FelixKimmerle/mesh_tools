# mesh_tools

> [!IMPORTANT]
> **Pre-alpha software (`v0.0.0.x`; first alpha will be `v0.0.1`):** APIs, file layouts, CLI flags, and UI are actively evolving and subject to change.
> This project uses an experimental single-header C++ build system, [nobcpp](https://github.com/FelixKimmerle/nobcpp).
>
> **Development note:** This project started as an experiment in how far a single developer with limited spare time can push a full C++23 numerical simulation, mesh-processing, and Vulkan visualization stack by using LLMs heavily during implementation. The system architecture, numerical formulations, data layouts, and test criteria are human-directed, and the solvers are validated against analytical references, while LLMs acted as a force multiplier to generate boilerplate, bindings, and scaffolding. As `v0.0.0.x` pre-alpha software, some rough edges remain.

C++23 tools for unstructured meshes: **`mesh_io`** (fast C++ library and `pip`/`uv`-installable Python drop-in replacement for [nschloe/meshio](https://github.com/nschloe/meshio) supporting VTU, Legacy VTK, Exodus II, Gmsh, ParaView PVD, STL, and OBJ, including streaming time series), **`mesh_proc`** (parallel geometry, topology, spatial queries, and filters), **`mesh_bem`** (boundary element solvers: eddy currents in 2D / 3D, transmission problems, H-matrices, optional HIP / CUDA offload), and **`mesh_viewer`** (a lightweight ParaView replacement built on Vulkan, SDL3, and Dear ImGui).

The stack is designed for first-class usability from both **C++ and Python**: all core data structures, algorithms, solvers, and rendering live in C++23, and the Python modules are intentionally shallow `nanobind` bindings that map directly onto the C++ API without reimplementing logic in Python.

**New here? Start with the [tutorial notebook](TUTORIAL.ipynb)**: building, Python and C++ usage of every module, from reading a file to a full simulation with rendered figures.

### Platform support & testing

- **Architecture & graphics**: `x86_64` (`x64`) only; `mesh_viewer` requires a **Vulkan 1.1** renderer (dedicated/integrated GPU, or CPU software rendering via Mesa `lavapipe`).
- **Python**: Python **3.12 and newer** (built against the Python stable ABI, so one wheel covers 3.12+).
- **macOS**: Building and running on macOS may work, but it is **never tested** — users are welcome to try and report issues, with no guarantees on stability or whether it works out of the box.
- **Development machine**: x86_64 with an AMD dedicated GPU (Radeon RX 9070 XT) running **EndeavourOS** (`BUILD_ID=2026.08.15`, rolling Arch-based).
- **Tested in CI / releases**:
  - **Linux**: Ubuntu 24.04 (native CI), `manylinux_2_28` x86_64 wheels and standalone viewer, smoke-tested in containers on **Ubuntu 20.04**, **Ubuntu 24.04**, **Debian 12**, **Rocky Linux 8**, **Fedora (latest)**, and **Arch Linux (latest)**.
  - **Windows**: `windows-latest` (x64, `clang-cl`, Vulkan tested on Mesa `lavapipe`).

![Time-series scalar field, vector glyphs, and timeline playback in mesh_viewer](docs/images/heart.png)

The exploded view shrinks every cell towards its center so the interior of a volume mesh becomes visible:

![Exploded view of the heart model](docs/images/heart_exploded.png)

Selection and hover ID labels distinguish surface faces from whole 3D elements, with leader-line callouts and an inspector card:

![Selection and hover ID labels on a tetrahedron in mesh_viewer](docs/images/heart_id_labels.png)

## Components

| Directory | What it is |
|-----------|------------|
| [`mesh_common`](mesh_common) | Shared infrastructure: logging (channels, sinks for terminal / file / UI) and parallel execution helpers (`parallel::for_chunks`, `for_each_index`, `invoke` on `std::jthread`). |
| [`mesh_io`](mesh_io/README.md) | Mesh data structures, file formats, and a nanobind Python module (`pip` / `uv` installable). Formats: **VTU** (`.vtu`, ascii / binary / appended, zlib, all numeric types, composite cell decomposition), **Legacy VTK** (`.vtk`), **Exodus II** (`.e` / `.exo` / `.ex2` / `.g` / `.gen`, single-step and multi-step time series), **Gmsh** (`.msh` v2.2 & v4.1, ascii & binary), **ParaView PVD** (`.pvd` time series), **STL** (`.stl`), and **Wavefront OBJ** (`.obj`). |
| [`mesh_proc`](mesh_proc/README.md) | Computational geometry, topology, and filters on top of `mesh_io` (with Eigen), parallel where it matters: outer surface / edge / node extraction, unique entity IDs (`MeshTopology`: original vs induced, adjacency), face triangulation, normals, cell centers / boxes, subsets, BVH + ray intersection, gradient filter, spatially uniform glyph thinning, and surface meshes (generators, refinement and other operations, oriented topology and incidence matrices, homology / cohomology of closed surfaces, linking numbers). Math only — no graphics dependencies. |
| [`mesh_bem`](mesh_bem/README.md) | Boundary element methods on surface meshes (Galerkin P0 / P1 / RWG, Laplace / Helmholtz / Maxwell, Sauter–Schwab quadrature), H-matrices with ACA and GMRES, solvers for scalar transmission problems and 2D / 3D eddy currents (conductors with holes through surface cohomology), field evaluation, CLI, Python module, and an optional GPU offload (one source for HIP and CUDA). Validated against analytic references; manual in [`mesh_bem/doc/manual`](mesh_bem/doc/manual/manual.pdf). |
| [`mesh_viewer`](mesh_viewer/README.md) | Interactive viewer: dockable panels (Scene, Properties, Settings, Log), streaming Exodus II & PVD time-series playback, complex fields (parts, or played over one period as time steps), back-face tint for orientation checks, processing pipeline (Gradient, Glyphs), exploded view (vertex pulling), CPU ray-tracing / GPU ID-buffer picking, coloring with legends, field-data plots (ImPlot), and Selection+Hover / Whole-Element ID labels. |

## Python

`pip install .` (or `uv pip install .`) builds `mesh-tools` with four modules (`mesh_io` is pulled in from `mesh-io`) that share one mesh type, `mesh_io.Mesh`:

| module | |
|---|---|
| `mesh_io` | read / write meshes and time series (meshio drop-in, below) |
| `mesh_proc` | geometry, topology and filters: `extract_surface`, `extract_cells`, `triangulate`, `bounds`, `cell_centers`, `mean_edge_length`, `add_gradient`, `field_range`, `topology()` (ids and adjacency of nodes / edges / faces / elements as NumPy arrays); surface meshes: `generate.*` (icosphere, cubesphere, box, torus, circle, annulus, rectangle, uv_sphere), `merge`, `refine_uniform`, `flip_orientation`, `transformed`, `enclosed_volume`, `surface_topology()` (oriented edges, components, genus, incidence matrices for scipy), `surface_cohomology()` (homology loops, cohomology fields), `linking_number`; time-harmonic fields: `real_at_phase`, `harmonic_time_series` (complex fields -> `mesh_io.TimeSeries`), `harmonics_of`, `dft` / `idft` |
| `mesh_bem` | boundary element solvers; takes `mesh_io.Mesh` objects, gives results back as `mesh_io.Mesh` objects |
| `mesh_viewer` | images of meshes and results for notebooks and scripts (offscreen, no display needed): `Figure`, coloring, exploded view, camera, highlights, time steps; also the blocking interactive window `show()`; in the pip package ([design](docs/python_viewer.md), [tutorial notebook](TUTORIAL.ipynb)) |

```python
import mesh_io, mesh_proc, mesh_bem

ring = mesh_io.read("ring.vtu")                      # triangles, dom_minus / dom_plus as cell data
print(mesh_proc.bounds(ring), mesh_proc.surface_topology(ring).components())   # genus, closed, ...
sol = mesh_bem.solve_eddy3d(ring, frequency=50, conductors=[dict(domain=1, sigma=5.8e7)],
                            coils=[(0, 0, -0.01, 0, 0, 1, 0.08, 100.0)])
mesh_io.write("ring_result.vtu", sol.to_mesh())      # surface + solution (mesh_bem.load_eddy3d reads it back)
mesh_io.write("plane.vtu", sol.evaluate_on(mesh_io.read("plane.vtu")))   # H, B, A, E, J at its points
```

Releases (Linux and Windows x86_64 wheels; see [docs/releasing.md](docs/releasing.md)):

```sh
pip install mesh-tools   # or: uv add mesh-tools / uv tool install mesh-tools (only the viewer command)
mesh-viewer heart.vtu    # the viewer as a command (also: python -m mesh_viewer heart.vtu)
```

`mesh-tools` is everything; it pulls in `mesh-io` (the `mesh_io` module, also usable on its own:
`pip install mesh-io`). From this repository:

```sh
pip install .            # or: uv pip install .  (needs mesh-io of the same version, see docs/releasing.md)
pip install -e .         # editable, all modules: points at build/nob/release/python
pip install . --config-settings=gpu=off      # mesh_bem without GPU offload (auto: HIP / CUDA if found)
pip install . --config-settings=viewer=off   # without mesh_viewer (auto: built if Vulkan is found)
```

Without installing, after `./nobcpp release`: `PYTHONPATH=build/nob/release/python`. A complete
example is [`mesh_bem/examples/python/pipeline.py`](mesh_bem/examples/python/pipeline.py).

Every function and class has a docstring with its parameters (`help(mesh_io.read)`,
`help(mesh_bem.solve_eddy3d)`; `help(mesh_io)` lists the file formats and their options), and
the packages ship type stubs (`.pyi`): editors complete with signatures and docs, and pyright /
Pylance, mypy and ty check calls (NumPy arrays as `NDArray[numpy.float64]` etc.). In an editor
without a Python language server (e.g. Helix with only ruff, a linter), add one: `uv tool
install ty` (Helix uses it as is) or basedpyright. For an uninstalled build, point the checker at
`build/nob/release/python` (`MYPYPATH`, pyright's `extraPaths`).

### `mesh_io`

`mesh_io` is a drop-in replacement for `nschloe/meshio` for the most common unstructured-mesh workflows, returning zero-copy NumPy views where possible:

```python
import numpy as np
import mesh_io

# Single-mesh read / write (supports VTU, VTK, Exodus II, Gmsh, STL, OBJ)
mesh = mesh_io.read("res/heart_coarse.vtu")
print([(b.type, len(b)) for b in mesh.cells])   # [('tetra', 17821)]
mesh_io.write("out.vtu", mesh, binary=True, compression="zlib")

# Streaming time series (Exodus II or ParaView PVD)
with mesh_io.TimeSeriesWriter("sim.exo", compression_level=1) as writer:
    writer.write_points_cells(mesh.points, mesh.cells)
    for k, t in enumerate([0.0, 0.5, 1.0]):
        writer.write_data(t, point_data={"u": np.full(len(mesh.points), t)})

with mesh_io.TimeSeriesReader("sim.exo") as reader:
    pts, cells = reader.read_points_cells()
    t1, pd1, cd1 = reader.read_data(1)
```

See [`mesh_io/README.md`](mesh_io/README.md) for the complete Python API, node-order notes, and supported formats.

## Using `mesh_io` from C++

Formats register lazily on first call. Both single-mesh and streaming time-series I/O are available in `mesh_tools::io`:

```cpp
#include <mesh_io.hpp>

using namespace mesh_tools;

// Read and convert to concrete index / coordinate types if desired
io::DynamicMesh dyn = io::read("res/heart_coarse.vtu");
auto mesh = dyn.cast<int64_t, double>();

// Write in any registered format (inferred from extension or {"file_format", ...})
io::write(dyn, "out.msh", {{"file_format", "gmsh41"}, {"binary", true}});

// Streaming / random-access time series (Exodus II or PVD)
auto reader = io::open_time_series_reader("sim.exo");
io::DynamicMesh base = reader->read_mesh();
for (size_t k = 0; k < reader->num_steps(); ++k)
{
    io::TimeStep step = reader->read_step(k);
    io::apply_time_step(base, std::move(step));
}
```

To embed `mesh_io` into another `nobcpp` project without `mesh_proc` or `mesh_viewer`, use `nob::Scope` with `mesh_common_build.hpp` and `mesh_io_build.hpp` (`mesh_proc/mesh_proc_build.hpp` adds `mesh_proc`; see [`mesh_io/README.md`](mesh_io/README.md#standalone-c-nobcpp)).

## Using the viewer

```sh
mesh_viewer res/heart_coarse.vtu               # or File > Open (Ctrl+O)
mesh_viewer res/heart_wave.exo --color wave    # opens an 8-step Exodus II time series
```

| Input | Action |
|-------|--------|
| left mouse drag / middle mouse drag / wheel | rotate / pan / zoom |
| `F` / `Ctrl+F` / `Shift+F` / `T` | focus the selection (orbit around it; nothing selected: fit all) / center on it without zooming / fit all / isometric view |
| `Ctrl+Space` | quick launcher: search and create generators or apply filters |
| `Shift+Space` or *Explode* | toggle the exploded view (gap in *Settings*) |
| right click | select the object, click again for the cell under the cursor |
| `B` + right click, `Shift` + right click, `Ctrl` + right click | select a cell block, add / remove, one level up |
| `Ctrl+A` / `Delete` | select all on the current level / remove the selected meshes |
| `N` / `E` / `G` / `C` | toggle node / edge / face / cell ID labels |
| `Space` / `Left` / `Right` (`[` / `]`) | play/pause / step through a loaded time series |
| `F12` | save a cropped PNG screenshot of the 3D view |
| axis triad (top right), *View > Camera* | look along an axis or isometric view |
| toolbar | explode, ID labels, hover mode (Face / Element), coloring of the selected object |

All controls, CLI options (`--screenshot`, `--filter`, `--color`, `--step`, `--select-cell`, ...), rendering internals, and source layout are documented in [`mesh_viewer/README.md`](mesh_viewer/README.md).

## Building

### Prerequisites

- A **C++23 compiler** (GCC 14+, Clang 18+, or MSVC 2022)
- `git` and `cmake` (used for fetched third-party libraries)
- **Python 3.12+ development headers** (only for the Python modules; built for the stable ABI, so they also work with every later Python)
- **Vulkan SDK** (headers, loader, and `glslc`; only for `mesh_viewer`)
- **OpenMP** (for `mesh_bem`; `--no-openmp` builds it serial), optionally ROCm (`hipcc`) or CUDA (`nvcc`) for its GPU offload (`--gpu=auto|hip|cuda|off`, see [`mesh_bem/README.md`](mesh_bem/README.md#building))

All other dependencies (zlib, HDF5, netCDF-c, Sandia SEACAS Exodus II, nanobind, Eigen, SDL3, Dear ImGui docking, ImGuiFileDialog, ImPlot) are fetched and built statically from source from the pinned commits in [`nobcpp.lock`](nobcpp.lock).

### With `nobcpp`

[nobcpp](https://github.com/FelixKimmerle/nobcpp) is a single-header C++ build tool: the build graph lives in [`nobcpp.cpp`](nobcpp.cpp) and rebuilds itself automatically whenever it changes.

```sh
# Linux / macOS
c++ -std=c++20 -o nobcpp nobcpp.cpp    # once; afterwards ./nobcpp keeps itself up to date
./nobcpp                               # debug build of all targets
./nobcpp release                       # release build of all targets
./nobcpp run mesh_viewer               # build and start the viewer
./nobcpp release run mesh_io_test      # release build + run mesh_io tests
./nobcpp stats                         # per-file compile times
./nobcpp help                          # all commands and options
```

On **Windows** (from a Developer Command Prompt / PowerShell with `clang-cl` or `cl`, `cmake`, `git`, and `%VULKAN_SDK%` for `mesh_viewer`):

```bat
clang-cl /std:c++20 /EHsc nobcpp.cpp /Fenobcpp.exe
.\nobcpp.exe release
```

Outputs are placed in `build/nob/<profile>/` (executables, compiled SPIR-V shaders, and in `python/` the Python modules `mesh_io`, `mesh_proc`, `mesh_bem`, and `mesh_viewer`), and `compile_commands.json` is written to the repository root on every build.

To build **`mesh_io` standalone** (without `mesh_proc`, `mesh_viewer`, or Vulkan):

```sh
cd mesh_io
c++ -std=c++20 -o nobcpp nobcpp.cpp
./nobcpp release build mesh_io
./nobcpp release run mesh_io_test
```

`--no-exodus` (here or in the full build) skips Exodus II and with it HDF5, netCDF-c and SEACAS, the slowest part of a clean build.

### Cross-compiling for Windows from Linux (`clang-cl` + `xwin` + `wine`)

On Linux you can cross-compile native Windows x86_64 `.exe` binaries and the Windows Python `.pyd` extension directly from `nobcpp.cpp` using `clang-cl`, `lld-link`, and an [xwin](https://github.com/Jake-Shadle/xwin) MSVC/Windows SDK sysroot:

```sh
# Once: fetch MSVC CRT + Windows SDK into ~/.cache/xwin
xwin --accept-license --arch x86_64 splat --use-winsysroot-style --output ~/.cache/xwin

# Cross-compile into build/nob/release-win/ (pass --xwin=/path if stored elsewhere;
# if a Windows CPython root exists at build/nob/_xwin/python or --win-python=/path,
# mesh_io.cp3XX-win_amd64.pyd is also built automatically)
./nobcpp release --win build mesh_common_test mesh_io_test mesh_proc_test mesh_io mesh_viewer

# Run C++ tests, Python extension tests, or the Vulkan viewer under Wine
wine build/nob/release-win/mesh_io_test.exe
wine build/nob/release-win/mesh_viewer.exe res/heart_wave.exo --color wave --filter Glyphs
```

(`zlib`, `HDF5`, `netCDF-c`, `SEACAS` (full Exodus II + NetCDF-4 compression), `SDL3`, `ImGui`, `ImPlot`, `nanobind`, `mesh_common`, `mesh_io`, `mesh_proc`, and `mesh_viewer` all cross-compile statically with `/MT`, leaving only `vulkan-1.dll` / `python3XX.dll` and built-in Windows OS DLLs as runtime imports.)

## Tests

C++ test suites (`mesh_common_test`, `mesh_io_test`, `mesh_proc_test`, `mesh_bem_test`) cover logging/parallelism, VTU/VTK/Exodus II/Gmsh/PVD/STL/OBJ round trips, the VTK test corpus in [`mesh_io/test_meshes`](mesh_io/test_meshes/README.md), topology extraction, BVH ray tests, filters, and the BEM operators and solvers against analytic references (GPU vs CPU too, when built with a GPU backend):

```sh
./nobcpp release run mesh_common_test
./nobcpp release run mesh_io_test
./nobcpp release run mesh_proc_test
./nobcpp release run mesh_bem_test     # BEM validation against analytic references (~1 min)
./nobcpp release run mesh_viewer_test  # offscreen rendering (needs a Vulkan device, no display)
PYTHONPATH=build/nob/release/python python3 -m pytest mesh_viewer/src/python/tests
```

Python tests (`mesh_io` API + cross-validation against `nschloe/meshio` and VTK when installed) run either directly or via `pytest`:

```sh
PYTHONPATH=build/nob/release/python python3 mesh_io/src/python/test_mesh_io.py
PYTHONPATH=build/nob/release/python python3 mesh_io/src/python/test_meshio_compat.py
# or, with mesh_io installed in a virtualenv:
pytest mesh_io/src/python/test_mesh_io.py mesh_io/src/python/test_meshio_compat.py
PYTHONPATH=build/nob/release/python python3 -m pytest mesh_proc/src/python mesh_bem/src/python/tests
```

Scratch test outputs are written to `tmp/` in the repository (gitignored).

## License

MIT ([LICENSE](LICENSE)). Third-party code that is built in or shipped (pugixml, base64, zlib,
HDF5, netCDF-c, SEACAS, Eigen, nanobind, SDL3, Dear ImGui, ImPlot, ImGuiFileDialog, the Ioskeley
Mono font) keeps its own license: [licenses/](licenses/README.md).
