# mesh_tools

> [!IMPORTANT]
> **Pre-alpha software (`v0.0.0.x`; first alpha will be `v0.0.1`):** APIs, file layouts, CLI flags, and UI are actively evolving and subject to change.
> This project uses an experimental single-header C++ build system, [nobcpp](https://github.com/FelixKimmerle/nobcpp).
>
> **Development note:** This project started as an experiment in how far a single developer with limited spare time can push a full C++23 numerical simulation, mesh-processing, and Vulkan visualization stack by using LLMs heavily during implementation. The system architecture, numerical formulations, data layouts, and test criteria are human-directed, and the solvers are validated against analytical references, while LLMs acted as a force multiplier to generate boilerplate, bindings, and scaffolding. As `v0.0.0.x` pre-alpha software, some rough edges remain.

C++23 tools for unstructured meshes: **`mesh_io`** (fast C++ library and `pip`/`uv`-installable Python drop-in replacement for [nschloe/meshio](https://github.com/nschloe/meshio) supporting VTU, Legacy VTK, Exodus II, Gmsh, ParaView PVD, STL, and OBJ, including streaming time series), **`mesh_proc`** (parallel geometry, topology, spatial queries, and filters), **`mesh_bem`** (boundary element solvers: eddy currents in 2D / 3D, transmission problems, H-matrices, optional HIP / CUDA offload), and **`mesh_viewer`** (a lightweight ParaView replacement built on Vulkan, SDL3, and Dear ImGui).

The stack is designed for usability from both **C++ and Python**: all core data structures, algorithms, solvers, and rendering are in c++, and the Python modules are shallow `nanobind` bindings that map directly to the C++ API.

**New here? Start with the [tutorial notebook](TUTORIAL.ipynb)**: building, Python and C++ usage of every module, from reading a file to a full simulation with rendered figures.

### Platform support & testing

- **Architecture & graphics**: `x86_64` (`x64`) only; `mesh_viewer` requires a **Vulkan 1.1** renderer (dedicated/integrated GPU, or CPU software rendering via Mesa `lavapipe`).
- **Python**: Python **3.12 and newer** (built against the Python stable ABI, so one wheel covers 3.12+).
- **macOS**: Building and running on macOS could theoretically work, but i have never tried it and have no hardware to try it. Feel free to try it and report back how it went.
- **Development machine**: x86_64 with an AMD dedicated GPU (Radeon RX 9070 XT) running **EndeavourOS** (`BUILD_ID=2026.08.15`, rolling Arch-based).
- **Tested in CI / releases**:
  - **Linux**: Ubuntu 24.04 (native CI), `manylinux_2_28` x86_64 wheels and standalone viewer, smoke-tested in containers on **Ubuntu 20.04**, **Ubuntu 24.04**, **Debian 12**, **Rocky Linux 8**, **Fedora (latest)**, and **Arch Linux (latest)**.
  - **Windows**: `windows-latest` (x64, `clang-cl`, Vulkan tested on Mesa `lavapipe`).

![Time-series scalar field, vector glyphs, and timeline playback in mesh_viewer](docs/images/field_and_glyphs.png)

The exploded view shrinks every cell towards its center so the interior of a volume mesh becomes visible and pickable; side-by-side viewports let you compare the exploded interior with the unexploded X-ray outline:

![Exploded view and unexploded X-ray outline of an interior hexahedron in mesh_viewer](docs/images/exploded_view.png)

Selection and hover ID labels distinguish surface faces from whole 3D elements, with leader-line callouts and an inspector card:

![Selection and hover ID labels on a tetrahedron in mesh_viewer](docs/images/id_labels.png)

## Components

| Directory | What it is |
|-----------|------------|
| [`mesh_common`](mesh_common) | Shared logging (terminal / file / UI sinks) and parallel execution helpers (`std::jthread` pools). |
| [`mesh_io`](mesh_io/README.md) | Core mesh data structures and file I/O (**VTU**, **Legacy VTK**, **Exodus II**, **Gmsh** v2.2/v4.1, **ParaView PVD**, **STL**, **OBJ**), including streaming time series. |
| [`mesh_proc`](mesh_proc/README.md) | Parallel computational geometry, topology, BVH ray queries, filters (gradient, curl, divergence, glyphs, warp, threshold), surface generators, incidence matrices, surface cohomology, and time-harmonic helpers. |
| [`mesh_bem`](mesh_bem/README.md) | Boundary element solvers (Galerkin P0 / P1 / RWG, Laplace / Helmholtz / Maxwell, Sauter–Schwab quadrature, H-matrices with ACA + GMRES, 2D eddy currents and scalar transmission, 3D eddy currents as explicit drivers in two formulations (H-ψ and the E-based BEM–BEM coupling E-φ, cross-checked against each other), optional HIP / CUDA offload). Validated against analytic references; manual in [`mesh_bem/doc/manual`](mesh_bem/doc/manual/manual.pdf). |
| [`mesh_viewer`](mesh_viewer/README.md) | Lightweight Vulkan / SDL3 / Dear ImGui viewer: multi-viewport docking, streaming time-series and harmonic playback, live filter pipeline, exploded view, ray-traced / GPU picking, ID labels, field-data plots, and three ways to see a mesh in 3D: parallax view (webcam), stereo for colored glasses, and VR ([guide](docs/immersive.md)). |

## Python

`mesh-tools` bundles all four modules (`mesh_io`, `mesh_proc`, `mesh_bem`, `mesh_viewer`) and depends on **NumPy** and **SciPy** (`mesh-io` is also available standalone, depending only on NumPy):

They are not on PyPI yet. Download the wheels for your system (Linux or Windows, x64) from the newest [release](https://github.com/FelixKimmerle/mesh_tools/releases), into an empty folder:

```sh
pip install ./mesh_io-*.whl ./mesh_tools-*.whl   # full suite + `mesh-viewer` command (also: `python -m mesh_viewer`)
pip install ./mesh_io-*.whl                      # lightweight I/O module only
```

From this repository (or after `./nobcpp release`, set `PYTHONPATH=build/nob/release/python`):

```sh
pip install -e .                             # editable install pointing at build/nob/release/python
pip install . --config-settings=gpu=off      # mesh_bem without HIP/CUDA offload (auto by default)
pip install . --config-settings=viewer=off   # without mesh_viewer (auto if Vulkan is found)
```

- **Zero-copy & ownership**: `mesh_io.Mesh` owns the underlying C++ `DynamicMesh` buffers. Reading `mesh.points`, `mesh.cells[i].data`, `mesh.point_data`, or `mesh.cell_data` returns **zero-copy NumPy views** whose `nanobind` owner reference keeps the `Mesh` alive as long as any view is referenced (cell types whose internal node order differs from VTK, such as prism-order quads/hexes, are reordered on access). `mesh_io`, `mesh_proc`, and `mesh_viewer` share this same `mesh_io.Mesh` object across module boundaries without re-packing.
- **`mesh_bem` ownership**: `mesh_bem` converts an input `mesh_io.Mesh` (or NumPy arrays) into its own compact surface representation tailored for quadrature and H-matrices, and returns results as `mesh_io.Mesh` (`to_mesh()`, `evaluate_on()`), owned NumPy arrays, or SciPy sparse matrices / `LinearOperator`s (`mass_matrix`, `divergence_matrix`, `HMatrix.as_linear_operator()`, etc.).
- **Offscreen & interactive viewer**: `mesh_viewer.Figure` renders offscreen via Vulkan (no display needed, works in Jupyter notebooks and scripts) and can also launch the interactive window via `fig.show()` ([tutorial notebook](TUTORIAL.ipynb)).
- **Typing & docs**: Every module ships docstrings (`help(...)`) and `.pyi` type stubs for IDE completion and static type checkers (`mypy`, `pyright`, `ty`).

```python
import numpy as np
import mesh_io, mesh_proc, mesh_bem

# Drop-in meshio-compatible read / write and streaming time series (Exodus II, PVD)
mesh = mesh_io.read("res/heart_coarse.vtu")
mesh_io.write("out.vtu", mesh, binary=True, compression="zlib")

# Same mesh_io.Mesh flows directly into mesh_proc, mesh_bem, and mesh_viewer
ring = mesh_io.read("ring.vtu")
print(mesh_proc.bounds(ring), mesh_proc.surface_topology(ring).components())
from mesh_bem.drivers import eddy3d_hpsi      # the formulation written out step by step (also eddy3d_ephi)
scene = mesh_bem.EddyScene(50, [dict(domain=1, sigma=5.8e7)], coils=[(0, 0, -0.01, 0, 0, 1, 0.08, 100.0)])
sol = eddy3d_hpsi.run(ring, scene)
mesh_io.write("ring_result.vtu", sol.to_mesh())
```

See [`mesh_io/README.md`](mesh_io/README.md) for the full I/O API and [`mesh_bem/examples/python/pipeline.py`](mesh_bem/examples/python/pipeline.py) for an end-to-end simulation script.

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

The newest [release](https://github.com/FelixKimmerle/mesh_tools/releases) has the viewer ready to start, without Python: `mesh_viewer-linux-x86_64.tar.gz` and `mesh_viewer-windows-x64.zip`.

```sh
mesh_viewer res/heart_coarse.vtu               # or File > Open (Ctrl+O)
mesh_viewer res/heart_wave.exo --color wave    # opens an 8-step Exodus II time series
```

| Input | Action |
|-------|--------|
| left mouse drag / middle mouse drag / wheel | rotate / pan / zoom |
| `Shift` + wheel | in the parallax view and in stereo: move the scene out of the display or into it |
| `F` / `Ctrl+F` / `Shift+F` / `T` | focus the selection (orbit around it; nothing selected: fit all) / center on it without zooming / fit all / isometric view |
| `Ctrl+Space` | quick launcher: search and create generators or apply filters |
| `Shift+Space` or *Explode* | toggle the exploded view (gap in *Settings*) |
| right click | select the object, click again for the cell under the cursor |
| `B` + right click, `Shift` + right click, `Ctrl` + right click | select a cell block, add / remove, one level up |
| `Ctrl+A` / `Delete` | select all on the current level / remove the selected meshes |
| `N` / `E` / `G` / `C` | toggle node / edge / face / cell ID labels |
| `Space` / `Left` / `Right` (`[` / `]`) | play/pause / step through a loaded time series |
| `P` | parallax view: the camera follows your eyes, look around the objects by moving your head ([guide](docs/immersive.md#parallax-view)) |
| `S` | stereo: the scene in depth for everybody with red / cyan or green / magenta glasses ([guide](docs/immersive.md#stereo)) |
| `V` | VR: the scene stands in your room, walk around it and move it with your hands ([guide](docs/immersive.md#vr)) |
| `F11` / `F12` | fullscreen / save a cropped PNG screenshot of the 3D view |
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

The Python modules are built for the `python3` on `PATH` (Windows: `python`); `--python=.venv/bin/python` takes another one, `--no-python-module` leaves them out. Building needs no Python packages. *Using* the modules needs NumPy (and SciPy for parts of `mesh_bem`) in the Python that imports them, best in a virtual environment rather than installed for the whole system:

```sh
python3 -m venv .venv && .venv/bin/pip install numpy scipy pytest
PYTHONPATH=build/nob/release/python .venv/bin/python -c "import mesh_viewer"
```

All other dependencies (zlib, HDF5, netCDF-c, Sandia SEACAS Exodus II, nanobind, Eigen, SDL3, OpenXR, Dear ImGui docking, ImGuiFileDialog, ImPlot) are fetched and built statically from source from the pinned commits in [`nobcpp.lock`](nobcpp.lock).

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
./nobcpp list                          # targets and profiles, and what is built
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

`--no-exodus` (here or in the full build) skips Exodus II and with it HDF5, netCDF-c and SEACAS, the slowest part of a clean build. `--no-vr` leaves out VR in `mesh_viewer` and with it OpenXR (a few seconds and 0.7 MB).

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

(`zlib`, `HDF5`, `netCDF-c`, `SEACAS` (full Exodus II + NetCDF-4 compression), `SDL3`, `OpenXR`, `ImGui`, `ImPlot`, `nanobind`, `mesh_common`, `mesh_io`, `mesh_proc`, and `mesh_viewer` all cross-compile statically with `/MT`, leaving only `vulkan-1.dll` / `python3XX.dll` and built-in Windows OS DLLs as runtime imports.)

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
HDF5, netCDF-c, SEACAS, Eigen, nanobind, SDL3, OpenXR, Dear ImGui, ImPlot, ImGuiFileDialog, the
Ioskeley Mono font) keeps its own license: [licenses/](licenses/README.md).
