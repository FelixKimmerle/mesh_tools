# mesh_io

`mesh_io` is a C++23 mesh I/O library and Python module designed as a fast, drop-in replacement for [nschloe/meshio](https://github.com/nschloe/meshio) for the most common unstructured mesh workflows.

## Installation & Building

### Python (`pip` and `uv`)

mesh_tools ships with a pure-stdlib PEP 517 / PEP 660 build backend (`packaging/backend.py`) powered by `nobcpp` (requires only a C++23 compiler, Git, CMake and OpenMP — `zlib`, `HDF5`, `netCDF-c`, `SEACAS Exodus II`, Eigen and `nanobind` are fetched and linked statically). It builds the wheel `mesh-tools` (`mesh_proc`, `mesh_bem`, `mesh_viewer`, depending on `mesh-io`; see the [top-level README](../README.md#python)):

```bash
# Install with pip or uv (from the repository root)
pip install .
uv pip install .

# Editable development install (points at build/nob/release/python: rebuilds with ./nobcpp release take effect immediately)
pip install -e .
uv pip install -e .

# Build distributable sdist (.tar.gz) and wheel (.whl)
uv build
pip wheel . -w dist/
```

The generated source distribution (`mesh_tools-*.tar.gz`) includes the sources of `mesh_common`, `mesh_io`, `mesh_proc`, `mesh_bem`, and `mesh_viewer`, plus `nobcpp.hpp` and `nobcpp.lock` (no tests or sample assets).

### Standalone C++ (`nobcpp`)

`mesh_io` can be built standalone without `mesh_proc` or `mesh_viewer`, or embedded into another `nobcpp` project via `nob::Scope`:

```bash
# Standalone from inside mesh_io/
cd mesh_io
c++ -std=c++20 -o nobcpp nobcpp.cpp
./nobcpp release build mesh_io
./nobcpp release run mesh_io_test
./nobcpp release --no-exodus run mesh_io_test   # without Exodus II: no HDF5 / netCDF-c / SEACAS to build
```

`--no-exodus` (or `.with_exodus = false` when embedding) leaves out Exodus II and its three dependencies, which take most of a clean build. Everything else works unchanged; reading or writing `.exo` / `.e` / ... reports that no reader / writer is registered, and `MESH_IO_NO_EXODUS` is defined for code that links `mesh_io_core`. Outputs go to `build/nob/<profile>-no-exodus/`.

Embedding in another `nobcpp` project:

```cpp
#include "nobcpp.hpp"
#include "../mesh_tools/mesh_common/mesh_common_build.hpp"
#include "../mesh_tools/mesh_io/mesh_io_build.hpp"

auto common = mesh_tools_build::add_mesh_common(b.scope("../mesh_tools/mesh_common"));
auto io = mesh_tools_build::add_mesh_io(b.scope("../mesh_tools/mesh_io"), common,
                                        {.with_tests = false, .with_python = false, .with_exodus = true});
my_target->link(io.core);
```

## Python module (`nschloe/meshio` drop-in)

Built with [nanobind](https://github.com/wjakob/nanobind) (`mesh_io.cpython-*.so`, next to the executables). Every `std::variant` of the C++ mesh (coordinates, connectivity, data arrays of any type) is exposed as a NumPy array:

* reading gives **zero-copy views** whenever node ordering matches; an array keeps its mesh alive via nanobind ownership, so it stays valid on its own;
* assigning copies the array in and keeps its exact dtype (`int8` stays `int8`, `complex128` stays complex, ...); non-contiguous slices and Python lists are accepted directly;
* data arrays with one component are 1D `(n,)`, multi-component arrays are 2D `(n, components)`, matching `meshio`;
* `CellBlock.data`, `Mesh.cells_dict`, `Mesh.get_cells_type()`, `Mesh(points, cells)`, `CellBlock(type, data)`, and `Mesh.add_cells()` use standard **VTK / meshio cyclic node order**; `CellBlock.connectivity` exposes a zero-copy view in `mesh_io`'s internal C++ "prism order" (helper: `mesh_io.to_vtk_order("quad")`).

```python
import numpy as np
import mesh_io  # drop-in replacement for `import meshio`

mesh = mesh_io.read("res/heart_coarse.vtu")
mesh.points                     # (n, 3) float32 / float64 view
mesh.cells                      # list[CellBlock] (block.type, block.data, block.dim, len(block))
mesh.cells_dict["tetra"]        # concatenated connectivity in VTK / meshio node order
mesh.point_data["phi_final"]    # live FieldMap name -> ndarray
mesh.cell_data                  # live CellDataMap name -> list[ndarray] (meshio layout)
mesh.cell_data_dict             # dict[name, dict[cell_type, ndarray]]

# Construct and write (supports both meshio write(path, mesh) and write(mesh, path))
quad = mesh_io.Mesh(
    [[0, 0], [1, 0], [1, 1], [0, 1]],
    [("quad", [[0, 1, 2, 3]])],
    point_data={"u": [0.0, 1.0, 2.0, 3.0]},
    cell_data={"mat": [[7]]},
)
mesh_io.write("quad.vtu", quad, binary=True, compression="zlib")
```

### Time series (Exodus II & ParaView PVD)

Geometry and topology are stored **once**; each time step carries only its timestamp and varying point/cell/field data. Both one-shot (`read_time_series` / `write_time_series`) and streaming / random-access (`TimeSeriesReader` / `TimeSeriesWriter`, matching `meshio`'s context-manager API) are supported for **Exodus II** (`.exo`, `.e`, `.ex2`, ...) and **ParaView PVD** (`.pvd`):

```python
with mesh_io.TimeSeriesWriter("sim.exo", compression_level=1) as writer:
    writer.write_points_cells(points, cells)
    for t, pd, cd in steps:
        writer.write_data(t, point_data=pd, cell_data=cd)

with mesh_io.TimeSeriesReader("sim.exo") as reader:
    points, cells = reader.read_points_cells()
    for k in range(reader.num_steps):
        t, pd, cd = reader.read_data(k)
```

Tests (run directly or with `pytest`):
- C++: `./nobcpp release run mesh_io_test`
- Python API: `PYTHONPATH=build/nob/release/python python3 mesh_io/src/python/test_mesh_io.py`
- Cross-compatibility against `nschloe/meshio` and VTK: `PYTHONPATH=build/nob/release/python python3 mesh_io/src/python/test_meshio_compat.py`

## C++ Usage

Formats are **auto-registered lazily** on first `mesh_tools::io::read()`, `write()`, `open_time_series_reader()`, or `open_time_series_writer()`.

```cpp
#include <mesh_io.hpp>

using namespace mesh_tools;

// Single-mesh read / write
io::DynamicMesh dyn = io::read("res/heart_coarse.vtu");
io::write(dyn, "out.vtu", {{"format", "appended"}, {"compress", true}});

// Convert DynamicMesh to strongly typed Mesh<int64_t, double>
auto mesh = dyn.cast<int64_t, double>();

// Streaming time series (Exodus II or PVD)
auto writer = io::open_time_series_writer("sim.exo", {{"compression_level", 1}});
writer->write_mesh(dyn);
io::TimeStep s0;
s0.time = 0.0;
s0.point_data["u"] = io::Field{"u", 1, std::vector<double>(mesh.points.size() / 3, 1.0)};
writer->write_step(s0);
writer->close();

auto reader = io::open_time_series_reader("sim.exo");
io::DynamicMesh base = reader->read_mesh();
io::apply_time_step(base, reader->read_step(0));
```

Additional C++ helpers:
* `mesh_tools::to_vtk_order(ElementType)` / `from_vtk_order(ElementType)` / `needs_vtk_reorder(ElementType)` convert between `mesh_io`'s internal prism node order and VTK / cyclic order.
* `Mesh::merge_complex()` merges `<name>_real` / `<name>_imag` pairs across `point_data`, all `cell_blocks[b].cell_data`, and `field_data`.

## Formats

- [x] **VTU** (`.vtu`)
  - [x] reading and writing geometry, point, cell, and field data
  - [x] ascii, inline binary (base64), and appended (base64 / raw)
  - [x] `header_type` `UInt32` and `UInt64`, zlib compression (VTK/meshio-compatible contiguous base64 payload), LittleEndian and BigEndian
  - [x] all numeric VTU types (`Int8` ... `UInt64`, `Float32`, `Float64`) keep their exact type; `complex<double>` via `_real`/`_imag`
  - [x] `skip_unsupported_cells`, composite cell decomposition (`POLY_VERTEX`, `POLY_LINE`, `TRIANGLE_STRIP`, `PENTAGONAL_PRISM`, `HEXAGONAL_PRISM`, concave `POLYGON`)
  - [x] verified against `nschloe/meshio`, VTK `vtkXMLUnstructuredGridReader`/`Writer`, and the VTK test corpus in `test_meshes/`
- [x] **Legacy VTK** (`.vtk`)
  - [x] `UNSTRUCTURED_GRID` and `POLYDATA`, ASCII and BigEndian binary, VTK <= 4.2 and VTK 5.1 (`OFFSETS`/`CONNECTIVITY`)
  - [x] `SCALARS`, `VECTORS`, `NORMALS`, `TENSORS`, `COLOR_SCALARS`, `FIELD`, complex `_real`/`_imag`
- [x] **Exodus II** (`.e`, `.exo`, `.ex2`, `.g`, `.gen`, `.exodus`) via Sandia SEACAS Exodus II + NetCDF
  - [x] single-mesh and multi-step time-series I/O (in-memory `TimeSeries` + streaming / random-access `TimeSeriesReader` / `TimeSeriesWriter`)
  - [x] all linear element types (`SPHERE`, `BAR2`, `TRI3`, `QUAD4`, `TETRA`, `PYRAMID`, `WEDGE`, `HEX8` + aliases)
  - [x] nodal variables (`point_data`), per-block element variables with truth table (`cell_data`), global variables (`field_data`), vector grouping/splitting (`X`/`Y`/`Z`, `_0`/`_1`/...), complex `_real`/`_imag`, NetCDF-4 zlib compression
  - [x] verified against `nschloe/meshio` and VTK `vtkExodusIIReader`
- [x] **Gmsh** (`.msh`, `gmsh`, `gmsh22`, `gmsh41`)
  - [x] MSH versions **2.2** and **4.1**, ASCII and binary (with endianness check)
  - [x] `$PhysicalNames` (`field_data`), `$Entities` (`gmsh:physical` / `gmsh:geometrical`), sparse 1-based node tags, `$NodeData`, `$ElementData`, `skip_unsupported_cells`, complex `_real`/`_imag`
  - [x] verified against `nschloe/meshio`
- [x] **ParaView PVD** (`.pvd`)
  - [x] ParaView `<VTKFile type="Collection">` time-series reader & writer wrapping VTU via `TimeSeriesReader` / `TimeSeriesWriter`
- [x] **STL** (`.stl`) — ASCII and binary, exact vertex deduplication, `facet_normals`
- [x] **Wavefront OBJ** (`.obj`) — vertices, triangles, quads, ear-clipped polygons, lines, points
