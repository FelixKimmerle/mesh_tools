# mesh_tools

C++23 tools for unstructured volume meshes: reading and writing VTK's `.vtu` files, mesh processing (surface
extraction, triangulation, geometry), a Python module, and **mesh_viewer**, a lightweight ParaView replacement
built on Vulkan, SDL3 and Dear ImGui.

![The heart model (17 821 tetrahedra) in mesh_viewer](docs/images/heart.png)

The exploded view shrinks every cell towards its center, so the inside of a volume mesh becomes visible:

![Exploded view of the heart model](docs/images/heart_exploded.png)

## Components

| Directory | What it is |
|-----------|------------|
| [`mesh_common`](mesh_common) | Shared infrastructure: logging (channels, sinks for terminal / file / UI) and a minimal `parallel::for_chunks` (plain `std::thread`). |
| [`mesh_io`](mesh_io/README.md) | The mesh data structure and file formats. VTU: ascii, binary and appended (raw / base64), zlib compression, all numeric types, point / cell / field data, polygons and composite cells decomposed to primitives. Planned as a C++ successor of [meshio](https://github.com/nschloe/meshio), including a meshio compatible Python module (`mesh_io`, built with nanobind). |
| `mesh_proc` | Computational geometry and topology on top of mesh_io (with Eigen), parallel where it matters: outer surface / edge / node extraction, unique ids of nodes / edges / faces / elements (`MeshTopology`: original vs induced, adjacency), face triangulation, normals, cell centers and boxes, element face / edge tables numbered like the topology, subsets, transformations, a BVH and ray tests (triangles, element faces). Math only: rendering lives in the viewer. |
| [`mesh_viewer`](mesh_viewer/README.md) | Interactive viewer: dockable panels (scene, properties, settings, log), exploded view, selection of objects / blocks / cells by ray tracing or a GPU ID buffer, coloring by point and cell data with color maps and legends. |

## Using the viewer

```sh
mesh_viewer res/heart_coarse.vtu      # or File > Open (Ctrl+O)
```

| Input | Action |
|-------|--------|
| right mouse drag / middle mouse drag / wheel | rotate / pan / zoom |
| `F` / `T` | fit the view / isometric view |
| `Ctrl+Space` or *Explode* | toggle the exploded view (gap in *Settings*) |
| left click | select the object, click again for the cell under the cursor |
| `B` + click, `Shift` + click, `Ctrl` + click | select a cell block, add / remove, one level up |
| axis gizmo (top right), *View > Camera* | look along an axis; the menu also has the isometric view |
| toolbar | exploded view, id labels, coloring of the selected object |

All controls, the internals (rendering, picking, highlighting) and the source layout are described in the
[mesh_viewer README](mesh_viewer/README.md).

## Using mesh_io from Python

```python
import mesh_io

mesh = mesh_io.read("res/heart_coarse.vtu")
print([(b.element_type, b.num_cells) for b in mesh.cell_blocks])   # [('Tetrahedron', 17821)]
mesh_io.write(mesh, "out.vtu", format="appended", compress=True)
```

The module (`mesh_io.cpython-*.so`) ends up next to the executables, add that directory to `PYTHONPATH`.

## Building

Requirements for both ways: a C++23 compiler (GCC 14+, Clang 18+, MSVC 2022), `git`, `cmake`,
the Vulkan SDK (headers, loader and `glslc`) and the Python development headers for the Python module.
All other dependencies (SDL3, Dear ImGui (docking), ImGuiFileDialog, zlib, nanobind, Eigen) are downloaded and
built automatically.

### With nobcpp

[nobcpp](https://github.com/FelixKimmerle/nobcpp) is a single header build tool: the build is described in C++
in [`nobcpp.cpp`](nobcpp.cpp), which rebuilds itself whenever it changes. Dependencies are pinned to the commits
in [`nobcpp.lock`](nobcpp.lock).

```sh
c++ -std=c++20 -o nobcpp nobcpp.cpp   # once, afterwards ./nobcpp keeps itself up to date
./nobcpp                              # debug build of everything
./nobcpp run mesh_viewer              # build and start the viewer
./nobcpp release run mesh_io_test     # release build, run the mesh_io tests
./nobcpp stats                        # compile time of every file
./nobcpp help                         # all commands and options
```

Everything ends up in `build/nob/<profile>/`: the executables, the Python module and the compiled shaders.
`compile_commands.json` for clangd is written to the repository root on every build.

### With CMake

```sh
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
./build/mesh_viewer/mesh_viewer res/heart_coarse.vtu
```

On Windows the presets in [`CMakePresets.json`](CMakePresets.json) can be used (`cmake --preset windows-default`).
CMake builds the executables into `build/<component>/`, the shaders are copied next to `mesh_viewer`.

## Tests

`mesh_common_test`, `mesh_io_test` (VTU round trips of every format and data type, the VTK test corpus in
[`mesh_io/test_meshes`](mesh_io/test_meshes/README.md)) and `mesh_proc_test` exit with a non-zero code on failure:

```sh
./nobcpp run mesh_io_test
```

They write their scratch files to `tmp/` in the repository, which git ignores.
