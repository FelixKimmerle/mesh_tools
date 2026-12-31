# mesh_proc

The math on meshes: geometry, topology and fields on `mesh_tools::Mesh<int64_t, double>`
(`proc::Mesh64`), C++ and Python. It is the reference the viewer and the solvers build on: correct
and explicit first, double precision, results as real data structures (meshes, arrays, topology),
no knowledge of GPUs or rendering. A guided tour: [TUTORIAL.ipynb](../TUTORIAL.ipynb).

| header (`src/core/`) | contents |
|---|---|
| `surface.hpp`, `subset.hpp`, `triangulation.hpp` | outer surface / per-cell faces as meshes, cell subsets, triangulation of polygons and quads |
| `topology/extraction.hpp` | faces / edges / nodes of cells (boundary or per cell), the lists the viewer draws |
| `topology/mesh_topology.hpp` | `MeshTopology`: unique ids of nodes, edges, faces, elements; original vs induced; adjacency |
| `topology/element_boundary.hpp` | faces and edges of every element type, derived from its construction |
| `cell_geometry.hpp` | bounds, cell centers, cell boxes, polygon normals, mean edge length |
| `spatial/` | BVH over boxes, rays, ray-triangle and ray-element tests |
| `field_values.hpp`, `field_utils.hpp` | values / ranges of data arrays (components, magnitude, complex parts, phase), `real_at_phase` |
| `filters/` | gradient, curl and divergence of point fields, magnitude, point data <-> cell data, warp by a vector field, glyph sampling |
| `surface/surface_mesh.hpp` | line / triangle / quad meshes with domains (`dom_minus` / `dom_plus`): geometry, enclosed volume, flip / merge / transform / refine |
| `surface/surface_topology.hpp` | oriented facets, components, Euler characteristic, genus, incidence matrices |
| `surface/bodies.hpp` | solid bodies and their cavities of a closed surface, from the geometry alone |
| `surface/cohomology.hpp` | homology generators, linking numbers, cohomology (current) fields of closed surfaces |
| `generators/surface_generators.hpp` | icosphere, cubesphere, box, torus, uv sphere, circle, annulus, rectangle |
| `harmonic.hpp` | complex amplitudes -> time steps / series, DFT / inverse DFT, harmonics of a series |

Python: `import mesh_proc` (functions take and return `mesh_io.Mesh`); `help(mesh_proc)` lists
everything. Tests: `./nobcpp release run mesh_proc_test`,
`PYTHONPATH=build/nob/release/python python3 -m pytest mesh_proc/src/python`.
Build module: `mesh_proc_build.hpp` (`add_mesh_proc(scope, io_targets)`).
