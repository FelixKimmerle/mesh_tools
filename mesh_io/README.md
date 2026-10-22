# mesh_io

mesh_io is planned to be a nschloe/meshio drop in replacement for 90% of use cases.
Since nschloe/meshio is not maintained any more, the plan is to replace it with a c++ version.

This repository contains the core library which implements the core Mesh data structure and the read/write operations for the various formats.
This core library should be tested in the test/ directory and should be usable trough consumer c++ code (like the mesh processing library in /mesh_proc, or the mesh viewer in /mesh_viewer).
In python the python binding is to be implemented, it should be as compatible to nschloe/meshio api as possible to allow it to be a drop in replacement.

## Python module

Built with nanobind (`mesh_io.cpython-*.so`, next to the executables). Every `std::variant` of the C++ mesh
(coordinates, connectivity, data arrays of any type) is a NumPy array:

* reading gives **views without copying**; an array keeps its mesh alive, so it stays valid on its own;
* assigning copies the array in and keeps its dtype (`int8` stays `int8`, `complex128` stays complex, ...);
* data arrays with one component are 1D `(n,)`, others `(n, components)`, like meshio.

```python
import numpy as np, mesh_io

mesh = mesh_io.read("res/heart_coarse.vtu")
mesh.points                       # (n, 3) float32 / float64 view
mesh.point_data["phi_final"]      # live mapping name -> array (also cell_data per block, field_data)
block = mesh.cell_blocks[0]       # name, element_type, meshio_type, num_cells, nodes_per_cell
block.connectivity                # (num_cells, nodes_per_cell) view
block.cell_data["material"] = np.zeros(block.num_cells, dtype=np.int32)

tet = mesh_io.Mesh(np.eye(4, 3), [("tetra", np.array([[0, 1, 2, 3]]))])
tet.point_data["x"] = tet.points[:, 0].copy()
tet.write("tet.vtu", format="appended", compress=True)
```

Not yet meshio compatible: connectivity uses mesh_io's internal node order ("prism order", e.g. a quad's loop is
0-1-3-2), which differs from VTK / meshio for quads, pyramids, wedges and hexahedra, and there is no
`cells_dict` / `cell_data` in meshio's layout yet. Tests: `mesh_io/src/python/test_mesh_io.py`.
For the binding we use nanobind!

## Formats
Goal is to implement as many usefull formats as possible.
For the beginning we focus on

- [ ] vtu
  - [x] reading geometry data
  - [x] reading cell- and point data
  - [x] ascii mode
  - [x] appended mode (base64 and raw)
  - [x] header_type UInt32 and UInt64, zlib compression, LittleEndian and BigEndian
  - [x] all numeric VTU types (Int8 ... UInt64, Float32, Float64) keep their exact type
  - [x] FieldData (numeric arrays; String arrays are skipped with a warning)
  - [x] ASCII nan / inf
  - [x] `skip_unsupported_cells` option (higher-order, polyhedra, ...) with a warning per type
  - [x] test corpus in `test_meshes/` (see its README)
  - [ ] implement all necessary permutations
  - [x] Decompose POLY_VERTEX, POLY_LINE, TRIANGLE_STRIP, PENTAGONAL_PRISM, HEXAGONAL_PRISM to primitives
        (children inherit the parent's cell data)
  - [x] POLYGON (convex or concave) triangulated by ear clipping in the polygon's plane (`polygon.hpp`)
  - [x] EMPTY_CELL is dropped (info message)
  - [x] point / cell data checked against the `RangeMin` / `RangeMax` VTK wrote into the test meshes

- [ ] exodus
- [ ] gmsh
