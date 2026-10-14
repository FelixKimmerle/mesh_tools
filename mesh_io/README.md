# mesh_io

mesh_io is planned to be a nschloe/meshio drop in replacement for 90% of use cases.
Since nschloe/meshio is not maintained any more, the plan is to replace it with a c++ version.

This repository contains the core library which implements the core Mesh data structure and the read/write operations for the various formats.
This core library should be tested in the test/ directory and should be usable trough consumer c++ code (like the mesh processing library in /mesh_proc, or the mesh viewer in /mesh_viewer).
In python the python binding is to be implemented, it should be as compatible to nschloe/meshio api as possible to allow it to be a drop in replacement.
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
