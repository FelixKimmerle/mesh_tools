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
  - [x] appended mode
  - [ ] implement all necessary permutations
  - [ ] Decompose POLY_VERTEX, POLY_LINE, TRIANGLE_STRIP, POLYGON, PENTAGONAL_PRISM, HEXAGONAL_PRISM to primitives (only on convex polygons, check that and warn)
    - [ ] Implement it for arbitrary polygons (concave)

- [ ] exodus
- [ ] gmsh
