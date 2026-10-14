# mesh_io test meshes

Real-world VTU files used by `mesh_io_test` (`test_test_meshes()`): every file must be
readable (with `skip_unsupported_cells`) and survive a write / read round-trip.
Only linear (first order) cells are rendered by the viewer; files with unsupported
cells (polygon, polyhedron) are included on purpose to test skipping.

| Folder         | Source | License |
|----------------|--------|---------|
| `vtk_cells/`   | [pyvista/vtk-data](https://github.com/pyvista/vtk-data) `Data/Cells/`: one file per linear VTK cell type (incl. pixel, voxel, strips, poly-lines, pentagonal / hexagonal prisms, polygon) | VTK data, BSD-3-Clause |
| `vtk_data/`    | [pyvista/vtk-data](https://github.com/pyvista/vtk-data) `Data/`: small meshes, the `can` crash dataset, a multi-piece polyhedron file | VTK data, BSD-3-Clause |
| `meshio/`      | [nschloe/meshio](https://github.com/nschloe/meshio) `tests/meshes/vtu/`: raw appended binary (Int32 / Int64), raw compressed | MIT |
| `vtk_testing/` | VTK testing data (collected locally in `tmp/`): UInt64 headers, zlib, NaN cell data, field data, tensors, mixed cell types | VTK data, BSD-3-Clause |

Features covered: `header_type` UInt32 and UInt64, inline base64, appended base64, appended raw,
zlib compression, ASCII, multiple pieces, FieldData, String arrays (skipped), NaN values.

Not included (on purpose):

* `non_convex_polygon.vtu` (VTK testing): hand-crafted with invalid binary size headers
  (literally `"1234"`); VTK only reads it because it derives sizes from `NumberOfPoints`.
* Higher-order meshes (quadratic / Lagrange cells): not supported yet.
  Large FE examples with quadratic tets are available in pyvista/vtk-data under `Data/fea/`.
