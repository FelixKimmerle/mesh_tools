# mesh_proc vs. mesh_viewer: where the boundary is

*Status December 2026: still how the code is split. Since then mesh_proc also gained the
surface meshes, surface topology / cohomology, generators and time-harmonic functions that came
with mesh_bem; see [mesh_bem_integration.md](mesh_bem_integration.md) (steps 5 and 6) and
[mesh_proc/README.md](../mesh_proc/README.md).*

The trigger was the exploded view (see [performance.md](performance.md)): the
viewer stopped storing per-cell geometry (vertex pulling), while simulations may
need exactly that duplication. Both are valid, and they belong to different
libraries. The first round of this split is implemented (see "Status").

The project: **mesh_io** is data and file formats only (C++ and Python, a
successor of meshio). **mesh_proc** is the math, from transforms up to traces,
surface curls and cohomology paths on discrete meshes (with a later boundary to
mesh_bem / mesh_fem). A **Python viewer API** for debugging, tests and
visualisations, and **mesh_viewer**, a fast, simple ParaView replacement.

## Principles

**mesh_proc is the reference.** It covers the math and topology of meshes, and
its job is to be correct and explicit:

- double precision, mesh_io node order, every element type it claims to support;
- results are real data structures (a `Mesh64`, a list of faces, a topology)
  that can be checked, written to a file and handed to a solver;
- no knowledge of GPUs, vertex layouts, float offsets, shrink sliders or what is
  on screen;
- fast where it is free (parallel loops), but never at the cost of clarity.
  A faster variant may come later, next to the reference version, and tested
  against it.

**mesh_viewer owns rendering, performance and usability.** It may use any
representation that draws fast and fits in memory:

- floats relative to an origin, packed formats, GPU buffers, vertex pulling,
  level of detail, async uploads, caches;
- all of it built from mesh_proc's results or from the `Mesh64` itself, and
  defined by mesh_proc's element tables, so the meaning of "the faces of a
  wedge" is decided in one place.

Rule of thumb: if a solver, a converter or the Python module could use it, it
goes in mesh_proc. If it only exists so pixels appear quickly, it goes in the
viewer.

**No viewer copies of math.** When the viewer needs an algorithm in another
format (float instead of double, uint32 indices, positions relative to an
origin), the algorithm gets that variant in mesh_proc, next to its generic
version (an overload or a template), instead of a reimplementation in the viewer.
The viewer only converts data and adds what is about rendering: vertex layouts,
GPU buffers, shaders, the explode shrink, LOD. The one unavoidable exception is
GLSL: a shader that needs a rule (e.g. the quad split) re-states it, and says
which mesh_proc function it mirrors.

## Status (implemented)

- `RenderGeometry` moved into the viewer as `MeshGeometry`
  (`mesh_viewer/src/render/mesh_geometry.*`); mesh_proc has no render code left.
- mesh_proc gained, all usable without a GPU:
  - `face_loops(type)`, `edge_node_pairs(type)` (`element_boundary.hpp`): faces as
    polygon loops and edges as node pairs, numbered like `MeshTopology`
    (local face k of element e is `element_faces(e)[k]`); tested against the
    topology on hex, tet / wedge / pyramid / triangle meshes.
  - `triangulate_loop()` for float positions and `quad_split_at_02()`, the quad
    rule shared by the CPU and (mirrored) the shaders.
  - `spatial::intersect_element_faces()`: closest face of one element hit by a ray.
  - `cell_boxes(mesh, origin)`, `mean_edge_length(mesh)` (`cell_geometry.hpp`).
- The viewer's exploded view is `PerCellGeometry` (CPU: the mesh in float /
  uint32, cell centers, a BVH over cells) and `GpuCells` (vertex pulling). Picking
  and id labels go through one interface, `FaceGeometry`, implemented by both
  geometries. Checked against the old explicit per-cell geometry: same ray hits,
  distances, face node sets and topology faces on every test mesh.

## What moves

### `RenderGeometry` moves into the viewer (done)

`mesh_proc/src/core/render/render_geometry.*` is the one place where mesh_proc
knows about rendering:

- `SurfaceVertex` / `WireVertex` are vertex layouts (float, relative to
  origin, a cell center for the shrink in the shader);
- `BlockRange` exists for draw calls;
- `mean_edge_length` exists for node sprite size;
- the viewer uploads it "as is" (`mesh_viewer/src/render/mesh_geometry.hpp`
  just aliases it).

Its only users are in the viewer. It moves to `mesh_viewer/src/render/`, keeps
working unchanged at first, and can then be replaced piece by piece:

- **outer surface:** stays as built today (small; 344k triangles for the heart);
- **per-cell surface:** replaced by vertex pulling (see below).

What it is built from stays in mesh_proc: extraction, triangulation, normals,
cell centers, the BVH.

### What stays in mesh_proc, unchanged

| Area | Contents |
|---|---|
| Element tables | `element_faces` / `element_edges` (oriented, local indices), `facets` / `sub_elements` (from the construction) |
| Extraction | `extract_boundary_faces`, `extract_cell_faces`, `extract_cell_edges`, `extract_cell_nodes`, ... The explicit, duplicated per-cell data. This is the "real duplication" a simulation can use. |
| Mesh → Mesh | `extract_surface`, `extract_cell_surfaces`, `extract_cells`, `triangulate` |
| Topology | `MeshTopology`: ids, original vs induced, adjacency |
| Geometry | bounds, cell centers, polygon normals |
| Spatial | `Bvh` over boxes, `Ray`, ray–triangle test |
| Fields | ranges, values, gradient, glyph sampling |

## New in mesh_proc (small, math only) - the plan as drafted

These are what the viewer needs for vertex pulling and cell picking, phrased so
they are useful without a GPU.

1. **Triangulated element tables.** For each supported type: the triangles
   (local node indices, outward winding) and the edges, as flat `uint8_t`
   arrays. Example: tet → 4 triangles, hex → 12 triangles and 12 edges. The
   viewer copies these into its shaders or a small buffer.

   This is the single source of truth: a test checks that the triangulated
   tables match `element_faces` + `triangulate` for every type. One detail: a
   quad split along the shorter diagonal depends on the node positions, which a
   fixed table can't. Either fix the diagonal per local face, or let the shader
   pick it; this needs a decision.

2. **Shrunk cell as a geometric operation.** `shrink_cells(mesh, factor)` →
   `Mesh64` with duplicated nodes (every cell gets its own copies, scaled about
   its center). That is the exploded view as a real mesh: exportable, and a
   discontinuous (DG-style) mesh for simulations. The viewer doesn't use it for
   drawing.

3. **Ray against a cell.** `intersect_cell(mesh, cell, ray, shrink = 1)` → hit
   distance and local face. Together with `cell_boxes(mesh)` and the existing
   `Bvh`, this gives a BVH over 2.5M cells instead of 10M triangles. Useful
   beyond the viewer (point location, probing a field along a line).

4. **Cell centers as one flat array** (they are `vector<vector<Vector3d>>`
   today), plus a global cell index over all blocks (`MeshTopology` already has
   `element_id`; this would make it available without building a topology).

## In the viewer

- **Per-cell geometry by vertex pulling.** Upload node positions (float,
  origin-relative), connectivity per block (`uint32`) and cell centers; draw
  `cells × triangles_per_type × 3` vertices per block with no vertex buffer.
  About 100 MB instead of 2.5 GB for the heart, nothing to build, ready at
  import.
- **Picking:** `gl_PrimitiveID` → cell and local face on the GPU path;
  mesh_proc's cell BVH and `intersect_cell` on the ray path.
- **Coloring:** per-cell and per-node values are read through the same indices.
- Rendering-only extras stay here: edge LOD, async upload, render on demand.

## "Fast later" in mesh_proc

You noted that on the CPU, a step after the extraction might use so much
memory that the duplication itself becomes the problem. That's the case for an
implicit variant next to the explicit one:

- `extract_cell_faces(mesh)` → `vector<Face>`: the reference. Stays.
- Later, if needed: `cell_faces(mesh)` → a range or view that produces the same
  `Face` values on demand (block, cell, local face → `Face`) without storing
  them. The same idea as vertex pulling, on the CPU.
- A test checks that iterating the view gives exactly the vector.

Not needed now; the point is that the explicit API is the contract and any
faster version must match it.

## Order of work

1. ~~Move `render_geometry.*` into the viewer, no behavior change.~~
2. ~~Element face / edge tables + tests in mesh_proc~~ (as loops plus the shared
   quad rule instead of triangulated tables; see below).
3. ~~Vertex pulling for the per-cell surface, edges and nodes in the viewer;
   drop the per-cell `RenderGeometry`.~~
4. ~~Cell BVH and a cell ray test; ray picking and id labels use them.~~ (The
   ray test is per element: `intersect_element_faces()` with the node positions
   given by the caller, so the viewer passes its shrunk float positions.)
5. `shrink_cells` (independent, whenever it is useful).

## Decisions and open questions

- Quad diagonal: chosen per cell by the shorter diagonal, in the shader too
  (`quad_split_at_02`), so it matches `triangulate_face()` exactly.
- `element_topology` (hand-written loops, used by the extraction) and
  `element_boundary` (derived from the construction, used by `MeshTopology`
  and now by the viewer) both still exist. A test checks they describe the same
  faces / edges; merging them is open.
- Does the Python module expose `shrink_cells` / `intersect_element_faces`?
- GPU limit: each storage buffer must fit `maxStorageBufferRange` (128 MB on
  some Intel drivers = 32 M connectivity entries, ~8 M tets). Larger meshes get
  an error and keep the shrunk boundary preview; splitting buffers would lift it.
