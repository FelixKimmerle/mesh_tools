# mesh_viewer

A lightweight ParaView replacement built on SDL3, Vulkan and Dear ImGui (docking).
Meshes are read with **mesh_io** and prepared for display with **mesh_proc**.

```
mesh_viewer [mesh files...]      # or File -> Open (Ctrl+O)
```

Controls (3D viewport):

| Input | Action |
|-------|--------|
| right mouse drag | rotate (free trackball rotation, no pole lock) |
| middle mouse drag | pan |
| wheel | zoom |
| `F` | fit view |
| `Ctrl+Space` | toggle the exploded view (animated) |
| `Ctrl+O` | open a mesh file |
| left click | select: object, click again: cell (see Selection) |
| `B` + left click | select the whole cell block |
| `Shift` + left click | add / remove (multi-selection) |
| `Ctrl` + left click | selection one level up |
| `Esc` | clear the selection (a second `Esc` quits) |
| axis triad (top right) | click an axis to look along it |
| toolbar (top left) | Fit, ±X/±Y/±Z (ParaView conventions), Iso (space diagonal), Explode, coloring of the selected object |

Panels: **Scene** (entity browser: meshes and their cell blocks, visibility per mesh / block),
**Properties** (coloring; details of the selected mesh, block or cell incl. data ranges), **Settings** (display, explode, style, camera),
**Log**. Properties and Settings start as tabs of one dock node; drag a tab to stack them.

## Source layout

| Folder      | Contents |
|-------------|----------|
| `app/`      | `Application` (owns all subsystems, main loop), logging setup, log channels |
| `platform/` | `Window` (SDL init, window, event pump), executable / resource paths |
| `vulkan/`   | `VulkanContext` (instance, device, queue, uploads), `Swapchain`, `Buffer`, `Image`, `ShaderModule`, `Pipeline` + `PipelineBuilder`, `RenderTarget` (offscreen MSAA target shown as an ImGui image) |
| `render/`   | `Camera`, Vulkan vertex layouts + push constants, `MeshGeometry` (= `proc::RenderGeometry`), `GpuMesh`, `ViewportRenderer`, `SelectionRenderer` (highlight), `ColorMap` presets + `ColorMapTexture` (GPU lookup table), `RenderSettings` |
| `scene/`    | `Scene` / `SceneObject`, `Selection` + click rules, mesh loading via mesh_io, background jobs with progress (`JobProgress`), field values / ranges, coloring (`ColorBy`, `vertex_scalars()`) |
| `picking/`  | `Picker` interface, `RayPicker` (CPU ray tracing), `GpuPicker` (ID buffer) |
| `ui/`       | `ImGuiLayer` (context + backends, fonts, DPI), theme, main menu + file dialog, dock layout, scene / properties / settings / log panels, viewport panel (overlays, axis triad), coloring controls + color legends, shared widgets |
| `shaders/`  | GLSL (`surface`, `edge`, `node`, `pick`, `highlight`, `mask`, `outline`, `fullscreen`), compiled to SPIR-V next to the executable by CMake |

Destruction order matters for Vulkan; it is encoded in the member order of `Application`
(scene → renderer → ImGui → swapchain → context → window).

## Logging

All components log through **mesh_common** (`logging::info(...)`, or a `logging::Channel` such as
`mesh_io`, `viewer`, `vulkan`). The application installs three sinks: terminal (colored), a log file
in `<executable dir>/logs/mesh_viewer_<timestamp>.log`, and the Log panel (filter by level / text,
hover a line for its source location). Libraries never decide where messages go.

## From file to pixels

1. `Scene::import_file()` starts a background job: `mesh_io::read()` → `Mesh<int64_t, double>`
   → `proc::build_render_geometry(mesh, TopologyMode::Boundary)` → `proc::build_surface_bvh()`.
   The job reports its stage and progress (`JobProgress`), shown as progress bars in the 3D view and
   the Scene panel.
2. All geometry work is in mesh_proc (no graphics API there): `extract_visible_topology()` (outer faces,
   unique edges / nodes), `triangulate_face()` (quads split along the shorter diagonal),
   `polygon_normal()` and cell centers, written into flat render arrays (`proc::RenderGeometry`).
   Faces are oriented away from their owning 3D cell, so inverted elements still shade correctly.
   The heavy steps run in parallel on all cores (see the mesh_proc notes below).
3. `Scene::update()` uploads finished jobs on the main thread (`GpuMesh`); `render/vertex_formats.hpp`
   only describes the Vulkan vertex layout of the mesh_proc vertices.
4. `ViewportRenderer::record()` draws surfaces, edges and nodes into the offscreen target,
   which the "3D Viewport" panel displays.

Positions are stored relative to the mesh's bounding-box center (model matrix places it), so
meshes far from the origin keep float precision.

## Exploded view

`Ctrl+Space` (or the toolbar / Settings) toggles it; the gap animates from 0 to the configured value.
Every vertex carries the center of the cell it belongs to, and the vertex shaders shrink each cell
towards it (`params.x` push constant). Changing the gap is therefore free (no rebuild).

Interior faces only become visible once cells are shrunk, so two geometries exist per object:

* **Boundary** (always built): outer surface only, shared edges / nodes de-duplicated. Cheap.
* **Per-cell**: every face, edge and node of every cell, duplicated per cell. Roughly
  `faces_per_cell × nodes_per_face` vertices per cell. It is prefetched in a background job (with its BVH)
  right after the import, so it is usually ready before the exploded view is first used.

While the per-cell geometry is being built, the boundary geometry is shrunk as a preview
(its faces already carry their owning cell centers).

## Selection

Two levels, object and cell. The first click selects the object, the next click on it selects the cell
under the cursor; clicking another cell of the same object selects that one, clicking another object
selects the object. Cell blocks are selected with `B`+click (the whole block under the cursor).

* `Shift`+click adds / removes items at the level of the last selected item (objects, cells, or blocks
  with `B`), e.g. several cells across blocks or objects. The last item is the *primary* one: the
  Properties panel shows its details (plus a list of all items) and the next click drills down from it.
* `Ctrl`+click goes one level up (cells / blocks -> their objects -> nothing), clicking empty space
  clears, `Esc` clears.

The rules live in one function, `apply_pick()` (`scene/selection.cpp`). In the Scene panel a click selects
an object or block, `Shift`/`Ctrl`+click adds / removes; selected objects and blocks are highlighted (a
selected cell highlights its block) and the panel scrolls to the primary item.

### Picking: two implementations of `Picker`

Both pick exactly what is drawn (exploded shrink, hidden blocks) and map the hit to
face -> (block, cell) via `MeshGeometry::face_cells`. Settings > Selection switches between them;
"Compare both methods" runs both and logs timings and whether they agree.

* **Ray tracing (`RayPicker`, CPU).** The pixel is unprojected into a world ray
  (inverse view-projection), transformed into each object's model space and traced against a BVH
  over the triangles, grouped by cell (`proc::SurfaceBvh`: one primitive per cell, a quarter of the
  primitives of a per-triangle BVH for tets). The BVH (`proc::spatial::Bvh` in mesh_proc) only knows
  boxes and asks a callback to intersect a primitive, so it can be reused for edges, points or a
  top-level BVH over objects. The exploded view is handled exactly without rebuilding: a shrunk vertex
  lies between the original vertex and the cell center, so each box also contains its cell center.
  BVHs are built in the background together with the geometry, so the first pick does not wait.
  Extension points: SAH binning in `Bvh::build`, edge / node picking with a pixel tolerance, a
  two-level BVH for many objects, hover picking.
* **ID buffer (`GpuPicker`, GPU).** Surfaces are rendered with a pick matrix that maps the clicked
  pixel onto a 1x1 `R32G32_UINT` target, writing (draw item + 1, face id); depth test keeps the
  nearest face. The pixel is copied into a host-visible buffer and read back synchronously.

### Highlight (`SelectionRenderer`)

Selected objects use the triangles of the displayed geometry. The displayed (boundary) surface only
contains the outer faces of the mesh, so selected cells and blocks get their own small highlight geometry
(`proc::extract_cells()` + `build_geometry()`, cached per object until the selection changes): all faces
of each selected cell, or the block's own outer surface (in the exploded view the per-cell geometry already
has every face of a block, so its index range is used). The highlight triangles are drawn twice:

1. **Fill**: translucent color with the surface's depth bias and `LESS_OR_EQUAL`, so only the
   visible part is tinted.
2. **Outline**: the triangles are rendered *without* depth test into an `R8` mask; a full-screen
   pass colors every pixel outside the mask within `outline_width` pixels of it. Constant screen
   width, no stencil buffer, no extruded geometry (which fails for flat cells), and the outline
   also shows selected parts hidden behind other geometry ("x-ray", in the normal and the exploded view).

## Coloring by point / cell data

Like ParaView's coloring toolbar: the combo in the viewport toolbar (and Properties > Coloring) colors the
selected object (or the only one) by "Solid Color" (Settings > Style > Surface color), "Block Colors"
(one palette color per cell block), a point data array (dot) or a cell data array (square); vectors / tensors get a component combo (Magnitude, X, Y, Z, XX, ...), complex
arrays a part combo (Abs, Real, Imag, Phase). Properties > Coloring also picks the color map, edits the
range ("Rescale" = data range) and toggles the legend (scalar bar, bottom right of the view).

How it works, and where to extend it:

1. `ColorBy` (`scene/coloring.hpp`) says what is shown. `vertex_scalars()` turns it into one float per
   surface vertex: point data through the vertex's mesh node (`MeshGeometry::surface_vertex_node`),
   cell data through the cell of the vertex's face. Values a block does not have are NaN.
   New selectors (e.g. tensor eigenvalues, a time step) only need to change this step.
2. `GpuMesh::set_scalars()` uploads them as a second vertex buffer (binding 1). `Scene::update()`
   re-creates them only when the values change (not for a new range or color map), per geometry
   (boundary and exploded).
3. `surface.frag` maps the interpolated value (smooth for point data, "interpolate scalars before
   mapping") through the range (push constants) into the color map lookup texture.
4. Color maps (`render/color_map.cpp`: Cool to Warm, Viridis, Inferno, Blue to Red Rainbow, Jet,
   Grayscale) are control points interpolated in RGB; all presets are baked into one texture
   (`ColorMapTexture`, one row per map plus a NaN texel). A new preset is one entry in the list; the
   combos, legend and texture pick it up.

Data ranges (per component and magnitude, NaN / inf counted separately) are computed once at import
(`scene/field_values.hpp`) and shown in the Properties panel for point and cell data.

Planned: 3D fields (vector glyphs, tensors), complex-valued fields (animated phase), log scale,
custom color maps.

## Transparent surfaces

Settings > Style > Opacity below 1 makes all surfaces transparent, so inner surfaces (cavities) show
through. Transparent surfaces use a second surface pipeline with alpha blending and depth test but no
depth writes, so every layer is visible; they are drawn after the opaque edges / nodes, so each surface
layer in front of an edge dims it (a useful depth cue). The layers are not sorted: with one solid color
the result does not depend on the draw order; with lighting or a color map, overlapping layers can blend
in a slightly order-dependent way (order-independent transparency, e.g. weighted blended OIT, would fix
that). Picking still hits the nearest surface.

## Performance notes

Measured on a generated mesh of 1.3 M tetrahedra (2 cores, so expect more with more cores):

| Step | before | now |
|------|-------:|----:|
| outer surface (boundary faces, edges, render arrays) | 2.1 s | 0.3 s |
| exploded geometry (5.2 M triangles) | 5.9 s | 1.7 s |
| ray tracing BVH of the exploded geometry | 2.9 s | 0.5 s |
| reading the VTU file | 0.51 s | 0.34 s |

* Boundary faces / unique edges: every face goes into the bucket of its smallest node (counting sort),
  so identical faces meet in small buckets that are compared in parallel - O(n) instead of sorting all
  faces. Results keep cell order and are identical to a serial run (tested).
* Render arrays: per-face vertex / index offsets are prefix sums, then every face is written independently.
* BVH: median splits make the tree shape depend only on primitive counts, so subtrees are built in
  parallel into one preallocated node array; one primitive per cell instead of per triangle.
* mesh_io: zlib blocks are inflated in parallel, base64 is decoded in bulk (in parallel), cell types
  are looked up once per VTK type instead of once per cell.
* Threads: `mesh_common/src/core/parallel/parallel.hpp` (`parallel::for_chunks`, `for_each_index`),
  plain `std::thread`, no dependencies; `parallel::set_thread_count(1)` makes everything serial.

The exploded geometry is memory bound (about 40 bytes per vertex, 3 vertices per triangle); the next step
would be a smaller vertex format (e.g. normals computed in the shader).

## Extending

* **New geometry type** (glyphs, grid, clipping plane, ...): vertex format in `render/vertex_formats.hpp`,
  shaders in `shaders/`, a `Pipeline` in `ViewportRenderer`'s constructor, draw calls in `record()`.
* **New file format**: implement it in mesh_io and register it in `register_mesh_formats()`
  (`scene/mesh_loader.cpp`); the open dialog lists all registered readers automatically.
* **New color map / data selector**: see "Coloring by point / cell data".

## Not supported yet

Higher-order elements (skipped while reading, with a warning), polyhedra, picking of edges / nodes,
hover highlight, glyphs for vector data. Polygons are read as triangles (mesh_io), so in the exploded
view they come apart into their triangles.

### Todo

* **Node / cell id labels** in the 3D viewport, as a lens: inside a radius around the mouse the numbers
  are big and solid, towards the border they get smaller / fade out.
* **Node data of the selection**: show the node data of the selected element, grouped by the picked
  face (the 2D convex hull element) and the volume element. Open question: how rendered triangles
  map back to the original face types (a wedge has 2 quads): keep quads as quads in the selection or
  split them into triangles?
* **Rectangle selection**: left mouse drag (currently unused) spans a 2D rectangle and selects the
  contained nodes / cells.
* **3D glyphs for vector fields** (better than ParaView's).
* **Exodus II** support (mesh_io).
* **Gmsh** (`.msh`) support (mesh_io), including its node / element data.
* **Time steps**.

### Todo: field data

Field data (VTK `FieldData`: arrays of the whole dataset, any tuple count, not tied to points / cells)
is plotted with ImPlot under *Properties > Field data* (`field_data_plot()` in `ui/properties_panel.cpp`).
First version, still to do:

* UX decision: with *Overlay same shape* on (the default) every array of the same shape is drawn, so
  switching between `ecg_init` / `ecg_final` / `ecg_gt` changes nothing visible. Options: make the
  overlay opt-in, or emphasize the selected array and fade the others.
* Meaning of the axes is unknown (e.g. 65 tuples x 31 components: time samples x leads?); *Transpose*
  is a workaround. Once time exists in the viewer, link a time axis to it.
* Arrays are converted to double every frame; cache them per object.
* Own panel / window instead of the properties panel (bigger plot), component selection by name / list
  instead of a slider, export (CSV / image).
