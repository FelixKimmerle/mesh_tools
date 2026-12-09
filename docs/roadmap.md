# Roadmap

Next steps after the performance / vertex pulling / review work of November 2026,
collected from the READMEs and the other docs
([performance.md](performance.md), [mesh_proc_boundary.md](mesh_proc_boundary.md),
[topology_and_visualization.md](topology_and_visualization.md)). Ordered by what
unblocks what; testing the new work on a real display and the laptop comes first
and is not listed again.

Sizes: S = an afternoon, M = a few days, L = a week or more.

## 0. Commit what exists (S)

The working tree holds a lot of uncommitted work in several unrelated parts
(the earlier labels / theme / swapchain work, profiling tools, vertex pulling,
edge fading, the VTU split, docs). Commit it in reviewable pieces before
building on it, e.g.:

1. benchmark mode + GPU timers (`--benchmark`, `GpuTimer`)
2. topology / label speedups (`mesh_topology.cpp`, parallel label rays)
3. mesh_proc boundary: `RenderGeometry` -> viewer `MeshGeometry`, `face_loops()`,
   `intersect_element_faces()`, `cell_boxes()`, `mean_edge_length()`
4. exploded view by vertex pulling (`PerCellGeometry`, `GpuCells`, `cell_*` shaders)
5. edge fading, shader includes, `SampledImageSet`, review fixes
6. VTU reader / writer split, label pass split
7. build: ImPlot types, shader include dependencies
8. docs

## 1. Benchmark geometries with known topology (M)

Needed by everything in phase 2 (tests need meshes whose answer is known), and
for laptop benchmarks of a chosen size. Today there is only `generate_uv_sphere()`
(a surface), no volume meshes and no torus.

- Surface generators exist since the BEM import (`core/generators/surface_generators`:
  icosphere, cubesphere, box, torus, circle, annulus, rectangle; closed, oriented,
  with domain labels). Still missing:
- Generators in mesh_proc (`core/generators/`), all **volume** meshes (tets, or
  hexes split into tets consistently), with a resolution parameter:

  | shape | b0 | b1 | b2 | why |
  |---|---|---|---|---|
  | ball | 1 | 0 | 0 | the trivial case |
  | spherical shell (ball with a cavity) | 1 | 0 | 1 | a cavity: H2 |
  | solid torus | 1 | 1 | 0 | one loop: the first H1 / cut |
  | solid double torus (genus 2) | 1 | 2 | 0 | two independent loops |
  | two linked solid tori | 2 | 2 | 0 | loops that link: cuts must handle it |
  | box with a hole through it | 1 | 1 | 0 | the same as a torus, but with flat faces |

  Built from structured grids mapped onto the shape (periodic in the angles for the
  tori), so they are manifolds by construction, and come out in mesh_io node order.
- Their surfaces via the existing `extract_surface()`.
- A small CLI (`mesh_tools_generate <shape> <resolution> out.vtu`) and a few
  checked-in coarse versions in `res/`, so the viewer and Python can open them.
- Tests: counts, Euler characteristic (`χ = b0 − b1 + b2`), `χ(∂M) = 2χ(M)`, every
  boundary edge on exactly 2 boundary faces.

## 2. Topology foundation in mesh_proc (M)

The groundwork for cohomology, see [topology_and_visualization.md](topology_and_visualization.md):

- Upward adjacency (node -> edges, edge -> faces, node / edge -> elements) as CSR
  transposes; boundary / interior flags per dimension.
- Oriented incidences with signs and the sparse matrices `D0, D1, D2`;
  tests `D1·D0 = 0`, `D2·D1 = 0` on all generators and both hearts. For surface
  meshes `D0` (edge-node) and `D1` (cell-edge) exist (`core/surface/surface_topology`,
  with components, genus, boundary / non-manifold edges); `D2` for volumes is open.
- Counts and checks: χ, components, Betti numbers by rank over Z/2, a manifold
  check listing non-manifold edges / nodes (the heart's 92 pinch edges).
- Merge or cross-check the two element face tables (`element_topology` vs
  `element_boundary`), open in [mesh_proc_boundary.md](mesh_proc_boundary.md).

## 3. Entity sets and layers (M)

The way to *see* topology, and the first teaching feature:

- `proc::EntitySet` (one dimension, ids, optional values / signs, name).
- Producers: boundary / interior nodes, edges, faces; non-manifold edges; star /
  closure / link of a picked entity; later chains and cuts.
- Viewer: entity sets as layers in the Scene panel (show / hide, color, by value
  or sign), drawn on the surface and in the exploded view (vertex pulling makes
  per-cell sets cheap: an index buffer of cells / faces).
- A file format for sets (JSON next to the mesh, or a VTU field per dimension) so
  Python can write them and the app can open them.

## 4. Python (M)

- Bind mesh_proc (nanobind, like mesh_io): topology, entity sets, incidence
  matrices as scipy-compatible arrays, the generators.
- mesh_io's remaining meshio gaps: VTK node order in the Python API (quads,
  pyramids, wedges, hexes), `cells_dict` / meshio's `cell_data` layout.
- `mesh_view.show(mesh, layers=[...])`, first version: write the files, launch
  mesh_viewer (no shared process).
- **Type stubs (`.pyi`) and IDE docs:** auto-generate `.pyi` stubs (e.g. via nanobind's
  `stubgen`) or equivalent metadata for `mesh_io`, `mesh_proc`, and `mesh_bem` (plus
  `py.typed`) so editors/IDEs get syntax completion, type checking, and inline function
  documentation.

## 5. Cohomology paths (L)

On top of 2-4, checked on the generators of phase 1 (their Betti numbers are known):

- Tree-cotree: a spanning tree of the 1-skeleton, a cotree on the dual graph;
  the remaining edges give b1 homology loops. Done for closed **surfaces**
  (`core/surface/cohomology`, from mesh_bem: generators, dual cochains, inside /
  outside classification by linking numbers, current fields); volumes are open.
- H¹ / cuts (relative cohomology H¹(M, ∂M), thick cuts): face sets as cut
  surfaces, edge cochains.
- Shown as layers; pinch edges (non-manifold meshes) reported, not hidden.

## 6. Viewer for laptops and daily use (S-M each, independent)

- **Rethink the glyph UI.** Today arrows need: right-click the mesh in the Scene
  panel, *Add filter > Glyphs*, select the new filter row, pick the field in the
  Properties panel. That is the pipeline's mechanics showing, not a natural way to
  ask "show this vector field as arrows". Ideas: offer *Arrows* right where a
  vector field is chosen (the coloring combo in the toolbar / Properties > Coloring,
  next to Magnitude / X / Y / Z), or a per-object *Show vectors* control; create
  the Glyphs filter behind the scenes and keep the filter graph for editing it.
  Also: discoverability of filters in general (a *Filters* menu), and what the
  filter's input / output rows mean to a new user.
  Glyphs work, but they are easy to miss: on can.vtu the arrows sit inside the
  mesh and only show once the mesh itself is hidden. Showing vectors should take
  care of that (e.g. make the mesh transparent or hide it when arrows are turned
  on, or say so). A good test mesh with a clear vector field is still missing
  (the benchmark meshes of phase 1 could carry one, e.g. a rotation field on the
  torus).
- ~~One place for the camera controls~~: done. The toolbar and Settings copies are
  gone; the orientation gizmo and *View > Camera* remain (`F` fit, `T` isometric,
  shown in the menu with the mouse controls).
- Render on demand: wait for events when nothing changes (battery, heat).
- MSAA setting (1 / 2 / 4x), chosen after the laptop benchmark.
- **Id labels: performance and settings.** Not good enough yet in daily use.
  - Cost: 4.8-5.9 ms per recompute on heart.vtu (32 threads; expect several times
    that on a laptop), paid on every mouse or camera move. The ray grid is parallel
    now; what remains is the single-threaded candidate stage (`unordered_map` per
    entity, `clip_polygon` allocations per face, ~4.5 ms). Options: a flat hash map
    or sort-and-merge, no allocations per face, candidates in parallel per source /
    chunk of faces, a smaller ray grid while the camera moves (full quality once it
    stops), reusing the faces of the last frame when only the mouse moved.
  - Settings need tweaking: the defaults (lens radius 220 px, font 13 px, minimum
    8 px, magnification 1.8, border scale 0.6, max 800 labels) were set by eye on
    one mesh. Check them on the coarse heart, the full heart, the benchmark meshes
    and a laptop screen; fewer, better-chosen settings in the panel (some are
    probably not needed), sensible behavior when zoomed far out (no work at all
    when nothing can be readable).
  - Known: with *labels everywhere*, label screenshots of the same command line
    come out in one of two variants that differ by one label (probably a label
    exactly at a size / overlap threshold, the final camera differing by a hair).
    The empty views (~1 in 20 batch screenshots, the mesh still coming into view)
    are fixed: `--screenshot` now waits for 150 ms of settled frames and for the
    face id table.
- **Focus on the selection (keyboard shortcut, e.g. `F`).** Moves the camera to the
  selected element (cell, face, edge or node), frames it, and makes it the rotation origin
  (`Camera::target`), so orbiting turns around it. Today only whole objects can be framed
  (Scene panel, `Application::focus_object` -> `Camera::frame`); the selection's center /
  radius come from the picking. With several elements selected: their bounding sphere.
  Later also reachable from the Python viewer API (`focus=` in goal 3 of the next goals).
- **Time series player: flicker and animation UX.**
  - *Keep last frame until the next is ready:* today the view wipes clean before loading the
    next timestep (and also flickers when wrapping from the last to the first frame), which
    is unpleasant even when steps are cached. Keep displaying the previous timestep's data
    until the new step's data is ready and uploaded, and make the loop wrap as smooth as any
    other step.
  - *Arrow keys:* `Left` / `Right` currently step time **and** move the selected UI element
    at the same time; arrow keys should only step time when time-stepping, without also
    changing UI selection/focus.
  - *Progress bar flicker (100 ms threshold):* the progress bar appears and disappears every
    frame during fast loads / playback. Only display progress indicators if a task takes
    longer than 100 ms — both in the Scene panel (entity explorer) and in the status area
    above the FPS counter.
  - *Log spam during animation:* playback spams the log with per-step load messages. Log
    only the first load (suppress cached loads) or print a periodic summary (e.g. every
    10 s).
  - *Global timeline by default:* currently every object has its own timeline. Per-object
    timelines can still be useful as an option, but the default should be one shared global
    timeline. Needs design thought for complex -> time-domain playback (*Animate one
    period*), where the time discretization (steps per period) is currently chosen per
    object — e.g. synchronizing by physical time / phase or sharing a common discretization
    across objects.
  - *Playback FPS control:* remove the arbitrary upper FPS limit on timeline playback and
    make it a number input so any FPS value can be typed directly.
- **Exploded view GPU performance on `heart.vtu`.** Exploded mode currently tanks the GPU
  on `heart.vtu`; profile and investigate the bottleneck (e.g. vertex pulling / cell draw
  cost, overdraw, edge pass, or picking pass) and fix / optimize it.
- **Scene tree (entity explorer) & filter pipeline UX.**
  - Fix delete dependency reporting: deleting an item still reports deleting a dependency
    even when that dependency was already deleted first.
  - Consolidate glyph settings instead of spreading them awkwardly across both the filter
    node and the glyph output node (ties into rethinking the glyph UI above).
  - Expose many more `mesh_proc` operations as filters in the viewer UI.
  - Rethink derived-field filters like *Gradient*: today *Gradient* creates a whole new
    mesh with the added field; consider adding derived fields directly to the mesh itself
    instead.
- **Export / save edited meshes.** Add a way to save/export modified or filter-produced
  meshes directly from the viewer (via `mesh_io`).
- **Persistent state, layout & Global Settings menu.**
  - Persist application configuration/state across sessions so users do not lose their
    settings on close; do not nag/prompt on close — let the user decide once.
  - Re-enable `imgui.ini` so user layout choices survive restarts, paired with a clear
    *Reset* button.
  - Introduce a dedicated *Global Settings* tab/entry in the menu for persistent
    application-wide options.
- Outer surface extraction scales with cores (~650 ms at 4 threads).
- Build: a precompiled header for std + Eigen (~3 s per file).
- Storage buffer limit for vertex pulling (128 MB on some Intel drivers).

## 7. Later

- Split the viewer into a library and the app; a real `mesh_view` Python module
  with an embedded window and offscreen screenshots.
- Publication screenshots (resolution independent of the window, white /
  transparent background, legends as vector graphics).
- Formats: Gmsh `.msh`, Exodus II; time steps.
- Selection: node data of the selected element, rectangle selection, picking of
  edges / nodes, hover highlight.
- Pipeline: more filters (divergence, curl, normals, basis functions), multi-input
  filters, a Filters menu, glyph legends, scripting.
- Field data plot: overlay UX, caching, own panel, export.
- `shrink_cells()` (the exploded view as a real mesh) when a solver needs it.
