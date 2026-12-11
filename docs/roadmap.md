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
- **`mesh_viewer` Python module** (design: [python_viewer.md](python_viewer.md)): static
  images in notebooks (offscreen, with legends, any or no background) and the blocking native
  window (`set_backend("interactive")`, reduced UI with a switch to the full app) **done**
  (milestones 1-3, [TUTORIAL.ipynb](../TUTORIAL.ipynb)); next: several views (milestone 4),
  the module in the pip wheel. Glyphs (`Figure.add_glyphs`) and marked nodes / edges / faces / cells
  with a legend (`Figure.mark`, focus on them) from Python: done. Together with multiple viewports (phase 6).
- ~~**Docstrings and types for every Python function**~~: done (December 2026). NumPy-style
  docstrings with parameters, units and defaults (the solver dicts of mesh_bem, the I/O options
  of every format in `help(mesh_io)`), real types instead of `object` (`nb::sig`), arrays as
  `NDArray[numpy.int64]` (`stubgen_tidy.py`), and mypy reads the installed stubs too
  (`mesh_io-stubs`, `py.typed`); checked with pyright, mypy and ty.
- ~~**Type stubs (`.pyi`) and IDE docs**~~: done. The build writes `.pyi` stubs next to the
  extension modules (`python_stubs` target, nanobind's stubgen via `add_python_stubs()` in
  mesh_io_build.hpp; also in the wheel), mesh_proc as a stub package (its `generate`
  submodule), `py.typed` in the packages mesh_bem / mesh_viewer, and the mesh_viewer wrapper is
  annotated: editors complete with docstrings, mypy checks (e.g. `obj.num_steps` is an int).

## 5. Cohomology paths (L)

On top of 2-4, checked on the generators of phase 1 (their Betti numbers are known):

- Tree-cotree: a spanning tree of the 1-skeleton, a cotree on the dual graph;
  the remaining edges give b1 homology loops. Done for closed **surfaces**
  (`core/surface/cohomology`, from mesh_bem: generators, dual cochains, inside /
  outside classification by linking numbers, current fields); volumes are open.
- H¹ / cuts (relative cohomology H¹(M, ∂M), thick cuts): face sets as cut
  surfaces, edge cochains.
- Shown as layers; pinch edges (non-manifold meshes) reported, not hidden. Drawing them from
  Python already works with `Figure.mark` (homology loops, dual cochains and the current field
  of a torus in [TUTORIAL.ipynb](../TUTORIAL.ipynb)).

## 6. Viewer for laptops and daily use (S-M each, independent)

- **To check by hand** (December 2026 fixes, only tested by scripted screenshots):
  - Exploded view: clicking cells still picks the right cell (picking drops faces turned
    away from the camera now).
  - Space / Left / Right with two time-series files open: no focus movement in other
    panels, both objects step together; the *Sync* toggle (off: per-object players).
  - Playback: no colorless frame between steps or at the loop wrap; the Log panel shows
    only the 10 s summaries while playing; no progress bar flicker.
  - Several views: *View > New view*, closing a view, the eye columns, *Link cameras*,
    `--compare`, picking and F in the second view.
  - Python `show()` (interactive backend): the "Full app" / "Only the view" button, picking,
    playback and filters in a window on a figure; camera / selection kept after closing.
  - Color legends beside the view (new default): resizing, several colored objects, the
    *Color legends* setting, F12 screenshots include the strip.
  - `F` with a cell, a block, a whole mesh and a mixed selection over two meshes
    (Shift+click); then orbiting turns around the selection. `Shift+F` fits all.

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
  gone; the orientation gizmo and *View > Camera* remain (`F` focus selection, `Shift+F` fit all, `T` isometric,
  shown in the menu with the mouse controls).
- ~~Render on demand~~: done (December 2026). The app draws only while something changes:
  input events, camera / explode animations, playback, background work (imports, filters,
  topology, per-cell geometry), text input, pending scripted steps (screenshots, benchmark), plus
  a 1 s grace period (ImGui hover / tooltip delays); otherwise it waits for the next event
  (*Settings > Application > Render on demand*, default on). Measured: no frames at all once
  loaded and idle (before: 60 / s). To check by hand: nothing on screen goes stale (hover
  highlights, tooltips, progress, the Log panel while idle).
- ~~**Packages and releases**~~: done (December 2026, [releasing.md](releasing.md)). `mesh-tools` (all,
  with mesh_viewer and the `mesh-viewer` command) requires `mesh-io` (the mesh_io module alone, also
  useful outside the ecosystem), same version. CI on every push (build, all tests, packages from
  their sdists); a `v*` tag builds manylinux wheels, tests them, uploads to PyPI (trusted
  publishing) and creates the GitHub release with the Windows viewer zip. MIT licensed. Open: the first run of the release workflow (not tried yet: manylinux packages for the
  viewer, the Windows cross build in CI); macOS / Windows wheels; the stable ABI.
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
- ~~**Focus on the selection**~~: done. `F` (*View > Focus selection*, `--focus`,
  double-click on a block row) frames the bounding box of everything selected (meshes, cell
  blocks, cells, across meshes; `Scene::selection_bounds` with `proc::compute_bounds` for
  cells / blocks) and orbits around its center; nothing selected: fit all, as `Shift+F`
  always does. Open: faces / edges / nodes once they can be picked (*Selection* in 7), the
  Python viewer API (`focus=` in goal 3 of the next goals).
- **Time series player: flicker and animation UX.**
  - ~~*Keep last frame until the next is ready*~~: done. A step change reset the GPU scalars
    after that frame's upload, so one frame drew the mesh without its colors (every step,
    the loop wrap included); the scalars are now replaced when the step changes.
  - ~~*Arrow keys*~~: done. The viewport claims `Left` / `Right` / `Space` from ImGui's
    keyboard navigation while they step / play the time series, so they no longer also move
    the UI focus or press the focused widget.
  - ~~*Progress bar flicker (100 ms threshold)*~~: done. Jobs younger than 100 ms
    (`JobProgress::show_after_seconds`) are not shown in the Scene panel or above the FPS
    counter.
  - ~~*Log spam during animation*~~: done. During playback the per-step messages (step
    loads, filter reruns, glyph counts) go to the debug log; an info summary is printed every
    10 s and when playback stops.
  - ~~*Global timeline by default*~~: done (`Timeline` in `scene_object.hpp`). One timeline
    over the union of all objects' step times; every object shows its last step at or before
    the timeline's position, on one of three axes: real times (series of the same time range),
    the phase (harmonic animations only: different frequencies and step counts show the same point
    of the period) or the progress (series of different ranges: all start and end together). *Sync* in the time bar switches back to per-object players.
    Open: the time bar is wider than a narrow viewport (*Lock range* / *Sync* cut off).
  - ~~*Playback FPS control*~~: done. A number input without an upper limit (at most one
    step per frame is shown).
- **Exploded view GPU performance on `heart.vtu`.** Profiled (RX 9070 XT, 10.1 M triangles):
  the surface pass was bound by the triangle count, not by fill (4.3 ms at 300x270 and at
  1600x1000 px) nor by the storage buffer reads (reading one node per vertex instead of three
  changed nothing). Hardware back-face culling is not usable (the heart has inverted cells),
  so faces turned away from the camera are dropped in the vertex shader by comparing their
  winding on screen with their winding seen from the cell center (`triangle_faces_away`,
  opaque surfaces and picking): surfaces 4.3 -> 2.7-3.0 ms, the viewport 6.5 -> 3.9-5.3 ms.
  Face normals come from screen-space derivatives (`cell_surface.frag`). Still open:
  - The edge pass (1.2-2.2 ms, grows with the resolution): hidden edges of a cell could be
    dropped the same way if the edge table knew its two faces.
  - Vertex reuse: non-indexed vertex pulling shades 12 vertices per tet; an index buffer of
    one repeated batch of cells (cell = batch * K + index / corners) would shade 4.
  - Render on demand (above) matters most here: today these ms are spent every frame.
- **Scene tree (entity explorer) & filter pipeline UX.**
  - ~~Fix delete dependency reporting~~: done. Removing a filter output clears it from the
    filter, so removing the filter later no longer counts it.
  - Consolidate glyph settings instead of spreading them awkwardly across both the filter
    node and the glyph output node (ties into rethinking the glyph UI above).
  - Expose many more `mesh_proc` operations as filters in the viewer UI.
  - Rethink derived-field filters like *Gradient*: today *Gradient* creates a whole new
    mesh with the added field; consider adding derived fields directly to the mesh itself
    instead.
- **Phase coloring: the branch cut.** Phases use a cyclic color map now (Twilight, range
  [-pi, pi]), but point values are interpolated across a triangle before the color lookup, so
  a triangle spanning -3.1 ... 3.1 shows the middle of the map (a thin dark seam along the cut).
  Fix: for cyclic maps look the color up per vertex (or interpolate (cos, sin) and take atan2 in
  the fragment shader).
- **Export / save edited meshes.** Add a way to save/export modified or filter-produced
  meshes directly from the viewer (via `mesh_io`).
- ~~**Persistent state, layout & Global Settings menu.**~~ Done (December 2026): *Settings >
  Application* (render on demand, anti-aliasing, progress delay), *Save layout on exit* (no
  question on close; off: only the flag is saved) and *Reset layout*; see
  [mesh_viewer/README.md](../mesh_viewer/README.md#application-settings). The per-view display
  settings (edges, labels, style, ...) are not saved yet: they belong in workspaces (next item).
- **Workspace files.** Save and reopen a whole session in one file: the window layout, the
  loaded files (paths, relative to the workspace), their filters and glyphs (the pipeline with
  its parameters), coloring, visibility and selection, the per-view settings and cameras, and
  the time step. Plain text (TOML or JSON) so it can be versioned and edited; *File > Save /
  Open workspace*, and `mesh-viewer session.mvw` on the command line. Open questions: what
  happens when a file has changed or moved, and whether the Python API should read / write the
  same format (`Figure.save_workspace()`).
- Outer surface extraction scales with cores (~650 ms at 4 threads).
- Build: a precompiled header for std + Eigen (~3 s per file).
- Storage buffer limit for vertex pulling (128 MB on some Intel drivers).

## 7. Later

- ~~Multiple viewports~~: done ([python_viewer.md](python_viewer.md), milestone 4). Open: block
  visibility per view (today shared by all views), a shared color range across views for
  comparisons, the time bar per view in narrow views.
- Publication screenshots (resolution independent of the window, white /
  transparent background, legends as vector graphics).
- Formats: Gmsh `.msh`, Exodus II; time steps.
- Selection: node data of the selected element, rectangle selection, picking of
  edges / nodes, hover highlight.
- Pipeline: more filters (divergence, curl, normals, basis functions), multi-input
  filters, a Filters menu, scripting (glyph legends: done, December 2026).
- Field data plot: overlay UX, caching, own panel, export.
- `shrink_cells()` (the exploded view as a real mesh) when a solver needs it.
