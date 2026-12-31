# TODO

Open tasks for `mesh_tools`, organized by component.

---

## `mesh_io`: File I/O & Test Suite

- [ ] **Rework the test mesh corpus and test suite**
  - Replace the current ad-hoc test meshes (partially borrowed from VTK/ParaView and `nschloe/meshio`) with dedicated, deterministic generator functions targeting meaningful and tricky cases:
    - All supported linear element types (`point`, `line`, `triangle`, `quad`, `tetra`, `pyramid`, `wedge`, `hexahedron`) and mixed multi-block meshes
    - Scalar, vector, tensor, and complex point/cell/field data across all numeric types (`i8`-`u64`, `f32`, `f64`), including `NaN`/`Inf` and blocks with missing fields
    - Sparse / non-contiguous node and element IDs, 64-bit indices, empty blocks, and degenerate cells
    - Multi-step time series (Exodus II and PVD) with both constant and time-varying arrays
  - Run the generated meshes through the existing cross-validation against `nschloe/meshio` and VTK (`test_meshio_compat.py`) as well, to verify format compatibility and node ordering.
- [ ] **Higher-order elements**
  - Support reading/writing higher-order cells (currently skipped with a warning).
- [ ] **Codebase maintenance (low priority)**
  - Split remaining long functions (`NB_MODULE` in `module.cpp`, `write_gmsh_impl`) when next touched.

---

## `mesh_proc`: Geometry, Topology & Generators

- [ ] **Volume mesh generators with known topology**
  - Add tetrahedral/hexahedral volume generators in `core/generators/` with a resolution parameter:
    - Ball ($b_0=1, b_1=0, b_2=0$)
    - Spherical shell with cavity ($b_0=1, b_1=0, b_2=1$)
    - Solid torus ($b_0=1, b_1=1, b_2=0$)
    - Solid double torus ($b_0=1, b_1=2, b_2=0$)
    - Two linked solid tori ($b_0=2, b_1=2, b_2=0$)
    - Box with a through-hole ($b_0=1, b_1=1, b_2=0$)
  - Add a small generator CLI (`mesh_tools_generate <shape> <resolution> out.vtu`), check in coarse samples under `res/`, and verify Euler characteristic ($\chi = b_0 - b_1 + b_2$, $\chi(\partial M) = 2\chi(M)$) and manifoldness in tests.
  - Attach analytic vector fields (e.g. rotation field on a torus) for glyph and filter testing.
- [ ] **Volume topology & cohomology**
  - Upward adjacency as CSR transposes, plus boundary/interior flags per dimension. `MeshTopology` has element → faces / edges, face → edges and face → volumes so far; missing: node → edges, edge → faces, node/edge → elements.
  - Oriented volume incidences (`D2` with $D_2 D_1 = 0$), Betti numbers via rank over $\mathbb{Z}/2$, and non-manifold pinch-edge diagnostics.
  - Volume cohomology / relative cohomology $H^1(M, \partial M)$ and thick cut surfaces.
- [ ] **Entity sets (`proc::EntitySet`)**
  - Represent typed entity collections (dimension, IDs, optional values/signs, name; the viewer's `MarkSet` is a first version without values) with producers for boundary/interior, non-manifold entities, star/closure/link, and homology/cohomology chains and cuts.
  - Define a lightweight serialization format (JSON sidecar or VTU field) for Python ↔ viewer interchange.
- [ ] **Python bindings**
  - Expose entity sets, volume topology/incidences (SciPy-compatible sparse matrices), and volume generators.
- [ ] **Materialized exploded mesh**
  - Add `shrink_cells()` returning a real `Mesh64` when needed by solvers or export.

---

## `mesh_viewer`: UI, Rendering & UX

- [ ] **Scale individual meshes, in the normal view and in VR**
  - Each object gets a size of its own (and with it a place and a rotation), e.g. to compare two meshes in different units. Today only the whole scene can be scaled in VR, a mesh that is taken out keeps its size (`SceneHands::parts()` has no scale) and is back in its place afterwards, and the normal view cannot move or scale a mesh at all.
  - Normal view: numbers in *Properties* and handles in the 3D view. VR: both grips on the mesh that is taken out. One transform for both, stored with the object, not per view; the data stays as it is, with a way back to the original.
  - What has to follow: picking, ID labels, glyphs and their size, marks, bounds and *fit all*, ranges and coordinates in *Properties* (they stay those of the data), workspace files, filters with several inputs.
  - **To think about first: what is an object in one file?** Cell blocks, connected parts (`mesh_proc` finds them only for surfaces so far), or cells with the same value of a cell array (`region`, `gmsh:physical`, `dom_minus`)? Parts that share nodes would tear apart. Perhaps a filter *Split into objects* with these choices, so that each part becomes an object of its own.
- [ ] **Focus mode (`Ctrl+H`) keeps the layout**
  - Back in the full app, the panels should be exactly as before: positions, sizes, tabs, which tab is in front. Now `draw_dockspace()` builds the default layout again on every change. Idea: keep the dock layout when entering (`SaveIniSettingsToMemory()`, as for *Save layout on exit*) and load it when leaving.
  - Check the same when the viewer is closed in focus mode with *Save layout on exit* on: the layout of the full app has to be saved, not that of the focus mode.
- [ ] **Filter & glyph pipeline architecture and embedded command interface**
  - Design the overall pipeline architecture and dataflow holistically before adding more isolated features:
    - Decide how derived-field filters attach arrays (in-place/view vs. mesh duplication), multi-input/branching filters, caching, and lazy/reactive recomputation.
    - Consolidate glyph parameters (filter node vs. glyph output node), and handle interior arrows occluded by opaque surfaces.
    - Arrows without knowing about filters: today it takes *Add filter > Glyphs* on the mesh, a click on the filter row and the choice of the field. Better an *Arrows* choice where a vector field is picked for coloring, or *Show vectors* per object. The VR menu has this already (`MeshArrows`, a hidden Glyphs filter per mesh).
    - Add a *Filters* main menu alongside `Ctrl+Space` Quick Launch, basis functions with their scaling vectors, multi-input filters, glyph shapes other than arrows, and picking of glyphs.
  - **Embedded command / scripting interface inside `mesh_viewer`** (tightly coupled to the pipeline & dataflow model):
    - Evaluate a lightweight DSL vs. embedded Python or Lua console inside the viewer so every scene action, generator, filter chain, and camera/coloring operation is scriptable, reproducible, and inspectable from one unified command layer.
- [ ] **Multi-viewport refinements**
  - Design what should be linked across viewports and when (linked cameras, color ranges, explode state, display toggles, time steps; a constant pain point in ParaView, so make linking explicit, predictable, and easy to toggle).
  - Support structured multi-view layouts including 2×2 grids.
  - Fix multi-viewport behavior in focus mode (`Ctrl+H`), especially multiple windows and closing views cleanly.
  - Per-view cell-block visibility (currently shared across all views).
  - Compact time-series bar in narrow viewports: it wraps now, so nothing is clipped, but it takes several lines.
- [ ] **Settings, parameters & UI discoverability**
  - Rework the Settings and Properties/Parameters panels into clean, intuitive categories.
  - Extend the quick launcher (`Ctrl+Space`, generators and filters so far) to UI elements, settings, and parameters, so any toggle or setting can be jumped to or changed from the keyboard.
- [ ] **Rendering & coloring**
  - Switch to Reversed-Z (near = 1.0, far = 0.0; the depth buffer is `D32_SFLOAT` already) to eliminate perspective depth compression when zooming inside meshes.
  - Fix the cyclic phase-coloring branch cut seam (per-vertex lookup or interpolate $(\cos\theta, \sin\theta)$ and compute `atan2` in the fragment shader).
  - Exploded-view GPU optimizations:
    - Cull hidden interior cell edges in the vertex shader (using face adjacency in the edge table).
    - Indexed batch vertex pulling to shade 4 vertices per tetrahedron instead of 12.
  - Low `maxStorageBufferRange` limits (e.g., 128 MB on some Intel GPUs): the exploded view of a larger mesh only gives an error message now; split the buffers.
  - Support coloring for 1D elements (line segments) and point/node data without a rendered surface:
    - Display point/node data on rendered nodes/edges when *Surface* is disabled (affects all meshes, and currently has no workaround for line meshes).
    - Display cell/element scalar colors on 1D line segments.
  - Add tensor invariants/eigenvalues, log-scale color mapping, and custom color maps.
- [ ] **ID labels**
  - **Wrong place in stereo (`S`), fix this first.** `compute_id_labels()` places them for the point in the middle between the eyes, and they are drawn once, flat on the display. Each eye sees the mesh from its own place, so a label sits beside its element unless that lies exactly in the display; without stereo it fits. The same goes for the outline of the element under the mouse and the lines to the labels. They are not mixed for the glasses either (the color legends are), so their colors can flicker.
    - Idea 1: keep the layout of the middle, but draw every label into the picture of each eye before the two are mixed, shifted by what its element is shifted there. It then stands at the depth of its element.
    - Idea 2: labels in space as in VR (`compute_spatial_labels()`), which each eye sees from its own place. Missing there: *Everywhere*, hover with the mouse, labels fanned out with lines.
  - **Then VR:** in the headset, and on the monitor as *Right eye*, *Left eye* and *Both eyes*, the labels have a place in space, so they should fit (from the code; check it with the headset, also with stereo). *Spectator* has the flat labels of the normal view, so with stereo it has the same fault.
  - Tune default label sizes/thresholds across coarse, dense, and laptop displays; streamline the settings UI.
- [ ] **Selection & inspection**
  - Highlight selected elements without surface geometry (1D line segments currently show no selection highlight).
  - Support picking of nodes, edges, and faces, hover highlights, and right-drag rectangle selection.
  - Display node data of selected elements (*Properties* shows only ids and coordinates of the nodes), grouped by picked face and owning volume element. Open question: keep the quads of a wedge or hexahedron as quads, or split them into triangles as they are drawn?
  - Render `proc::EntitySet` layers in the Scene panel (toggle visibility, color by value/sign; marks from Python are there already, in one color each).
- [ ] **Field data plot**
  - Make *Overlay same shape* opt-in (or highlight the active curve and fade others): with it on, the default, choosing another array of the same shape changes nothing visible.
  - Cache the `double` conversions per object (done every frame now), move the plot to its own dockable panel, choose components by name instead of a slider, and support CSV/image export.
  - The meaning of the axes is not in the file (*Transpose* is a workaround); link the x-axis to the timeline where it is time.
- [ ] **Workspaces, export & publication output**
  - Workspace files (`.mvw`, TOML or JSON; *Save layout on exit* keeps only the panels and the application settings) saving window layout, relative mesh paths, pipeline filters, per-view settings/cameras/coloring/visibility, and time step (`File > Save/Open workspace`, `mesh-viewer session.mvw`, `Figure.save_workspace()`).
  - Export/save modified or filter-generated meshes via `mesh_io`.
  - Publication images for Typst / LaTeX: Python's `Figure` has any size and a transparent background already. Missing: vector (PDF/SVG) or separate color legends and axes, a resolution in DPI, light theme colors, and all of it from the window (`F12` saves what is on the screen).
- [ ] **Parallax view, stereo and VR** ([guide](docs/immersive.md))
  - VR: a cutting plane in the hand, values at a point, teleporting, passthrough, hand and body tracking.
  - VR on slow computers: do not draw the corners of the pictures that the lenses hide (OpenXR has a mask for them), simplified meshes.
  - Stereo: soften the left and right edge of the view where they cut off something in front of the display.
- [ ] **Mesh editing (very low priority)**
  - Interactive mesh editing and parametric re-generation of generated primitives (e.g., changing subdivisions/slices of a UV sphere, torus, or box after creation); intentionally deferred since dedicated tools like Blender already cover general mesh editing well.

---

## `mesh_bem`: Boundary Element Solvers

- [ ] **Codebase maintenance (low priority)**: split long functions (`HMatrix` constructor in `hmatrix.cpp`, `evaluate_fast` in `fast_potential.cpp`, `NB_MODULE` in `module.cpp`) when next touched. The drivers are long on purpose: they read top to bottom like the formulation.

---

## Build, CI & Packaging

- [ ] **PyPI public package naming**: pick a unique public PyPI distribution/import name (avoiding `ultranormalize` collisions with existing `meshio` and `meshtools` on `pypi.org`) before publishing to real PyPI. So far, everything went to TestPyPI and the GitHub releases only.
- [ ] **CI reliability**: add a retry loop around `docker pull` / `docker run` in `.github/workflows/viewer-linux.yml` to handle transient Docker Hub errors (500, 502) and timeouts. One of them fails the whole run.
- [ ] **GitHub Actions Node 24 migration**: Node 20 is deprecated, and GitHub runs the actions made for it on Node 24 with a warning in every run. Update them: `actions/checkout@v4`, `actions/cache@v4`, `actions/setup-python@v5`, `actions/upload-artifact@v4`, `actions/download-artifact@v4`, `ilammy/msvc-dev-cmd@v1`.
- [ ] **Compile-time optimization**: add precompiled header (PCH) support for `<std>` + Eigen in `nobcpp`.
- [ ] **macOS support**: test building and running on macOS (currently untested, no device; the viewer would need MoltenVK).

---

## Owner Manual Verification Checklist

- [ ] **Multi-viewport workflow**: *View > New view*, per-viewport coloring & legends (boundary and exploded), closing views, Scene eye columns, *Link cameras*, `--compare`, picking and `F` in secondary views.
- [ ] **Exploded view picking**: verify clicking shrunk cells hits the exact visible cell with back-face culling active.
- [ ] **Time-series playback**: test with two time-series files open (`Space` / `Left` / `Right` without stealing UI focus, *Sync* toggle on/off, no colorless frame on step change or loop wrap, 10 s log summaries).
- [ ] **Python interactive `Figure.show()`**: *Only the view* / *Full app* toggle, picking, playback, filters, and camera/selection persistence after closing the window.
- [ ] **Laptop / integrated GPU check**: benchmark `heart.vtu` frame times, MSAA 1x/2x/4x, and ID label responsiveness on a laptop display, in the normal window (VR is measured, see the [viewer's README](mesh_viewer/README.md#drawing-large-meshes)).
- [ ] **VR**: turn an object with the left stick while the right one is held in; the larger hints beside the controllers at a low resolution (laptop).
- [ ] **Stereo on a TV**: calibration, *Distance*, and how far things can come out ([guide](docs/immersive.md#on-a-tv-or-a-projector)).
