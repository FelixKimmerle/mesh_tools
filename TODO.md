# TODO

Open tasks for `mesh_tools`, organized by component.

---

## `mesh_io` — File I/O & Test Suite

- [ ] **Rework the test mesh corpus and test suite**
  - Replace the current ad-hoc test meshes (partially borrowed from VTK/ParaView and `nschloe/meshio`) with dedicated, deterministic generator functions targeting meaningful and tricky cases:
    - All supported linear element types (`point`, `line`, `triangle`, `quad`, `tetra`, `pyramid`, `wedge`, `hexahedron`) and mixed multi-block meshes
    - Scalar, vector, tensor, and complex point/cell/field data across all numeric types (`i8`–`u64`, `f32`, `f64`), including `NaN`/`Inf` and blocks with missing fields
    - Sparse / non-contiguous node and element IDs, 64-bit indices, empty blocks, and degenerate cells
    - Multi-step time series (Exodus II and PVD) with both constant and time-varying arrays
  - Cross-validate generated meshes via automated round-trip tests through `nschloe/meshio` (and VTK where available) to verify format compatibility and node ordering.
- [ ] **Python `meshio` API parity**
  - Match VTK node ordering in the Python API for quads, pyramids, wedges, and hexahedra.
  - Add `cells_dict` and `meshio`-compatible `cell_data` layout helpers.
- [ ] **Higher-order elements**
  - Support reading/writing higher-order cells (currently skipped with a warning).

---

## `mesh_proc` — Geometry, Topology & Generators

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
  - Upward adjacency (node → edges, edge → faces, node/edge → elements) as CSR transposes, plus boundary/interior flags per dimension.
  - Oriented volume incidences (`D2` with $D_2 D_1 = 0$), Betti numbers via rank over $\mathbb{Z}/2$, and non-manifold pinch-edge diagnostics.
  - Volume cohomology / relative cohomology $H^1(M, \partial M)$ and thick cut surfaces.
  - Unify or cross-check the element face tables in `element_topology` and `element_boundary`.
- [ ] **Entity sets (`proc::EntitySet`)**
  - Represent typed entity collections (dimension, IDs, optional values/signs, name) with producers for boundary/interior, non-manifold entities, star/closure/link, and homology/cohomology chains and cuts.
  - Define a lightweight serialization format (JSON sidecar or VTU field) for Python ↔ viewer interchange.
- [ ] **Python bindings**
  - Expose entity sets, volume topology/incidences (SciPy-compatible sparse matrices), and volume generators.
- [ ] **Materialized exploded mesh**
  - Add `shrink_cells()` returning a real `Mesh64` when needed by solvers or export.

---

## `mesh_viewer` — UI, Rendering & UX

- [ ] **Filter & glyph pipeline architecture and embedded command interface**
  - Design the overall pipeline architecture and dataflow holistically before adding more isolated features:
    - Decide how derived-field filters attach arrays (in-place/view vs. mesh duplication), multi-input/branching filters, caching, and lazy/reactive recomputation.
    - Consolidate glyph parameters (filter node vs. glyph output node), offer vector arrows directly from coloring controls, and handle interior arrows occluded by opaque surfaces.
    - Add a *Filters* main menu alongside `Ctrl+Space` Quick Launch and support basis-function / multi-input filters.
  - **Embedded command / scripting interface inside `mesh_viewer`** (tightly coupled to the pipeline & dataflow model):
    - Evaluate a lightweight DSL vs. embedded Python or Lua console inside the viewer so every scene action, generator, filter chain, and camera/coloring operation is scriptable, reproducible, and inspectable from one unified command layer.
- [ ] **Multi-viewport refinements**
  - Design what should be linked across viewports and when (linked cameras, color ranges, explode state, display toggles, time steps — a constant pain point in ParaView; make linking explicit, predictable, and easy to toggle).
  - Support structured multi-view layouts including 2×2 grids.
  - Fix multi-viewport behavior in reduced UI mode (`Ctrl+H`), especially multiple windows and closing views cleanly.
  - Per-view cell-block visibility (currently shared across all views).
  - Compact time-series bar in narrow viewports so *Lock range* and *Sync* are not clipped.
- [ ] **Settings, parameters & UI discoverability**
  - Rework the Settings and Properties/Parameters panels into clean, intuitive categories.
  - Consider a global search / command palette for UI elements, settings, and parameters (so any toggle or setting can be jumped to or changed from the keyboard).
- [ ] **Rendering & coloring**
  - Switch to a Reversed-Z floating-point depth buffer (`D32_SFLOAT`, near = 1.0, far = 0.0) to eliminate perspective depth compression when zooming inside meshes.
  - Fix the cyclic phase-coloring branch cut seam (per-vertex lookup or interpolate $(\cos\theta, \sin\theta)$ and compute `atan2` in the fragment shader).
  - Exploded-view GPU optimizations:
    - Cull hidden interior cell edges in the vertex shader (using face adjacency in the edge table).
    - Indexed batch vertex pulling to shade 4 vertices per tetrahedron instead of 12.
  - Handle low `maxStorageBufferRange` limits (e.g., 128 MB on some Intel GPUs).
  - Support coloring for 1D elements (line segments) and point/node data without a rendered surface:
    - Display point/node data on rendered nodes/edges when *Surface* is disabled (affects all meshes, and currently has no workaround for line meshes).
    - Display cell/element scalar colors on 1D line segments.
  - Add tensor invariants/eigenvalues, log-scale color mapping, and custom color maps.
- [ ] **ID labels**
  - Optimize candidate collection (parallelize per source/chunk, eliminate per-face `clip_polygon` allocations, skip work when zoomed too far out).
  - Tune default label sizes/thresholds across coarse, dense, and laptop displays; streamline the settings UI.
- [ ] **Selection & inspection**
  - Highlight selected elements without surface geometry (1D line segments currently show no selection highlight).
  - Support picking of nodes, edges, and faces, hover highlights, and right-drag rectangle selection.
  - Display node data of selected elements (grouped by picked face and owning volume element).
  - Render `proc::EntitySet` layers in the Scene panel (toggle visibility, color by value/sign).
- [ ] **Field data plot**
  - Make *Overlay same shape* opt-in (or highlight the active curve and fade others).
  - Cache `double` conversions per object, move the plot to its own dockable panel, link the x-axis to the timeline where applicable, and support CSV/image export.
- [ ] **Workspaces, export & publication output**
  - Workspace files (`.mvw`, TOML or JSON) saving window layout, relative mesh paths, pipeline filters, per-view settings/cameras/coloring/visibility, and time step (`File > Save/Open workspace`, `mesh-viewer session.mvw`, `Figure.save_workspace()`).
  - Export/save modified or filter-generated meshes via `mesh_io`.
  - Resolution-independent publication screenshots with vector (PDF/SVG) color legends and axes.
- [ ] **Mesh editing (very low priority)**
  - Interactive mesh editing and parametric re-generation of generated primitives (e.g., changing subdivisions/slices of a UV sphere, torus, or box after creation); intentionally deferred since dedicated tools like Blender already cover general mesh editing well.

---

## `mesh_bem` — Boundary Element Solvers

- [ ] **Deduplicate remaining I/O and mesh processing**: audit what mesh I/O (`io/vtu.cpp`, `io/time_series.cpp`, etc.) and mesh processing / geometry / topology code still lives in `mesh_bem` and remove or replace it with calls to `mesh_io` and `mesh_proc`.
- [ ] **Codebase maintenance (low priority)**: split long driver functions (`HMatrix` constructor in `hmatrix.cpp`, `evaluate_fast` in `fast_potential.cpp`, `solve_transmission` in `transmission.cpp`) when next touched.

---

## Build, CI & Packaging

- [ ] **CI reliability**: add a retry loop around `docker pull` / `docker run` in `.github/workflows/viewer-linux.yml` to handle transient Docker Hub 500s and timeouts.
- [ ] **GitHub Actions Node 24 migration**: update actions targeting Node 20 (`actions/checkout`, `actions/cache`, `actions/setup-python`, `actions/upload-artifact`, `actions/download-artifact`) before Node 20 deprecation.
- [ ] **Compile-time optimization**: add precompiled header (PCH) support for `<std>` + Eigen in `nobcpp`.
- [ ] **macOS support**: test building and running on macOS (currently untested).
- [ ] **Codebase maintenance (low priority)**: split remaining long functions in `mesh_io` (`NB_MODULE` in `module.cpp`, `write_gmsh_impl`) when next touched.

---

## Owner Manual Verification Checklist

- [ ] **Multi-viewport workflow**: *View > New view*, per-viewport coloring & legends (boundary and exploded), closing views, Scene eye columns, *Link cameras*, `--compare`, picking and `F` in secondary views.
- [ ] **Exploded view picking**: verify clicking shrunk cells hits the exact visible cell with back-face culling active.
- [ ] **Time-series playback**: test with two time-series files open (`Space` / `Left` / `Right` without stealing UI focus, *Sync* toggle on/off, no colorless frame on step change or loop wrap, 10 s log summaries).
- [ ] **Python interactive `Figure.show()`**: *Only the view* / *Full app* toggle, picking, playback, filters, and camera/selection persistence after closing the window.
- [ ] **Render on demand**: confirm hover highlights, tooltips, progress bars, and Log panel stay responsive and never go stale while idle.
- [ ] **Laptop / integrated GPU check**: benchmark `heart.vtu` frame times, MSAA 1x/2x/4x, and ID label responsiveness on a laptop display.
