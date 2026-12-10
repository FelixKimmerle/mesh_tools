# Python viewer API and multiple viewports

Design for the `mesh_viewer` Python module (notebooks: static images and an interactive window
configured from Python) and for multiple viewports in the app. Both need the same change: the
viewer split into a core that does not need a window, with a *view* (camera + view settings +
what is shown) as its own type. Goals 3 and 4 of the December 2026 goals.

## What the user gets

```python
import mesh_io, mesh_viewer as mv

mesh = mesh_io.read("heart.vtu")
fig = mv.Figure(size=(900, 600))                         # one view; mv.Figure(shape=(1, 2)): two
obj = fig.add(mesh, color="pressure", cmap="viridis", edges=True, explode=0.3)
fig.add_glyphs(obj, "grad_pressure", scale=0.5)
fig.highlight(obj, cells=[12, 40], color="red", label="inflow")       # legend entry
fig.highlight(obj, nodes=[3, 7, 9], color="yellow", label="sensors")
fig.highlight(obj, edges=[(3, 7)], color="cyan")
fig.camera(view="iso", focus=obj.cells([12, 40]), zoom=1.5)

fig                     # notebook: shown as an image (_repr_png_), rendered offscreen
img = fig.render()      # NumPy (h, w, 4) uint8
fig.save("heart.png")
fig.show()              # native window, reduced UI; blocks until closed (like plt.show())
fig.camera()            # the camera as the user left it in the window
```

- **Static images** need no window and no display (offscreen Vulkan); same look as the app,
  legends included.
- **`show()`** opens a native window in the same process and blocks until it is closed
  (decided 2026-12-10). It starts **reduced**: the 3D view(s), a slim toolbar, the time bar,
  legends. A *Full mode* button turns the same window into the complete app (Scene,
  Properties, Settings, Log panels, filters); *Reduced* goes back. What the user changed
  (camera, selection, visibility, explode) is in the `Figure` afterwards.
- Meshes are shared with `mesh_io` / `mesh_proc` / `mesh_bem` objects (`mesh_io.Mesh`, the
  same C++ type), no files, no copies.
- The module is `mesh_viewer` (sources in `mesh_viewer/src/python`, like mesh_io / mesh_proc).

## Architecture

```
mesh_viewer_core (static library)             mesh_viewer (app)      mesh_viewer (Python)
  Session: VulkanContext, Scene,                main.cpp, CLI          nanobind module:
    views, ImGui context                        Window frontend        Figure / View / Object,
  View: Camera, ViewSettings, visibility,                             render() -> NumPy,
    ViewportRenderer target, labels                                   show() -> Window frontend
  frontends: Window (interactive, reduced /
    full UI), Image (offscreen, overlays)
```

- **Session** (today's `Application` minus the window): Vulkan context, `Scene`, the views,
  selection, the ImGui context. Created headless (no surface / swapchain extension; the
  swapchain device extension becomes optional) or with a window.
- **View** (new): `Camera`, the per-view part of `RenderSettings` (explode, edges / nodes /
  surface, opacity, lighting, labels, background), which objects / blocks are visible *in this
  view*, its `ViewportRenderer` target, its id labels. Everything that is data stays in the
  scene (meshes, filters, time series, coloring for now). The app has one view at first;
  multiple views are the same type.
- **Overlays in images**: color legends and id labels are ImGui drawing. The image frontend runs
  an ImGui frame without a platform window (`io.DisplaySize` = image size), draws the same
  overlay functions over a full-size view and renders the draw data into an offscreen color
  image (the ImGui Vulkan backend needs only a render pass and a framebuffer), then reads it
  back. So images and the app share one code path; nothing is drawn twice.
- **Reduced / full UI**: one window, two layouts of the same panels. Reduced: the view(s) as
  the dock space, a slim toolbar; full: today's dock layout. Switching keeps the session.
- **Blocking `show()`**: runs the window loop on the calling thread and returns on close; the
  window and its swapchain are created on `show()` and destroyed on return, the session (GPU
  data) stays, so a second `show()` or `render()` is cheap.

## Multiple viewports (app)

- Each view is a dockable *3D View* panel (ImGui docking): split side by side, tabbed, or
  floating. *View > New view* adds one (same camera as the active view).
- **Visibility per view, not "the focused view has authority"** (the ParaView pain point): the
  Scene tree shows one eye button per view for every object (and block), so it is always clear
  what is visible where.
- Optional camera link between views (comparing two files: same camera, side by side).
- The toolbar, time bar and legends belong to their view; selection and the Properties panel
  stay global.

## Color legends

Legends never cover the mesh by default: they sit in a strip beside the view (the app:
*Settings > Display > Color legends*: beside / over the view / hidden; Python: `fig.legend =
"right" | "inside" | None`). Ticks are "nice" values with a shared power of ten (`×10⁻⁴`), like a
matplotlib colorbar; titles are the field on one line and the part / component on a second,
cut with "..." when long. Python figures can have a `title` centered above the view (and the
window title, once `show()` exists).

## Backgrounds

`fig.background` takes any RGB(A) color; `render(transparent=True)` / `save(...,
transparent=True)` (or a background with alpha 0) give no background, for papers. Images are
composed with premultiplied alpha (3D view cleared premultiplied, copied into the image frame,
ImGui overlays blended on top) and read back as straight alpha, so edges, outlines and text
keep correct partial alpha; on transparent or light backgrounds legend and title text is dark.

## Time and complex data

Images show one moment: `mesh.step = k` or `fig.time = t` (the shared timeline: every time
series at its last step at or before t; `fig.times`). The interactive window plays it (time bar,
`show(play=True, fps=...)`); the time shown when it closes stays. Complex fields: coloring by
part (real, imag, magnitude, phase); arrows of `part="real" | "imag"` or `phase=φ`
(Re(u e^{iφ})), several sets on one length scale with `reference=` (Re and Im together show the
phase offset); `mesh.harmonic(n)` turns them into a time series over one period.

## Backends

How a figure is shown is chosen explicitly, never guessed from the environment:
`mv.set_backend("static")` (default: images; `fig.show()` displays the image) or
`mv.set_backend("interactive")` (`show()` opens the native window and blocks until it is
closed; the camera the user left there is kept until `camera()` is called again). Whether a
display exists is not guessed either: without one, opening the window fails with an error.
`Figure._fig.show(screenshot, full)` is a test hook (draw, save the view, close).

## Highlights and legends

`highlight()` creates an entity set: nodes, edges, faces or cells of one object with a color and
an optional legend label (roadmap phase 3, *Entity sets and layers*, gets its first producer
from Python). Cells and faces draw like today's selection highlight in their own color; nodes as
the node sprites; edges as thick lines over the surface. A legend lists the labelled sets.

## Milestones

Status 2026-12-10: 1-4 done (4: `View` with its own hidden set and camera link; the app holds
one view slot per 3D view panel; Scene panel eye columns per view; `--compare`; Python
`Figure(shape=...)`, `fig[i]`, `add(view=...)`, images as a grid of views). Before: 1, 2 and 3 done (3: `Application` on an `ExternalSession`: the figure's
context, scene, `View` and selection; reduced / full dock layouts in one window; the Python
context is created with the window surface extensions, which need no display; each ImGui layer
keeps and re-selects its own context). Before: 1 and 2 done (`mesh_viewer/src/offscreen/`, `mesh_viewer/src/python/`,
[TUTORIAL.ipynb](../TUTORIAL.ipynb) uses them). Open from them:

- The pip wheel (`packaging/`) does not build mesh_viewer yet: it would need Vulkan headers,
  `glslc`, SDL3 and ImGui on every machine that builds the wheel. Today: `./nobcpp release` and
  `PYTHONPATH=build/nob/release/python`.
- The app still has its own camera / settings members; it moves to `View` with milestone 4.
- Re-running the notebook: `uv run --no-project --with nbconvert --with ipykernel --with numpy
  --with scipy jupyter nbconvert --to notebook --execute --inplace TUTORIAL.ipynb` with
  `PYTHONPATH` unset (the notebook finds `build/nob/release/python` itself). Mesa's RADV prints
  a "not conformant" warning on stderr; it can be dropped from the outputs.

1. **Core split and headless images** (C++ only): `View` type, headless `VulkanContext`, image
   frontend with overlays and readback, `mesh_viewer_core` library. Checked by a C++ test that
   renders an image without a display, and by `--screenshot` using it.
2. **Python, static images**: `Figure`, `add` (mesh, path, time series; color, colormap,
   range, edges, explode, opacity, visibility of blocks), `camera` (presets, direction / up,
   focus on objects / cells, zoom, explicit eye / target), cell highlights through the
   selection highlight, `render` / `_repr_png_` / `save`. Python tests compare against a
   reference image tolerance.
3. **Interactive `show()`**: reduced window, *Full mode* switch, state back into the `Figure`.
4. **Multiple views**: in the app (docking, per-view visibility in the Scene tree, camera link)
   and in Python (`Figure(shape=...)`, `fig[0, 1]`).
5. **Entity highlights and glyphs from Python** (done 2026-12-10: `Figure.add_glyphs` (the
   Glyphs filter through `GlyphParameters`), `Figure.mark` (MarkSet: nodes / edges / faces / cells,
   colors, legend entries, focus); open: a legend for glyph colors): node / edge / face / cell sets with colors
   and legend, `add_glyphs` with the Glyphs filter's settings.

Out of scope for now: a widget streaming frames into the notebook cell (remote Jupyter), and a
non-blocking window.
