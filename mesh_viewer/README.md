# mesh_viewer

A lightweight ParaView replacement built on SDL3, Vulkan and Dear ImGui (docking).
Meshes are read with **mesh_io** and prepared for display with **mesh_proc**.

```
mesh_viewer [mesh files...]      # or File -> Open (Ctrl+O)
```

Controls (3D viewport):

| Input | Action |
|-------|--------|
| left mouse drag | rotate (free trackball rotation, no pole lock) |
| middle mouse drag | pan |
| wheel | zoom |
| `F` | focus the selection: frame the selected meshes, blocks and cells and orbit around their center (nothing selected: fit all) |
| `Ctrl+F` | center on the selection: orbit around its center without zooming (only the target moves) |
| `Shift+F` | fit all |
| `T` | isometric view (space diagonal) |
| `Ctrl+Space` | quick launcher: search and create generators or apply filters |
| `Shift+Space` | toggle the exploded view (animated) |
| `Ctrl+O` | open a mesh file |
| `Ctrl+H` | only the 3D view <-> the full app (like the button at the bottom right of the view) |
| right click | select: object, click again: cell (see Selection) |
| `B` + right click | select the whole cell block |
| `Shift` + right click | add / remove (multi-selection) |
| `Ctrl` + right click | selection one level up (cell -> block -> object) |
| `Ctrl+A` | select all on the current level (meshes / blocks of the mesh / cells of the block) |
| `Delete` | remove the selected meshes (like *Remove* in the Scene panel) |
| `N` / `E` / `G` / `C` | toggle node / edge / face / cell ID labels |
| `Space` | play / pause a loaded time series |
| `Left` / `Right` or `[` / `]` | previous / next time step |
| `P` / `Shift+P` | the parallax view: look around the objects by moving your head / its grid box (see Parallax view) |
| `V` / `Shift+V` | the VR headset / what the monitor shows meanwhile: right eye, left eye, both, spectator (see VR) |
| `F11` | fullscreen |
| `F12` | save a cropped PNG screenshot to `screenshots/` |
| `Esc` | clear the selection (a second `Esc` quits) |
| axis triad (top right) | click an axis to look along it |

*Reset layout* (Settings > Application) gives Scene and Settings / Properties a fixed width of 17
font heights each and the Log 8 lines, at most a third of the window each, whatever the window
size: ImGui keeps panel sizes when the window is resized, and the 3D views take the difference.
| *View > Camera* | look along ±X/±Y/±Z (ParaView conventions), isometric; lists the mouse controls |
| toolbar (top left) | Explode, ID labels (`N`/`E`/`G`/`C`), hover mode (*Face* / *Element*), coloring of the selected object |

Panels: **Scene** (entity browser: meshes and their cell blocks, visibility per mesh / block),
**Properties** (coloring; details of the selected mesh, block or cell incl. data ranges), **Settings** (display, explode, style, id labels, selection),
**Log**. Settings and Properties start as tabs of one dock node (Settings in front); drag a tab to stack them.

## Source layout

| Folder      | Contents |
|-------------|----------|
| `app/`      | `Application` (owns all subsystems, main loop), `ParallaxMode` (parallax view: connects tracking, displays, UI and rendering) with `OutputWindow` (window on another display), `HeadsetMode` (VR: connects the headset, the hands, UI and rendering) with `HeadsetTools` (menu, labels and hints in the room), `HeadsetProps` (floor, hands, the person) and `HeadsetSpectator` (the window's cameras meanwhile), logging setup, log channels, `Benchmark` (`--benchmark`) |
| `platform/` | `Window` (SDL init, window, event pump), connected displays and their size in mm (EDID), executable / resource paths |
| `vulkan/`   | `VulkanContext` (instance, device, queue, uploads), `Swapchain`, `Buffer`, `Image`, `ShaderModule`, `Pipeline` + `PipelineBuilder`, `RenderTarget` (offscreen MSAA target shown as an ImGui image), `SampledImageSet` (one sampled image as a descriptor set), `GpuTimer` (GPU time per pass, timestamp queries) |
| `render/`   | `Camera`, Vulkan vertex layouts + push constants, `FaceGeometry` (CPU view of the drawn faces: picking, labels) with `MeshGeometry` (explicit triangles) and `PerCellGeometry` (exploded view, nothing stored per face), `GpuMesh` / `GpuCells` (vertex pulling) / `GpuGlyphs`, `ViewportRenderer` with `SelectionRenderer` (highlight), `GlyphRenderer` and `RoomRenderer` (pictures in the scene and the narrowed view, VR), `ColorMap` presets + `ColorMapTexture` (GPU lookup table), `RenderSettings`, PNG writer (screenshots) |
| `tracking/` | Where the viewers' eyes are, from camera images (library `mesh_viewer_tracking`, no Vulkan or UI, always optimized): `CameraSource` (V4L2, SDL on Windows, recordings), `Network` (runs the two small face networks, AVX2 / SSE2), `FaceModels` (face detector and landmarks: `models/face_models.bin`, built into the executable), head pose, `HeadTracker` (several people, ids), `TrackingService` (its thread) |
| `immersive/parallax/` | The geometry of the parallax view: `room` (displays, camera and eyes in one frame; eye -> `WindowView` of a camera), `EyeFilter` (Kalman filter, prediction), `ParallaxController` (whose eyes each display follows), settings and their file, the grid box |
| `immersive/headset/` | VR: `HeadsetRuntime` / `HeadsetSession` (all of OpenXR: finding the headset, its pictures, poses and buttons), `HeadsetConnection` (looks for it, notices when it is gone and why, tries again), `Placement` (where the scene stands in the room, eye -> `Frustum`), `SceneHands` (holding, flying, scaling, clicks, undo; plain math on poses, no OpenXR), `RoomPanel` (a menu in the room as a mouse surface for the hands), `make_probe()` (what a hand touches or points at), settings and their file |
| `scene/`    | `Scene` (+ the pipeline scheduling in `scene_pipeline.cpp`), `SceneObject` (a mesh), `GlyphObject`, `PreparedMesh`, `MeshInfo` (sizes, blocks, data ranges), `Selection` + click rules, mesh loading via mesh_io, background jobs with progress (`JobProgress`), coloring (`ColorBy`, `vertex_scalars()`, `mesh_scalars()`) |
| `pipeline/` | `Filter` interface (typed ports, parameters + UI, background job), `FilterNode`; one file per filter (`gradient_filter.cpp`, `glyph_filter.cpp`), their registry (`filter_registry.cpp`) and shared parameter widgets (`filter_ui.hpp`) |
| `labels/`   | Id labels (`compute_id_labels()`): Selection + Hover (surface face vs whole 3D element with hover wireframe and inspector card), Selection only, and camera-only zoomed-in Everywhere; radial callout nudging with leader lines, oriented-box collision avoidance, and zero-allocation cache check (`IdLabelCache`). `screen_geometry.*`: centroids and rotated-box overlap. `compute_spatial_labels()`: labels with a place in space, for VR |
| `picking/`  | `Picker` interface, `RayPicker` (CPU ray tracing), `GpuPicker` (ID buffer) |
| `offscreen/`| `OffscreenRenderer`: a scene and a `View` (camera + settings) rendered into an image without a window, overlays (legends) included, through the app's ImGui path (`ImageFrame`: offscreen color image + readback); `settle()` |
| `python/`   | the Python package `mesh_viewer` (`_core` nanobind module + `mesh_viewer/__init__.py`), its tests in `python/tests` |
| `test/`     | `mesh_viewer_test`: offscreen rendering without a display; VR with a headset that is only pretended (`FakeHeadset`: a strict OpenXR runtime inside the test program, which never touches a real one) |
| `ui/`       | `ImGuiLayer` (context + backends, fonts, DPI), theme, main menu + file dialog, dock layout, scene / properties / settings / log panels, pipeline pages of the properties panel, field data plot (ImPlot), viewport panel (overlays, axis triad), parallax panel + camera picture, VR panel, the menu inside VR (`headset_menu`) and `Canvas` (an image drawn with ImGui, for things in the scene), coloring controls + color legends, shared widgets |
| `shaders/`  | GLSL (`surface`, `edge`, `line` (thin lines that do not shimmer while they move), `node`, `glyph`, `pick`, `highlight`, `mask`, `outline`, `fullscreen`, `picture`, `tunnel`; `cell_*`: the same by vertex pulling), shared parts as includes (`draw_push.glsl` push constants, `cells.glsl` vertex pulling, `edge_fade.glsl`, `node_sprite.glsl`, `block_palette.glsl`), compiled to SPIR-V next to the executable (every shader depends on all `.glsl` includes) |

Destruction order matters for Vulkan; it is encoded in the member order of `Application`
(scene → renderer → ImGui → swapchain → context → window).

## Render on demand

The viewer draws only while something changes (input, animations, playback, loading and
filters running, typing) and a second after that; otherwise it waits for the next event, so an
idle window costs no GPU time (battery, heat). *Settings > Application > Render on demand*
turns it off (draw every frame). The log shows the frames drawn on exit.

## Application settings

*Settings > Application* holds what applies to all views:

- **Render on demand** (above).
- **Anti-aliasing**: off, 2x, 4x (default) or 8x MSAA; lower it on slow or integrated GPUs.
  Counts the GPU does not support are disabled. Applies at once.
- **Progress after** (default 100 ms): background jobs (loading, filters, exploded geometry)
  show their progress bars and "working" indicators only once they have run this long, so short
  jobs, such as steps loading while a time series plays, don't flicker. 0: always.
- **Save layout on exit**: on, closing the viewer saves the window layout (docking, panel
  sizes) and these settings to `mesh_viewer.ini` in the per-user data directory
  (`~/.local/share/mesh_viewer/`, `%APPDATA%\mesh_viewer\`), and the next start restores them.
  Off (default), only that flag is saved and every start uses the defaults: there is no question
  on exit. *Reset layout* builds the default layout again. The Python API's `show()`, batch
  screenshots and benchmarks never read or write the file.

## Several views

*View > New view* adds a 3D view of the same scene beside the active one (dockable like every
panel; close it with its tab's ×). Each view has its own camera, display settings (explode,
edges, legends, ...), **coloring** (each view's toolbar and Properties > Coloring while that view
is active can color the same object by a different data array, component, color map or range, with
matching per-view color legends), and **visibility**: the Scene panel has one eye column per view
(headed 1, 2, ...), so it is always clear what is visible where; the context menu's Show / Hide
acts on the view focused last, which the menus and the Settings panel act on too. *View > Link
cameras* makes all views follow the one you move. `mesh_viewer a.vtu b.vtu --compare` opens one
view per file, each showing its file, cameras linked.

## Parallax view

`P` (or *Parallax* in the 3D view's toolbar) turns the 3D view into a window: the camera at the display
follows your eyes, and the scene is drawn for where they are, so you look around the objects by moving
your head. Off by default; the camera is only open while it is on, and no picture is saved or leaves the
program. Everything else (rotating, zooming, coloring, time series) works as usual.

It needs a webcam and no other hardware. Two small networks (a face detector and one for face landmarks,
1.3 MB, built into the viewer) find the faces, the known shape of a face gives the head's position in
mm, and a filter smooths it and predicts it over the delay of camera and display. This takes a few
milliseconds of one CPU core per image, no GPU.

`P` also opens the *Parallax* panel with a map of the room and all settings, which are saved per machine
(`parallax.ini` next to `mesh_viewer.ini`). Hover a setting for what it does.

| Section | Settings |
|---|---|
| Effect | *Motion* (1: a real window, more exaggerates), *Depth*, *Behind the glass* (0: the front of the mesh sticks out of the display; 0.5 or more: all of it lies behind). *Box behind the glass* (`Shift+P`): a grid from the edges of the view to behind the scene, which shows what these do. The size of the scene is the zoom, as always |
| Viewers | whose eyes the view follows when several people are in the picture: *First stays* (default), *Nearest*, *Who looks at it*, *Pinned* (click a face in the camera picture), *Middle of all* |
| Calibration | camera angle, tilt and place; see below |
| Following | smoothing, prediction (*Look ahead*), glide |
| Displays | other displays that show the scene too; see below |
| Camera | device, picture, rate, how it is mounted, number of people; the camera picture in the 3D view (on by default; the mouse wheel over it changes its size) |

**Setting it up on a machine.** The display's size comes from the display. The camera is assumed to
be in the middle of the upper edge, looking straight ahead, 62° wide. To check: look at the box with
*Motion* 1 while you move your head; its front edge stays at the edges of the view, and its walls should
seem to stand still in the room. If not:

1. Sit so that your eyes are level with the camera and right in front of it, and click *My eyes are level
   with the camera*: this sets its tilt and turn.
2. Measure from the camera to your eyes, enter it, and click *is my distance to the camera*: this sets its view
   angle (laptop cameras are often wider than 62°).

**Placing the camera.** Your face has to stay in the picture, also close to the display. A camera on a monitor at
chest height should look up by about 15°; on a laptop, open the lid a bit further. Light from the front helps; in
the dark many cameras halve their frame rate, and the view follows less smoothly.

**The place of the window.** On Wayland a program cannot learn where its window is; the view is then drawn as if
the window were in the middle of the display. Exact in fullscreen (`F11`; `Ctrl+H` hides the panels), on
Windows and on X11.

**Several displays.** *Displays > Add a display* opens a window that fills another display. Enter where its middle is
(mm from the middle of the main display: right, up, towards you) and how far it is turned (*Left of 1* / *Right of 1*
start with a display of the same size beside the main one). It shows

- *The mesh itself* (default): in the middle of that display, from your angle to it, or
- *The scene continued*: one scene in the room behind all displays; large scenes run across them.

All displays use the one camera, so this works while your face is in its picture and turned away from it by
less than about 60°. A picture can only be right for one person at a time. Each display chooses its own (*Follow* there),
so two people can look at two displays; two people at the same display cannot both see it right.

**Without a camera**: `--eye x,y,z` (mm from the middle of the display: right, up, towards you) draws the view for that
position, `--camera <file or directory>` plays a recording (`.mjpeg` or a directory of images).

`examples/parallax_scenes.py` makes three scenes to look around in: Mount Everest, the center of Stuttgart, and
eddy currents above a coil with the field as arrows.

Not there yet: glasses-free 3D needs one picture per eye, which a normal display cannot show, so the depth comes from
motion only. The camera's lens distortion is ignored.

## VR

`V` (or *VR* in the 3D view's toolbar) puts the scene into your room: put on a headset, walk around the mesh,
look inside, take it in your hands. Coloring, edges, time series, the exploded view and everything else stay
as they are set in the 3D view. Off by default; nothing of it runs, and no headset is looked for, until then.

It works with every headset that has an OpenXR runtime:

- **Linux with a Meta Quest**: install [WiVRn](https://github.com/WiVRn/WiVRn) on the computer and its app of
  the same version on the headset, start it on the computer, and connect in the app. By USB cable (steadier,
  charges the headset) or Wi-Fi (the computer on a network cable, the headset on 5 or 6 GHz); the viewer does
  not notice the difference. Headsets on a cable: Monado or SteamVR.
- **Windows with a Meta Quest**: start Meta Horizon Link and set it as the active OpenXR runtime in its
  settings. Other headsets: SteamVR.

Nothing else is needed to build it: OpenXR's loader is fetched and linked statically; `./nobcpp --no-vr` leaves it
out (`V` then says so).

Start in either order: the viewer looks for the headset every two seconds and says in the *VR* panel what is
missing, also when the connection is lost in between or something goes wrong. After three errors in a row it switches
VR off and says why.

| Controller | Action |
|---|---|
| Grip | hold the whole scene, near or far: it moves and turns with the hand, also when you twist the wrist. From afar, pull the hand back and it comes closer; with *Keep level*, drag the ground you point at |
| Grip + a stick | up / down: larger / smaller around the hand; left / right: turn it |
| Both grips | pull apart / together: larger / smaller; turn |
| Left stick | fly where this hand points, the further away that is, the faster |
| `Y` / `X` | up / down, the more room there is, the faster |
| Right stick | left / right: turn the scene, or yourself in steps when you stand in it; up / down: larger / smaller around what you point at |
| Trigger, short | select a mesh, again: its element, as with the mouse; with ID labels the element at once |
| Trigger, held | take one mesh out; if it is far away, flick the wrist up (or pull) and it flies to your hand. Let go near its place, it slips back |
| `A` | the scene in front of you again, 70 cm wide |
| `B` | undo the last movement, step by step |
| `☰` (left) | the menu |

Cards beside the controllers say the same in the first seconds and while the menu is open. The ring of a hand
shows what it can do: blue, something is in reach; orange, it waits for the flick; green, it holds. If the right
stick flies (*Fly with*), the buttons change sides as well: `B` / `A` up / down, `X` in front of you, `Y` undo.
On controllers without two such buttons on each hand (Vive, Windows Mixed Reality), theirs do the same on both sides.

Every scene appears as you see it in the 3D view, and turns with your hands in every direction, near or far,
large or small, also from inside. *Keep level* in the menu is for maps and other places to stand in: it
straightens the scene as it lies now (the axis of the scene that is nearest to upright becomes upright) and
keeps it like that. You then drag it by the ground you point at, and twisting the wrist turns it like a knob. A
map that was seen from above hangs in front of you like a picture on a wall: take it, lay it down, then switch
*Keep level* on.

While a stick or button moves you through something that is around you, the edge of the view fades to the floor
of your room, since this makes some people dizzy (*Comfort*; off if you do not need it). Taken-out meshes are
only drawn elsewhere: the data and other views do not change.

**The menu** hangs in the room to your left: point at it, the trigger clicks, the stick scrolls, the grip carries
it elsewhere, and it comes back there the next time. *Scene*: life size (what a unit of the mesh is: mm, cm, m or
km), *Keep level*, faces, edges, nodes, exploded view, opacity, coloring, time steps, IDs. *VR*: comfort, speed of the sticks,
which one flies, resolution, smoothing, floor, hints and what the monitor shows, with the figures. All of it
applies at once, and the panel on the monitor shows the same settings.

**ID labels** hang in the room, on selected elements and on what a hand points at (or all around it), always equally
large to the eye. An element too small for them gets a magnified copy around it, like under a lens, just in front of
the surface; if two copies would cover each other, one moves aside. The mirrored eye on the monitor shows them as well.

**On the monitor** (`Shift+V`), for everybody else in the room: what the *right* or *left eye* sees, by default
calmed (without the small movements of the head) and filling the view; *both eyes*, as sent to the headset,
with the figures (pictures per second, late ones, sizes, what the hands do); or *spectator*, the person with
headset and hands in the scene, seen from beside them, where you rotate and zoom as usual. The window is drawn
with every second picture of the headset, which always goes first.

**Resolution.** 100 % is what the headset's software asks for, e.g. 2198x2418 per eye on a Quest 2, whose displays
have 1832x1920: the lenses stretch the middle of the picture, and only with more pixels is it sharp there. On a
slow computer, lower *Resolution* or *Anti-aliasing* first. The headset wants 72 or 90 pictures per second, as set
in its software; *late* in the figures counts those that missed their time.

The settings are saved per machine (`headset.ini` next to `mesh_viewer.ini`). Not there yet: a cutting plane in
the hand, values at a point, teleporting, passthrough, hand and body tracking.

## Python

The package `mesh_viewer` (built next to `mesh_io` / `mesh_proc` / `mesh_bem` in
`build/nob/<profile>/python`, with its shaders and fonts in the package directory) renders
figures offscreen: a `Figure` holds meshes (`mesh_io.Mesh` objects or files, time series
included) and one view, `render()` returns a NumPy RGBA image, `save()` a PNG, and notebooks
show a figure as its image. It needs a Vulkan device but no display. Examples and renders:
[TUTORIAL.ipynb](../TUTORIAL.ipynb).

```python
import mesh_viewer as mv
fig = mv.Figure(size=(720, 420), edges=True, background=(1, 1, 1))
m = fig.add("res/heart_wave.exo", color="wave", cmap="viridis", step=3)   # or a mesh_io.Mesh
m.color("wave", range=(-1, 1))                       # component=, part= (complex), legend=
fig.explode = 0.3
fig.camera(view="iso", focus=m.cells([10, 20]), zoom=1.5)   # or direction=(...), up=(...)
fig.highlight(m.cells([10, 20]), color=(1, 0.5, 0))
fig.title = "heart_wave, step 3"                     # centered above the view
fig.legend = "right"                                 # default; "inside" (over the view) or None
img = fig.render()                                   # (h, w, 4) uint8
mv.set_backend("static")                             # the default; chosen explicitly, never guessed
fig.background = (1, 1, 1)                           # any color (RGB / RGBA)
fig.save("paper.png", transparent=True)              # no background: PNG with alpha

mv.set_backend("interactive")
fig.show()        # a native window: the 3D view, "Full app" switches to all panels; blocks until closed
fig.camera()      # where the camera was left in the window

two = mv.Figure(size=(1000, 420), shape=(1, 2), title="before / after")   # views side by side
a = two.add("a.vtu", view=0)
b = two.add("b.vtu", view=1, color="u")
two[1].explode = 0.3                                  # per view: settings, camera, show / hide, color
two[0].color(b, "v", cmap="viridis")                  # per-view coloring of the same mesh
two.link_cameras = True                               # in show(): move one, both follow

g = fig.add_glyphs(m, "grad(wave)", max_glyphs=500, scale=1.5,   # arrows of a vector array
                   cmap="viridis")                    # or color=(r, g, b); length="uniform"; view=...
```

Glyphs from Python are the Glyphs filter on the mesh (`GlyphParameters`): they are made again when
the mesh changes (another time step). Complex vectors: `part="real"` (default) or `"imag"`, or
`phase=φ` for Re(u e^{iφ}), the field at that phase angle (also in the filter's panel); abs and
phase per component are no vectors (color the mesh by them). `reference=` puts several arrow
sets on one length scale (a magnitude, or another GlyphsObject; *Reference |v|* in the panel):
real and imaginary parts drawn together show the phase offset (parallel: in phase,
perpendicular: 90 degrees).

On a time series or an animated complex field (`mesh.harmonic(n)`), arrow lengths and colors use
the largest and smallest |v| of *all* steps (*Same scale for all steps* in the glyph properties,
`same_scale=` in Python; on by default), so a field that grows linearly also looks like it instead
of every step being stretched to its own longest arrow. Animated complex fields: exact over all
phases (per vector the extremes of |Re(u e^{iφ})| over φ, `proc::magnitude_range_over_phases`).
Series read from a file: the steps shown so far (complete after one pass of playback).

Marks: `fig.mark(mesh, nodes=... | edges=... | faces=... | cells=..., color=, label=, size=, view=)`
draws node, edge, face or cell sets in their own colors with a legend entry each (a scene item:
eye buttons per view, a row under its mesh in the Scene panel; click it and `F`, or
`camera(focus=marks)`, frames it).

Time series: images show one moment (`mesh.step = k`, or `fig.time = t` for all time series,
matched by time; `fig.times`); the interactive window plays them (`fig.show(play=True, fps=...)`).

Figures draw edges at 30 % opacity by default (`fig.edge_color`), so dense meshes do not turn
the colors dark; the headlight (`fig.lighting`) is on.

## Command line and screenshots

```
mesh_viewer [--screenshot out.png] [--size WxH] [--zoom steps] [--explode] [--nodes]
            [--labels nodes,edges,faces,cells] [--labels-everywhere] [--labels-element]
            [--select-cell id] [--mouse fx,fy] [--color field] [--step k] [--lock-range]
            [--harmonic n] [--back-faces] [--filter Type ...] [--benchmark frames]
            [--view +x|-x|+y|-y|+z|-z|iso] [--no-edges] [--fullscreen]
            [--parallax] [--camera source] [--eye x,y,z] [--vr]
            [--vr-monitor right|left|both|scene] [--screenshot-delay s] [mesh files...]
```

`--screenshot` saves the 3D view with its overlays (labels, legends, toolbar, timeline) as PNG once
everything is loaded (imports, filters, topology, exploded geometry, camera animations) and quits,
e.g. to check rendering changes without clicking. It captures the window image and crops it to the
3D view. `--zoom` zooms in by mouse wheel steps after fitting; `--explode` / `--nodes` start with
the exploded view / nodes on; `--labels` switches ID labels on (`nodes,edges,faces,cells`);
`--labels-element` switches hover mode to *Whole element* and `--select-cell` selects a cell in
block 0; `--mouse` places a virtual cursor for hover screenshots (fractions of the view).
`--color` colors the first loaded mesh by a point or cell field, `--step` jumps to a 0-based time
step, and `--lock-range` keeps the color bar range fixed across steps. `--harmonic n` plays the
complex fields of the first mesh as n time steps per period (with `--step k` / `--screenshot`:
paused at step k), `--back-faces` tints faces seen from behind (see below). `--filter Gradient --filter Glyphs`
chains filters on the first mesh (each on the first output of the previous one). `--view` looks along an
axis, `--no-edges` leaves out the mesh's lines, `--fullscreen` fills the display. `--parallax` starts with the
parallax view, `--camera` with this camera or recording, `--eye` for a fixed eye position. `--vr`
starts with VR, `--vr-monitor` with this view on the monitor; a screenshot then also saves the pictures of both
eyes (`out_left_eye.png`, `out_right_eye.png`), `--screenshot-delay` waits a while first. Interactively,
`F12` saves the 3D view to `screenshots/` next to the executable.

## Logging

All components log through **mesh_common** (`logging::info(...)`, or a `logging::Channel` such as
`mesh_io`, `viewer`, `vulkan`). The application installs three sinks: terminal (colored), a log file
in `<executable dir>/logs/mesh_viewer_<timestamp>.log`, and the Log panel (filter by level / text,
hover a line for its source location). Libraries never decide where messages go.

## From file to pixels

1. `Scene::import_file()` starts a background job: `mesh_io::read()` → `Mesh<int64_t, double>`
   → `build_mesh_geometry(mesh, TopologyMode::Boundary)` → `build_surface_bvh()` (`render/mesh_geometry.hpp`).
   The job reports its stage and progress (`JobProgress`), shown as progress bars in the 3D view and
   the Scene panel.
2. The math is mesh_proc's (no graphics API there): `extract_visible_topology()` (outer faces,
   unique edges / nodes), `triangulate_face()` (quads split along the shorter diagonal),
   `polygon_normal()` and cell centers. The viewer writes the results into its render arrays
   (`MeshGeometry`); faces are oriented away from their owning 3D cell, so inverted elements still
   shade correctly. The heavy steps run in parallel on all cores (see the mesh_proc notes below).
   Rule of thumb for new code: math (also in float / index form) goes to mesh_proc next to its
   generic version; render layouts and GPU tricks stay here.
3. `Scene::update()` uploads finished jobs on the main thread (`GpuMesh`, `GpuCells`);
   `render/vertex_formats.hpp` describes the Vulkan vertex layouts and push constants.
4. `ViewportRenderer::record()` draws surfaces, edges and nodes into the offscreen target,
   which the "3D Viewport" panel displays.

Positions are stored relative to the mesh's bounding-box center (model matrix places it), so
meshes far from the origin keep float precision.

## Exploded view

`Shift+Space` (or the toolbar / Settings) toggles it; the gap animates from 0 to the configured value.
The vertex shaders shrink each cell towards its center (`params.x` push constant), so changing the
gap is free (no rebuild).

Interior faces only become visible once cells are shrunk, so two geometries exist per object:

* **Boundary** (`MeshGeometry`, always built): outer surface only, shared edges / nodes
  de-duplicated, explicit vertices that carry their cell center. Cheap.
* **Per-cell** (`PerCellGeometry` + `GpuCells`): every face, edge and node of every cell, but nothing
  is stored per face. The GPU gets the mesh itself (float positions relative to the origin, uint32
  connectivity, cell centers, ~80 MB for 2.5 M tets) as storage buffers and draws without vertex
  buffers: `shaders/cells.glsl` turns `gl_VertexIndex` into (cell, triangle / edge / node of the cell)
  with small per-element-type tables from mesh_proc (`proc::face_loops()`, `proc::edge_node_pairs()`,
  numbered like `MeshTopology`), one draw per cell block (block index = instance index). Quads are
  split by the same rule as on the CPU (`proc::quad_split_at_02`), the flat normal is computed in the
  shader. Built in a background job right after the import (well under a second for 2.5 M tets,
  mostly the BVH), so the exploded view is ready when it is switched on.

While the per-cell geometry is being built, the boundary geometry is shrunk as a preview
(its faces already carry their owning cell centers).

## Selection

Two levels, object and cell. The first click selects the object, the next click on it selects the cell
under the cursor; clicking another cell of the same object selects that one, clicking another object
selects the object. Cell blocks are selected with `B`+click (the whole block under the cursor).

* `Shift`+click adds / removes items at the level of the last selected item (objects, cells, or blocks
  with `B`), e.g. several cells across blocks or objects. The last item is the *primary* one: the
  Properties panel shows its details (plus a list of all items) and the next click drills down from it.
* `Ctrl`+click goes one level up: cells -> their blocks -> their objects; objects stay selected
  (there is no level above). Clicking empty space clears, `Esc` clears.
* `Ctrl+A` selects all on the level of the primary item: nothing or an object selected -> all meshes
  shown; a block -> all blocks of its object(s); a cell -> all cells of its block (above 100 000 cells
  the block itself, which looks the same and keeps every frame fast).
* `Delete` removes the selected meshes, filters and glyph sets like *Remove* in the Scene panel (with
  what depends on them); blocks and cells are not deleted. `Ctrl+A`, `Delete` on the startup sphere
  gives an empty scene.

`F`, `Ctrl+F`, `Shift+F`, `Ctrl+A` and `Delete` work in the 3D views (hovered or focused) and in the
Scene and Properties panels, not in Settings or Log.

The rules live in one function, `apply_pick()` (`scene/selection.cpp`). In the Scene panel a click selects
an object or block, `Shift`/`Ctrl`+click adds / removes; selected objects and blocks are highlighted (a
selected cell highlights its block) and the panel scrolls to the primary item.

### Picking: two implementations of `Picker`

Both pick exactly what is drawn (exploded shrink, hidden blocks) and map the hit to
face -> (block, cell) via `FaceGeometry::face_cell()`; both geometries use the same face ids on the
CPU and the GPU (per-cell: `first_face + cell * faces_per_cell + local face`). Settings > Selection switches between them;
"Compare both methods" runs both and logs timings and whether they agree.

* **Ray tracing (`RayPicker`, CPU).** The pixel becomes a world ray built from the camera frame
  (`RayPicker::pixel_ray`; the inverse view-projection is badly conditioned in float), transformed into each object's model space and traced with
  `FaceGeometry::closest_hit()`: for the boundary a BVH over the triangles grouped by cell
  (`SurfaceBvh`), for the per-cell geometry a BVH over the cells (`proc::cell_boxes()`) whose leaves
  test the shrunk cell with `proc::spatial::intersect_element_faces()`. The BVH (`proc::spatial::Bvh` in mesh_proc) only knows
  boxes and asks a callback to intersect a primitive, so it can be reused for edges, points or a
  top-level BVH over objects. The exploded view is handled exactly without rebuilding: a shrunk vertex
  lies between the original vertex and the cell center, so a box containing the cell also contains it.
  BVHs are built in the background together with the geometry, so the first pick does not wait.
  Extension points: SAH binning in `Bvh::build`, edge / node picking with a pixel tolerance, a
  two-level BVH for many objects, hover picking.
* **ID buffer (`GpuPicker`, GPU).** Surfaces are rendered with a pick matrix that maps the clicked
  pixel onto a 1x1 `R32G32_UINT` target, writing (draw item + 1, face id); depth test keeps the
  nearest face. The pixel is copied into a host-visible buffer and read back synchronously.

### Highlight (`SelectionRenderer`)

Selected objects use the triangles of the displayed geometry. The displayed (boundary) surface only
contains the outer faces of the mesh, so selected cells and blocks get their own small highlight geometry
(`proc::extract_cells()` + `build_mesh_geometry()`, cached per object until the selection changes): all faces
of each selected cell, or the block's own outer surface (in the exploded view the per-cell geometry already
has every face of a block, so the block is drawn again with `GpuCells`). The highlight triangles are drawn twice:

1. **Fill**: translucent color with the surface's depth bias and `LESS_OR_EQUAL`, so only the
   visible part is tinted.
2. **Outline**: the triangles are rendered *without* depth test into an `R8` mask; a full-screen
   pass colors every pixel outside the mask within `outline_width` pixels of it. Constant screen
   width, no stencil buffer, no extruded geometry (which fails for flat cells), and the outline
   also shows selected parts hidden behind other geometry ("x-ray", in the normal and the exploded view).

## Coloring by point / cell data

Color legends sit in a strip beside the 3D view by default, so they never cover the mesh
(*Settings > Display > Color legends*: beside the view / over the view / hidden; screenshots
include the strip). Ticks are nice values with a shared power of ten (`×10⁵`), titles the field
plus a second line with the part / component, cut with "..." when long. Everything is right-aligned:
the bars of all legends line up at the right edge with their numbers to the left, so neither the
length of a title nor of the numbers moves a bar; legends stacked in a column share one width.

Like ParaView's coloring toolbar: the combo in the viewport toolbar (and Properties > Coloring) colors the
selected object (or the only one) by "Solid Color" (Settings > Style > Surface color), "Block Colors"
(one palette color per cell block), a point data array (dot) or a cell data array (square); vectors / tensors get a component combo (Magnitude, X, Y, Z, XX, ...), complex
arrays a part combo (Abs, Real, Imag, Phase). Properties > Coloring also picks the color map, edits the
range ("Rescale" = data range) and toggles the legend (scalar bar, bottom right of the view).

How it works, and where to extend it:

1. `ColorBy` (`scene/coloring.hpp`) says what is shown. `vertex_scalars()` turns it into one float per
   boundary vertex: point data through the vertex's mesh node (`MeshGeometry::surface_vertex_node`),
   cell data through the cell of the vertex's face; `mesh_scalars()` into one float per node or per
   cell for the per-cell geometry (the shader looks them up). Values a block does not have are NaN.
   New selectors (e.g. tensor eigenvalues, a time step) only need to change this step.
2. Per-view coloring (`View::colors`) overrides `SceneObject::color` for that view. `Scene::sync_views()`
   caches one GPU scalar buffer per distinct active `(association, field, component, complex_part)` on
   `GeometrySet::scalar_cache` (bound as vertex binding 1 on `GpuMesh`) and `CellSet::scalar_cache`
   (`GpuCells::ScalarSet` descriptor set), evicting unused entries and re-uploading only when the values
   change (not for a new range or color map). Multiple viewports can therefore color the same mesh by
   different arrays in the same frame, in both boundary and exploded modes.
3. `surface.frag` maps the interpolated value (smooth for point data, "interpolate scalars before
   mapping") through the range (push constants) into the color map lookup texture.
4. Color maps (`render/color_map.cpp`: Cool to Warm, Viridis, Inferno, Blue to Red Rainbow, Jet,
   Grayscale) are control points interpolated in RGB; all presets are baked into one texture
   (`ColorMapTexture`, one row per map plus a NaN texel). A new preset is one entry in the list; the
   combos, legend and texture pick it up.

Data ranges (per component and magnitude, NaN / inf counted separately) are computed once at import
(`scene/field_values.hpp`) and shown in the Properties panel for point and cell data.

### Complex (time-harmonic) fields and orientation

Complex arrays (frequency domain results, e.g. from mesh_bem) are stored in VTU / Exodus II as
`<name>_real` / `<name>_imag` pairs; the loader merges them back into one complex array (files and
every time step), so they show up once, with the part combo (Abs, Real, Imag, Phase).

*Animate one period* (Properties > Coloring, next to the steps per period; `--harmonic n`) plays
them as a time series: `HarmonicSeriesReader` (`scene/harmonic_series.*`) is an in-memory
`TimeSeriesReader` whose step k is `proc::harmonic_time_step()`, u(t) = Re(u exp(i omega t)) at
t = k / (n f), so the ordinary timeline (play, loop, fps, scrubbing, step cache) drives it. The
color range is fixed over the whole period (`proc::field_range_over_phases()`), the frequency comes
from the field data `frequency` or `mesh_bem_frequency` (else t is in periods). *Show complex
amplitudes* goes back to the complex arrays.

*Tint back faces* (Settings > Display; `--back-faces`) colors surface faces seen from behind
magenta (`gl_FrontFacing` in `surface.frag`): on a closed surface with outward normals none is
visible from outside, so tinted faces are flipped cells, the usual input error of boundary meshes.
Faces of volume cells are oriented outward from their cell (the boundary of a volume mesh, and every
cell face in the exploded view), so they show the tint only where they are seen from inside; the
exploded view keeps the winding of flat cells (surface meshes). Inverted volume cells are not
detected this way (that needs their reference orientation).
Domains (`dom_minus` / `dom_plus`) are colored like any cell data array.

Planned: tensors, log scale, custom color maps; phase animation in the shader (today each step is
computed on the CPU, a few ms for 100k values).

## Time series

Multi-step **Exodus II** (`.e`, `.exo`, `.ex2`, `.g`, `.gen`, `.exodus`) and **ParaView PVD** (`.pvd`)
files open with a streaming `mesh_io::TimeSeriesReader` kept on the `SceneObject`. Only step 0 is read
at import; switching steps reads just the requested step's fields (`apply_time_step()`) without
rebuilding the surface mesh, per-cell buffers, or BVH.

* **Playback bar**: appears under the top-left viewport toolbar whenever the selected (or only) mesh has
  multiple time steps — First / Prev / Play-Pause / Next / Last buttons, step scrubber with timestamp,
  FPS selector, loop toggle, and *Lock range* (keeps the color map min/max fixed across steps).
* **Shortcuts**: `Space` plays/pauses, `Left` / `Right` (or `[` / `]`) steps backward / forward.
* **Downstream pipeline**: changing the time step bumps the mesh's `data_version`, so attached filters
  (such as `Gradient` and `Glyphs`) automatically re-run on the new step in the background.

## Id labels

Four independent levels, toggled in the toolbar (*IDs: `N` `E` `F` `C`*), in Settings > Id Labels,
or with viewport keys: **nodes** (`N`), **edges** (`E`), **faces** (`G`), and **cells / elements** (`C`).
Every label has a distinct shape and theme accent color:

| Level | Shape | Color |
|-------|-------|-------|
| node  | id inside a filled circle at the node | yellow (alert accent, like node points) |
| edge  | id in a box at the edge midpoint, with pointer tips aligned along the edge (upright text) or screen-aligned | green (value accent) |
| face  | id at the face center (dark outline or optional box via *Face id background*) | cyan (action accent) |
| cell  | id in a pill badge at the element centroid | magenta / purple |

Node IDs are point indices; edge, face, and element IDs come from `proc::MeshTopology` (built lazily
in the background when needed). Entities present in the file get a solid outline; induced entities get
a dimmer style.

**Scopes** (*Settings > Id Labels > Show*):

* **Selection + Hover** (default): labels the currently selected cells/blocks and whatever lies under the
  mouse cursor. A single CPU ray pick (`RayPicker`) runs on mouse hover, costing < 0.1 ms even on large
  meshes. A toggle right in the toolbar (**Hover: Face** / **Hover: Element**) switches between:
  * **Surface face**: labels only the hovered boundary triangle/quad (its nodes, edges, face ID, and
    owning cell ID), drawing its wireframe outline on top.
  * **Whole element**: labels the entire owning 3D element (e.g. all 4 nodes, 6 edges, 4 faces, and cell
    ID of a tetrahedron), drawing surface edges solid and interior edges dashed, with interior labels
    slightly dimmed so surface vs interior entities are immediately clear.
  * **Inspector HUD card**: bottom-left overlay listing the hovered or selected element type, ID,
    block/cell index, hit surface face, and all owning face/edge/node IDs.
* **Selection only**: labels only selected cells/blocks; zero work on mouse movement.
* **Everywhere (zoomed in)**: camera-only mode (completely cached while moving the mouse) that projects
  faces in view whose projected span is large enough for readable labels, checks occlusion via parallel
  chunked ray tests, and fills the viewport up to *Max labels*.

When several labels belong to a small hovered or selected element, radial callout nudging pushes
overlapping boxes outward from the element/face center with thin leader lines back to their true anchor
positions, so every ID remains readable without zooming all the way in.

The labels use the UI font (Ioskeley Mono, `res/`) through their own font entry (`label_font_file` in
`ui/imgui_layer.cpp`), so a pixel font can be swapped in; ImGui rasterizes it at any size.

## Dense meshes zoomed out

Edges shorter than *Settings > Hide edges below* (default 4 px) fade out and are clipped away
(`shaders/edge_fade.glsl`: both ends of an edge compute its screen length, so an edge disappears as a
whole and costs no rasterization). Edges of 1-3 px already cover the surface, so a 1 px limit would
hardly help. Off while the surface is hidden (then the edges are all there is). Nodes do the same
below *Hide nodes below*.

## Transparent surfaces

Settings > Style > Opacity below 1 makes all surfaces transparent, so inner surfaces (cavities) show
through. Transparent surfaces use a second surface pipeline with alpha blending and depth test but no
depth writes, so every layer is visible; they are drawn after the opaque edges / nodes, so each surface
layer in front of an edge dims it (a useful depth cue). The layers are not sorted: with one solid color
the result does not depend on the draw order; with lighting or a color map, overlapping layers can blend
in a slightly order-dependent way (order-independent transparency, e.g. weighted blended OIT, would fix
that). Picking still hits the nearest surface.

## Performance notes

History, measured on a generated mesh of 1.3 M tetrahedra (2 cores). Use `--benchmark <frames>`
to profile CPU frame phases and GPU render passes on any mesh.

| Step | before | now |
|------|-------:|----:|
| outer surface (boundary faces, edges, render arrays) | 2.1 s | 0.3 s |
| exploded geometry (5.2 M triangles) | 5.9 s | 1.7 s (now: vertex pulling, see below) |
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

The exploded view stores nothing per face (vertex pulling, see "Exploded view"): ~80 MB on the GPU
for 2.5 M tets instead of 2.5 GB.

## Pipeline (filters)

Data objects and filters form an explicit, bipartite graph (unlike ParaView, where a filter and its
output are one item and the input is only implied by the tree position):

```
heart.vtu ──► [Gradient 1] ──► Gradient 1/mesh ──► [Glyphs 1] ──► Glyphs 1/glyphs
 (data)         (filter)          (data)              (filter)        (data)
```

* **Data objects** can be shown, selected and fed into filters: meshes (`SceneObject`) and glyph sets
  (`GlyphObject`). Derived ones know their `producer` and are named `<filter>/<port>`.
* **Filters** (`pipeline/filter.hpp`) declare typed input / output ports. The Properties panel of a
  filter lists its inputs (each re-connectable to any data object of the right kind, no cycles), its
  outputs (click to select) and its parameters. In the Scene panel a filter row shows `<- input`, and
  its outputs hang below it.
* **Execution**: filters run on worker threads. Every data object has a version; a filter re-runs when
  a parameter changes or an input version changes, so edits propagate downstream. A filter waits
  while an upstream filter is still running. Re-runs replace the output data under the same id, so
  display settings, selection and downstream connections survive.
* **Removing** something removes everything depending on it (the context menu says how much).
* Filters that only add data arrays (Gradient) reuse the input's surface / per-cell geometry and BVH
  (`prepare_same_topology()`), and hide their input on the first run (same geometry, z-fighting).
* Algorithms live in mesh_proc (`core/filters/`, no UI / GPU), the viewer filters only wrap them, so
  a scripting layer can later drive the same functions or set filter parameters by name.

**Glyphs** (`proc::sample_glyphs()`, `glyph.vert`): arrows instanced on the GPU (one shared arrow
mesh, one instance per glyph), so size / thickness / coloring are display settings that need no
re-run. Compared to ParaView:
* Thinning: *even spacing* (default) keeps about N glyphs evenly distributed in space (one per cube
  of a uniform grid whose size is found by bisection; the anchor closest to the cube center wins), so
  dense regions do not clutter and the result is stable. *Every n-th* and *all* are available too.
* Automatic size: the longest arrow spans about one glyph spacing (no overlaps) without tuning a
  scale factor first.
* Constant shaft thickness: the length follows |v|, the thickness does not, so short arrows stay
  readable instead of turning into needles (very short ones get thinner instead of becoming stubs).
* Lit, closed arrows with a highlight; colored by |v| with the color maps; on the outer surface only
  (default) or at all nodes / cell centers.

## Extending

* **New filter**: implement the algorithm in mesh_proc (`core/filters/`), wrap it in a `Filter` in
  its own file (`pipeline/<name>_filter.cpp`: ports, parameters + UI, `check()`, `make_job()`),
  declare its factory in `pipeline/filters.hpp` and add it to `filter_types()`
  (`pipeline/filter_registry.cpp`). It appears in the Scene panel's *Add filter* menu. A new output kind needs a
  `DataKind`, a data object type in the scene and a case in `Scene::apply_outputs()`.
* **New geometry type** (grid, clipping plane, ...): vertex format in `render/vertex_formats.hpp`,
  shaders in `shaders/`, a `Pipeline` in `ViewportRenderer`'s constructor, draw calls in `record()`.
* **New file format**: implement it in mesh_io and register it in `register_mesh_formats()`
  (`scene/mesh_loader.cpp`); the open dialog lists all registered readers automatically.
* **New color map / data selector**: see "Coloring by point / cell data".

## Not supported yet

Higher-order elements (skipped while reading, with a warning), polyhedra, picking of edges / nodes,
hover highlight. Polygons are read as triangles (mesh_io), so in the exploded
view they come apart into their triangles.

### Todo

* **Node data of the selection**: show the node data of the selected element, grouped by the picked
  face (the 2D convex hull element) and the volume element. Open question: how rendered triangles
  map back to the original face types (a wedge has 2 quads): keep quads as quads in the selection or
  split them into triangles?
* **Rectangle selection**: right mouse drag (currently unused) spans a 2D rectangle and selects the
  contained nodes / cells.
* **Glyph UI**: rethink it, it feels unnatural. Showing a vector field as arrows takes a right click
  on the mesh in the Scene panel, *Add filter > Glyphs*, selecting the filter row and picking the field in
  Properties: the pipeline's mechanics instead of "show this field as arrows". Ideas: an *Arrows* choice
  where a vector field is picked for coloring, or a per-object *Show vectors* control that creates the
  filter behind the scenes (see [TODO.md](../TODO.md)).
* **Pipeline**: more filters (divergence, curl, normals, basis functions + their scaling vectors),
  multi-input filters, a *Filters* main menu, glyph shapes other than arrows, mesh
  outputs that share the input mesh instead of copying it (memory), picking of glyphs, scripting.
* **Publication screenshots**: export publication-ready images for Typst / LaTeX (builds on the
  `--screenshot` / F12 readback): chosen resolution / DPI independent of the window (offscreen
  render at e.g. 4x), transparent or white background, vector-friendly options (PDF / SVG for
  legends and axes, or a separate legend image), light theme colors, consistent camera presets.

### Todo: field data

Field data (VTK `FieldData`: arrays of the whole dataset, any tuple count, not tied to points / cells)
is plotted with ImPlot under *Properties > Field data* (`field_data_plot()` in `ui/properties_panel.cpp`).
First version, still to do:

* UX decision: with *Overlay same shape* on (the default) every array of the same shape is drawn, so
  switching between `ecg_init` / `ecg_final` / `ecg_gt` changes nothing visible. Options: make the
  overlay opt-in, or emphasize the selected array and fade the others.
* Meaning of the axes is unknown (e.g. 65 tuples x 31 components: time samples x leads?); *Transpose*
  is a workaround. Link a time axis to the viewer's timeline when appropriate.
* Arrays are converted to double every frame; cache them per object.
* Own panel / window instead of the properties panel (bigger plot), component selection by name / list
  instead of a slider, export (CSV / image).
