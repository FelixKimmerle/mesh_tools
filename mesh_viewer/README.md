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
| `Shift` + wheel | in the parallax view and in stereo: move the scene out of the display or into it, as large as it is |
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
| `S` / `Shift+S` | stereo: a picture for each eye, for glasses with colored lenses / swap left and right (see Stereo) |
| `V` / `Shift+V` | the VR headset / what the monitor shows meanwhile: right eye, left eye, both, spectator, off (see VR) |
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
| `app/`      | `Application` (owns all subsystems, main loop), `ParallaxMode` (parallax view: connects tracking, displays, UI and rendering) with `OutputWindow` (window on another display), `StereoMode` (stereo: settings, the eyes' place, what each view records), `HeadsetMode` (VR: connects the headset, the hands, UI and rendering) with `HeadsetTools` (menu, labels and hints in the room), `HeadsetProps` (floor, hands, the person) and `HeadsetSpectator` (the window's cameras meanwhile), logging setup, log channels, `Benchmark` (`--benchmark`) |
| `platform/` | `Window` (SDL init, window, event pump), connected displays and their size in mm (EDID), executable / resource paths, `GpuLoadOfOthers` (GPU time of other programs) |
| `vulkan/`   | `VulkanContext` (instance, device, queue, uploads, `release_later()` for what the GPU may still use), `Swapchain`, `Buffer`, `Image`, `ShaderModule`, `Pipeline` + `PipelineBuilder`, `RenderTarget` (offscreen MSAA target shown as an ImGui image), `SampledImageSet` (one sampled image as a descriptor set), `GpuTimer` (GPU time per pass, timestamp queries) |
| `render/`   | `Camera`, Vulkan vertex layouts + push constants, `FaceGeometry` (CPU view of the drawn faces: picking, labels) with `MeshGeometry` (explicit triangles) and `PerCellGeometry` (exploded view, nothing stored per face), `GpuMesh` / `GpuCells` (vertex pulling) / `GpuGlyphs`, `DisplaySurface` (compact copy of the surface for drawing), `ChunkCuller` (what does not show is not drawn) and `SurfaceOrder` (transparent surfaces from far to near), `ViewportRenderer` with `SelectionRenderer` (highlight), `GlyphRenderer` and `RoomRenderer` (pictures in the scene and the narrowed view, VR), `EyePicture` (a picture for the headset, with less work around the middle) with `PictureHistory` (anti-aliasing over several pictures), `StereoPicture` (two pictures in one for colored glasses) with `stereo::Mix` (`anaglyph`: which light of the two goes where), `ColorMap` presets + `ColorMapTexture` (GPU lookup table), `RenderSettings`, PNG writer (screenshots) |
| `tracking/` | Where the viewers' eyes are, from camera images (library `mesh_viewer_tracking`, no Vulkan or UI, always optimized): `CameraSource` (V4L2, SDL on Windows, recordings), `Network` (runs the two small face networks, AVX2 / SSE2), `FaceModels` (face detector and landmarks: `models/face_models.bin`, built into the executable), head pose, `HeadTracker` (several people, ids), `TrackingService` (its thread) |
| `immersive/parallax/` | The geometry of the parallax view: `room` (displays, camera and eyes in one frame; eye -> `WindowView` of a camera), `EyeFilter` (Kalman filter, prediction), `ParallaxController` (whose eyes each display follows), settings and their file, the grid box |
| `immersive/stereo/` | Stereo: `choose_eyes()` (how far apart the eyes are in the scene, and where the screen is in it), `eye_of()`, `common_picture()` (a headset's two pictures as one on the monitor), settings, the calibration of each display, and their file |
| `immersive/headset/` | VR: `HeadsetRuntime` / `HeadsetSession` (all of OpenXR: finding the headset, its pictures, poses and buttons), `HeadsetConnection` (looks for it, notices when it is gone and why, tries again), `Placement` (where the scene stands in the room, eye -> `Frustum`), `SceneHands` (holding, flying, scaling, clicks, undo; plain math on poses, no OpenXR), `RoomPanel` (a menu in the room as a mouse surface for the hands), `panel_view()` (the part of the view with the menu, for a sharp picture of its own), `make_probe()` (what a hand touches or points at), `PicturePace` (the automatic resolution), `PictureTimes` (how long the last pictures took), settings and their file |
| `scene/`    | `Scene` (+ the pipeline scheduling in `scene_pipeline.cpp`), `SceneObject` (a mesh), `GlyphObject`, `PreparedMesh`, `MeshInfo` (sizes, blocks, data ranges), `Selection` + click rules, mesh loading via mesh_io, background jobs with progress (`JobProgress`), `MeshFolder` (the list to open meshes from in VR), `MeshArrows` (arrows on a mesh without knowing about filters, for VR), coloring (`ColorBy`, `vertex_scalars()`, `mesh_scalars()`) |
| `pipeline/` | `Filter` interface (typed ports, parameters + UI, background job), `FilterNode`; one file per filter (`gradient_filter.cpp`, `glyph_filter.cpp`), their registry (`filter_registry.cpp`) and shared parameter widgets (`filter_ui.hpp`) |
| `labels/`   | Id labels (`compute_id_labels()`): Selection + Hover (surface face vs whole 3D element with hover wireframe and inspector card), Selection only, and camera-only zoomed-in Everywhere; radial callout nudging with leader lines, oriented-box collision avoidance, and zero-allocation cache check (`IdLabelCache`). `screen_geometry.*`: centroids and rotated-box overlap. `compute_spatial_labels()`: labels with a place in space, for VR |
| `picking/`  | `Picker` interface, `RayPicker` (CPU ray tracing), `GpuPicker` (ID buffer), `visible_depths()` (how near and far what a view shows is) |
| `offscreen/`| `OffscreenRenderer`: a scene and a `View` (camera + settings) rendered into an image without a window, overlays (legends) included, through the app's ImGui path (`ImageFrame`: offscreen color image + readback); `settle()` |
| `python/`   | the Python package `mesh_viewer` (`_core` nanobind module + `mesh_viewer/__init__.py`), its tests in `python/tests` |
| `test/`     | `mesh_viewer_test`: offscreen rendering without a display; VR with a headset that is only pretended (`FakeHeadset`: a strict OpenXR runtime inside the test program, which never touches a real one); how long its pictures take: `mesh_viewer_test --vr-benchmark` |
| `ui/`       | `ImGuiLayer` (context + backends, fonts, DPI), theme, main menu + file dialog, dock layout, scene / properties / settings / log panels, pipeline pages of the properties panel, field data plot (ImPlot), viewport panel (overlays, axis triad), parallax panel + camera picture, stereo panel (with the calibration), VR panel, the menu inside VR (`headset_menu`) and `Canvas` (an image drawn with ImGui, for things in the scene), coloring controls + color legends, shared widgets |
| `shaders/`  | GLSL (`display_surface`, `surface` (with a gap), `edge`, `line` (thin lines that do not shimmer while they move), `node`, `glyph`, `pick`, `highlight`, `mask`, `outline`, `fullscreen`, `picture`, `tunnel`, `eye_picture`, `picture_history`, `anaglyph`, `anaglyph_test` (pictures for the calibration); `cell_*`: the same by vertex pulling), shared parts as includes (`draw_push.glsl` push constants, `to_picture.glsl` model to clip space, `cells.glsl` vertex pulling, `edge_fade.glsl`, `lighting.glsl`, `node_sprite.glsl`, `block_palette.glsl`), compiled to SPIR-V next to the executable (every shader depends on all `.glsl` includes) |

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

`P` turns the 3D view into a window: a webcam at the display follows your eyes, and the scene is drawn for where they
are, so you look around the objects by moving your head. Off by default; the camera is only open while it is on, and
no picture is saved or leaves the program.

**[How to use it](../docs/immersive.md#parallax-view)**: set-up, settings, several displays, problems.

Two small networks (a face detector and one for face landmarks, 1.3 MB, built into the viewer) find the faces, the
known shape of a face gives the head's position in mm, and a filter smooths it and predicts it over the delay of
camera and display. This takes a few milliseconds of one CPU core per image, no GPU. The camera's lens distortion is
ignored. Without glasses, a normal display shows both eyes the same picture, so the depth comes from motion only.

## Stereo

`S` draws the scene for each eye and puts both pictures into one, in the two colors of cheap 3D glasses (red / cyan,
green / magenta, or others): everybody who wears them sees it in depth. Off by default.

**[How to use it](../docs/immersive.md#stereo)**: settings, calibration, together with VR and the parallax view.

**The eyes** (`immersive/stereo/stereo_eyes`) look in parallel, with their pictures shifted so that they agree at the
depth of the screen; eyes turned towards each other would see the corners at different heights. How near and far the
visible things are comes from a few rays into the scene (`visible_depths()`), a bit of it trimmed at both ends. The
screen goes where 30 % of the depth is in front of it. The eyes are 63 mm apart in the scale of the picture, or closer,
so that the pictures of the nearest and the farthest thing differ by at most 2.5 % of the width. `Shift` + wheel only
shifts the two pictures against each other (`choose_convergence()`): the scene moves out of the screen or into it, as
large and as deep as it was. When a part comes into view or leaves it, this glides (`SteadyDepths`); a zoom counts at
once, so the screen stays where it is in the scene.
The field of view is a setting of its own: the camera moves with it, so that the middle of the picture keeps its size
(`Camera::set_field_of_view()`). In the parallax view, the screen is the real display and the eyes are where the camera
sees them, along the tilt of the head.

**The colors** (`render/anaglyph`): each eye should see its own picture as closely as three colored lights behind a lens
allow (least squares, after [E. Dubois](https://www.site.uottawa.ca/~edubois/anaglyph)). His matrices for red / cyan
and green / magenta are split here into the eye's own picture and what leaks through the lens from the other one, so that
the leak can be set for the glasses and the display at hand. This part is taken away again by inverting the leak, in
linear light. Everything ends as two 3 x 3 matrices, an offset and an exponent (`stereo::Mix`), the same on the CPU (color
legends, tests) and in the shader. Neutral gray stays neutral.

**With VR**, *Both eyes* takes the two pictures of the headset (`common_picture()`: the part that both show, shifted to
agree at the scene's depth), without drawing anything again; the other views of the monitor get a second eye.

It costs a second picture of the scene on the GPU.

## VR

`V` puts the scene into your room: put on a headset, walk around the mesh, look inside, take it in your hands. Off by
default; nothing of it runs, and no headset is looked for, until then. It works with every headset that has an OpenXR
runtime with Vulkan: WiVRn, Monado or SteamVR on Linux, Meta Horizon Link or SteamVR on Windows.

**[How to use it](../docs/immersive.md#vr)**: what to install on Linux and Windows, controllers, the menu in the room,
problems.

Nothing else is needed to build it: OpenXR's loader is fetched and linked statically; `./nobcpp --no-vr` leaves it
out (`V` then says so). The viewer looks for the headset every two seconds and says in the *VR* panel what is missing,
also when the connection is lost in between. After three errors in a row it switches VR off and says why. The window
is drawn with every second picture of the headset, which always goes first.

`PicturePace` moves the resolution (the setting itself, unless the user has set it), up to 150 %, so that the GPU needs
the share of the time that *GPU budget* says (85 % normally), for the headset and the window together. Only a part of the
images is drawn, so it can change at any time without allocating anything. The first time that more than 100 % is
possible, larger images are made, once.

**The headset gets at most 100 %**, the size its software recommends. Above it, `EyePicture` averages the pixels in its
last step (0.17 to 0.28 ms per eye on an RX 9070 XT instead of 0.07). At first it got all of them, and on a Quest 2 with
WiVRn small colored blocks popped up at 150 % and 120 pictures per second, but only while the menu was closed. With the
menu there are several layers, which WiVRn puts together in an image of 100 % first. Without it, WiVRn takes the picture
as it is. Its video has the same size either way (1152 x 1216 per eye), but its app in the headset unpacks it to the
size of the picture: 2.4 billion pixels per second instead of 1.1. The video itself is not worse with larger pictures
(measured with the same encoder and bit rate).

With *Calm lines: over time*, 150 % looks the same as 100 % then: flicker 3.0 and 3.0, contrast of details 37 and 39
(torus and sphere with lines, a head that turns slowly). With the filter alone, the flicker goes from 5.1 to 4.4 and the
contrast from 29 to 34, and with transparent surfaces about as much.

The runtime warps and encodes on the same GPU. With WiVRn, a laptop's graphics chip is busy with that for 40 % of the
time. Once both do not fit one after the other, they run at the same time and slow each other down: with a few more
pixels, a picture takes 100 % of the time instead of 60 %. A controller that takes this for the price of the pixels goes
up and down every second. So:

* On Linux, `GpuLoadOfOthers` tells how long the GPU works for the runtime. If that and the pictures need more than 120 %
  of the time together, it is crowded, and the resolution goes down to what the runtime leaves: the least that it needed
  in the last seconds, because it takes longer while it is crowded. That holds for 14 s at first, and longer each time it
  turns out to be the same again.
* Elsewhere, a change of the resolution shows it: if the time grew by much more than the pixels did, and shrank by much
  more afterwards, it was crowded, and the resolution stays below that, for as long.
* It goes up in small steps (12 % more time each) once half of the time is used, and down in one.
* If pictures are late while the GPU is about as busy as it may be, the share goes down as well, by 4 % first and by more
  if that was not enough. It comes back 3 % after every 150 pictures of which none was late, to just below what failed,
  for about a minute. What is late while the GPU has less to do was something else, and changes nothing; and if even 50 %
  does not help, it was not the drawing either, and the budget is used again.

`HeadsetSession::set_rate()` asks for a picture rate with `XR_FB_display_refresh_rate` (WiVRn, not all others). Displays
only know a few rates, and pictures come evenly only if each one is shown equally often. So there are the rates of the
displays and halves of them, for which every second picture is not drawn: the runtime gets the last one again, with the
pose it was drawn for, and still fits it to the head (`picture_rates.hpp`). Displays slower than 70 Hz flicker, so those
rates are not used, although a Quest 2 has 60 Hz: 60 pictures are every second one of 120.

`PictureTimes` keeps the last ten seconds for the plot in the menu and counts the late ones. A picture is late if its
display time (`predictedDisplayTime`) is more than one and a half periods after that of the one before. What happens
after a picture was handed over (encoding, network, decoding) is not visible through OpenXR. On Linux, `GpuLoadOfOthers`
reads at least how long the GPU works for the runtime, from what the drivers write into `/proc/<pid>/fdinfo`.

Not there yet: a cutting plane in the hand, values at a point, teleporting, passthrough, hand and body tracking.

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
            [--parallax] [--camera source] [--eye x,y,z] [--stereo [red-cyan|green-magenta]] [--vr]
            [--vr-monitor right|left|both|scene|off] [--screenshot-delay s] [mesh files...]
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
parallax view, `--camera` with this camera or recording, `--eye` for a fixed eye position. `--stereo`
starts in stereo, for these glasses or those chosen last. `--vr`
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

The model matrices of what is drawn and the eye are doubles, and the vertex shaders subtract the eye from a position
before anything else (`Frustum::to_picture()`, `shaders/to_picture.glsl`). With the eye's place inside a float matrix,
everything near somebody who stands in a mesh enlarged to a few kilometers would jump by several pixels with every
movement of their head, the controllers and the menu in their hands too.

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

1. `ColorBy` (`scene/coloring.hpp`) says what is shown. `display_scalars()` (`vertex_scalars()` for the
   surface with a gap) turns it into one float per boundary vertex: point data through the vertex's mesh node (`MeshGeometry::surface_vertex_node`),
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
exploded view keeps the winding of surface cells. Inverted volume cells are not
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

In a headset, both pictures use the size as seen from between the eyes (`RoomItems::between_eyes`). An element on a wall
beside the viewer can look several times as large to one eye as to the other: its edges would show for only one of them,
which flickers. This size is an angle, so turning the head does not change it either.

## Transparent surfaces

Settings > Style > Opacity below 1 makes all surfaces transparent, so inner surfaces (cavities) show
through. Transparent surfaces use a second surface pipeline with alpha blending and depth test but no
depth writes, so every layer is visible; they are drawn after the opaque edges / nodes, so each surface
layer in front of an edge dims it (a useful depth cue). Picking still hits the nearest surface.

What is behind has to be drawn first. `SurfaceOrder` (`render/surface_order.*`) sorts the triangles of all objects by
the distance of their centers from the eye and writes them into an index buffer; the vertices stay as they are. Exploded
cells are sorted as a whole, each with its back faces first. The distance does not change when the viewer only looks
around, and one order does for both eyes in VR. Sorting runs in the background (1 to 6 ms for the meshes in `res/`):
VR never waits for it and draws the last order meanwhile, a window waits up to 8 ms, images as long as it takes. At
opacity 1 none of this happens.

Triangles of very different size that nearly touch can still be in the wrong order (up to a few percent of the
overlapping pairs in `res/stuttgart.vtu`, none in regular meshes), and so can triangles that cross each other. Above 16
million triangles nothing is sorted.

## Light

On the monitor the light comes from the camera (a headlight): what faces the viewer is bright. In VR the head never
stands still, and everything would change its brightness with it. There the light has a fixed place in the room, over the
viewer's shoulder when the scene is put in front of them (`Light::in_room`, `shaders/lighting.glsl`), and sides that are
turned away from it get darker but keep their shape.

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

### Drawing large meshes

VR draws everything twice, 90 times per second. On a graphics chip that shares the memory of the computer, reading
the corners of the triangles used to take most of the time. So:

* `DisplaySurface`: neighboring triangles share their corners although normals, colors and cell values are flat. These
  belong to the triangle's first corner (Vulkan's provoking vertex), and the triangles are turned so that hardly any
  corner is needed twice: about one per triangle, 16 bytes each, instead of three large ones. 16-bit indices.
* `DrawChunk`: triangles, edges, nodes and exploded cells are sorted along a space-filling curve and drawn in chunks of
  about 1000. `ChunkCuller` leaves out chunks beside the picture, those that face away on a closed surface (nobody can
  see the back; checked once per mesh, `is_closed_surface()`), and edges that would have faded away anyway. The picture
  is the same to the pixel, which `draw_chunks_test.cpp` checks.
* Of an opaque surface the nearest chunks are drawn first, so what is behind them is not shaded. This matters inside of a
  mesh, where many layers are behind each other: 28.6 ms before, 20.3 ms now in the heart below (4x anti-aliasing).
* Time steps: the next one is read in the background (`TimeSeriesState::next`), its values are written directly into
  memory that the GPU reads, and old buffers are freed when the GPU is done with them (`release_later()`). Nothing
  waits for the GPU while a series plays.

Milliseconds per picture on a laptop (Ryzen 7 PRO 5850U, its Vega 8 graphics), both eyes with 2200 x 2420 pixels, no
anti-aliasing, a pretended headset (`mesh_viewer_test --vr-benchmark`); 90 Hz leave 11.1 ms, and the headset's software
needs a part of them:

| Scene | before | now |
|-------|-------:|----:|
| sphere, 1.3 M triangles, with edges | 15.9 | 2.3 |
| the same, exploded | 17.2 | 5.9 |
| heart, 2.5 M tetrahedra (344 k triangles outside), with edges | 12.3 | 4.2 |
| the same, exploded (10 M triangles) | 130 | 90 |
| heart with an animated field, 1 of 20 pictures takes longer than | 36 | 8.7 |

With 4x anti-aliasing of the whole picture, about 4 ms come on top, with 2x hardly less: averaging the samples is limited
by the memory.

**Less work around the middle** (`EyePicture`). A headset's lenses are sharp only straight ahead, and WiVRn encodes a video
with half as many pixels in each direction: all of them in the middle, further out every pixel of the video is the
average of 2 x 2 to 7 x 7 of the picture. That smooths it anyway. So 4x anti-aliasing is done only in the middle 40 %,
which is drawn into an image of its own; the whole view is drawn without it, leaving out what the middle covers; and one
pass puts both together, directly in the headset's image. *Save outside* (`--save-outside 0..1`) chooses how much: off
(all like the middle), up to 50 % (default) the middle shrinks from 75 to 45 % of the view and the rest has no
anti-aliasing, and from there to 100 % the middle shrinks to 34 % and the rest gets fewer pixels, half as many in each
direction at the end.

So that nobody sees where one ends and the other begins:

* The middle is where WiVRn has its own (`resting_gaze()`): around a point a meter away and 10 degrees below straight
  ahead. For near things that is the same place in both pictures.
* It is an ellipse, and fades into the rest over the outer 60 % of its radius. There are no edges and corners to see. The
  corners of its image are not drawn at all.
* Without anti-aliasing, a thin sloping line is a row of dashes that crawl along it when the head moves. Two reads
  between the pixels of the outer image average each one with its neighbors (`eye_picture.frag`), at no measurable cost.

Whole pictures with edges in ms, 2x anti-aliasing and *Calm lines: over time*, from outside and after *Go inside* (`--inside`), in brackets with
opacity 0.5 (`--opacity 0.5`):

| Scene | off: outside | inside | 50 %: outside | inside | 80 %: outside | inside |
|-------|--:|--:|--:|--:|--:|--:|
| `res/grid.vtu` (108 triangles) | 11.3 (6.0) | 13.6 (6.8) | 4.9 (3.6) | 5.7 (4.3) | 3.7 (2.7) | 4.0 (3.0) |
| `res/heart_coarse.vtu` (12 k) | 12.0 (7.5) | 16.7 (16.8) | 5.2 (5.1) | 8.7 (10.5) | 4.1 (4.1) | 5.7 (6.8) |
| `res/stuttgart.vtu` (59 k) | 12.6 (7.1) | 15.1 (14.3) | 6.1 (5.0) | 7.6 (9.1) | 4.9 (4.2) | 5.4 (6.4) |
| `res/everest.vtu` (320 k) | 12.8 (8.2) | 14.2 (10.4) | 6.6 (6.1) | 5.6 (6.0) | 5.5 (5.3) | 4.1 (4.4) |
| `res/heart.vtu` (344 k) | 14.4 (11.2) | 22.7 (37.9) | 9.2 (10.6) | 11.9 (24.3) | 8.1 (9.5) | 8.3 (16.6) |

Compared with a reference of 16 samples per pixel, after WiVRn's averaging, the errors with a middle of 40 % (about what
50 % does) are the same as those of *off* up to 18 degrees from the middle, where WiVRn is sharp, and larger from there
on, but no larger than those in the middle, where nothing is averaged. With a middle of 33 % and 70 % of the pixels in
each direction outside (about 80 %) they are up to 1.5 times as large as in the middle, 18 to 26 degrees from it. For a
headset whose software does not reduce the pixels, or if WiVRn is set to send more of them, *off* is better.

With 4x and the filter, an RX 9070 XT needs 0.3 to 0.7 ms for the same scenes with 50 %, and at most 1.4 with *off*
(inside of `res/heart.vtu`). There, *off*, 8x and a resolution of 150 % (3300 x 3630 per eye) take 2.7 to 6.2 ms.

**Calm lines.** A line of a mesh is about as thin as a pixel. When the head moves by a fraction of one, it is on one row
of pixels in this picture and between two in the next. That flickers, and more samples hardly help: measured over 24
pictures of a slowly turning, trembling head, the mean change from one to the next is 14.7 of 255 with 2x, 11.0 with 4x
and 9.5 with 16x (`heart_coarse.vtu`). So the pass that puts the picture together also filters the middle
(`calm_middle()`): an average that spreads a line over a bit more than a pixel, so that it looks the same wherever it
lands, minus a part of a wider one, which brings the contrast of fine details back. This is what the negative lobes of a
Lanczos filter do, here with eight reads. With a sharpness of 0.5 a third of the flicker is gone after the lenses and
the displays (modelled). It takes 0.1 ms with 50 % and 0.6 to 0.9 with *off*.

**Calm lines over time** (`PictureHistory`, the default; `--calm-lines off`, `filter`, `time`). A filter can only choose
between flicker and blur. The pictures before have the missing samples: each one is drawn shifted by another part of a
pixel, and 12 % of it are mixed into the result of the last ones (`picture_history.glsl`):

* A pixel is looked up where its place in the scene was in the last picture: from its depth and the poses of both. That
  follows the head and the scene in the hands exactly, without motion vectors.
* Colors that do not appear around the pixel now are not taken over, so nothing is left behind of what is gone.
* The hands, the menu, and a mesh that a hand holds move in their own way. They are drawn without the shift and are not
  mixed (alpha 0); the filter above takes care of them.
* What the many averages have made softer is sharpened again at the end.
* Transparent surfaces have no single depth: with them, the filter is used.

Compared with pictures of 128 samples per pixel, over 40 pictures of a head that turns, walks and trembles. A blur that
is always the same is not counted as an error (the best 5 x 5 kernel is fitted first); *details* is what is left of the
contrast of the finest structures:

| | `heart_coarse.vtu`: flicker | details | `stuttgart.vtu`: flicker | details |
|---|--:|--:|--:|--:|
| no anti-aliasing | 38.6 | 1.26 (dashes) | 25.6 | 1.17 (dashes) |
| 4x | 18.9 | 1.09 | 13.0 | 1.03 |
| 4x, filter | 10.1 | 0.53 | 6.8 | 0.51 |
| 2x, over time | 10.0 | 0.74 | 5.6 | 0.71 |

It takes about 1 ms of the laptop's graphics chip with *Save outside* at 50 %: whole pictures with 2x take 0.6 to 0.8 ms
longer than those with 4x and the filter. With one sample they are as fast, and flicker about a tenth more. With *off*
it works on the whole view, which takes this chip 6 ms. If the scene itself spins fast, a turn in six seconds, it is
sharper than the filter, but not calmer.

**Small meshes are not free either.** The two pictures have 10.6 million pixels, more than a 4K display, and most of the
work is done per pixel. Of the 3.5 ms that the graphics chip needs for `res/grid.vtu`, the headset's images alone take
1.4: they are shared with its software, so the driver cannot compress them. The headset's software then corrects the
lenses and encodes a video on the same chip, which this does not include.

**The view on the monitor** (`--window 1920x1080 --monitor scene`) is another picture, drawn after every second one of
the headset: 1.0 to 1.3 ms of the graphics chip in 1920 x 1080 for `everest.vtu`, up to 2.7 inside of
`heart_coarse.vtu`, whether it shows what an eye sees (without the trembling of the head, so not the headset's picture)
or the person in the scene. With *Off* this time is free.

**The menu is always sharp** (`panel_view()`, `--menu`). Small text is what suffers most from a low resolution. So the
menu is not in the pictures of the eyes, but in layers over them: rectangles that hang in the room (OpenXR: quad layers),
one for each eye, because what is in front of the menu, like a hand, is drawn into them, too. They have the pixels that
the headset can show there, whatever *Resolution* and *Save outside* say. The headset's software has to put the layers
together then; what that takes is not measured. (A second projection layer with only this part of the view works with
WiVRn, but Meta Horizon Link shows it distorted.) The hints beside the controllers are therefore in the pictures of the
eyes, and get larger instead when the resolution is low: 1.5 times at 60 %.

*Automatic resolution* helps where that is not enough (`--auto --hz 72 --budget 0.85`). What could still be gained: the
corners of the headset's pictures, which nobody can see through the lenses (OpenXR has a mask for them), and simplified
meshes.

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
