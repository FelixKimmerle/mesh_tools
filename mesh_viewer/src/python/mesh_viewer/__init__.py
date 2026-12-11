"""mesh_viewer: look at meshes from Python and notebooks.

A Figure holds meshes (mesh_io.Mesh objects or files) and one view of them; it renders
offscreen into images (no window or display needed) with the look of the mesh_viewer app,
color legends included. In a notebook a Figure shows itself as its image.

    import mesh_io, mesh_viewer as mv

    fig = mv.Figure(size=(800, 500))
    heart = fig.add(mesh_io.read("heart.vtu"), color="pressure", cmap="viridis")
    fig.explode = 0.3
    fig.camera(view="iso", focus=heart.cells([12, 40]), zoom=1.5)
    fig.highlight(heart.cells([12, 40]))
    fig                      # notebook: the image
    img = fig.render()       # NumPy (h, w, 4) uint8
    fig.save("heart.png")

Design and what comes next (interactive window, several views, highlights of nodes / edges):
docs/python_viewer.md.
"""
from __future__ import annotations

import math as _math
import os as _os
from typing import Any, Sequence

import numpy as _np

from . import _core

_core._set_data_dir(_os.path.dirname(_os.path.abspath(__file__)))

from ._core import Cells, GlyphsObject, MarksObject, MeshObject, color_maps, set_log_level  # noqa: E402

__all__ = ["Figure", "View", "MeshObject", "GlyphsObject", "MarksObject", "Cells", "color_maps", "set_log_level", "set_backend",
           "get_backend"]

# How figures are shown: a deliberate choice, never guessed from the environment.
_backends = ("static", "interactive")
_backend = "static"


def devices() -> list[dict[str, Any]]:
    """The Vulkan devices that can render: index, name, type ('discrete', 'integrated', 'virtual',
    'cpu'), vulkan (version) and can_draw.

    Empty without a Vulkan driver: then install one (``mesh_viewer.vulkan_install_hint()``), e.g.
    Mesa's lavapipe for rendering on the CPU on a server.
    """
    return list(_core._devices())


def set_device(device: int | str | None) -> None:
    """Chooses the Vulkan device, before the first image or window.

    ``device``: an index of devices(), or a case-insensitive part of a device name (``"nvidia"``,
    ``"llvmpipe"`` for the CPU); None: automatic (a discrete GPU, then integrated, then the CPU).
    The environment variable MESH_VIEWER_DEVICE does the same without code.
    """
    _core._set_device("" if device is None else str(device))


def vulkan_install_hint() -> str:
    """What to install for rendering on this platform (a GPU driver, or lavapipe for the CPU)."""
    return str(_core._vulkan_install_hint())


def set_backend(name: str) -> None:
    """How ``Figure.show()`` shows figures (like matplotlib's backends, but always chosen explicitly).

    'static' (default): as an image (offscreen; in a notebook: in the cell's output).
    'interactive': in a native window, the 3D view alone with a button for the full app (panels,
    filters, settings); ``show()`` blocks until the window is closed, and the camera, selection
    and settings changed there stay in the figure. Needs a display and a Vulkan driver that can
    present. A figure in a notebook cell's output is always its image.
    """
    global _backend
    if name not in _backends:
        raise ValueError(f"backend: one of {_backends}")
    _backend = name


def get_backend() -> str:
    """The backend chosen with set_backend(): 'static' or 'interactive'."""
    return _backend


_view_settings = ("legend", "edges", "nodes", "surface", "lighting", "back_faces", "explode", "opacity",
                  "background", "surface_color", "edge_color", "highlight_color")


def _setting(name, value):
    if name.endswith("color") or name == "background":
        return _rgba(value)
    if name == "legend" and value is None:
        return "none"
    return value


class View:
    """One view of a Figure (``fig[0]``, ``fig[0, 1]``): its camera, display settings (the same
    attributes as Figure's) and which of the figure's meshes it shows."""

    def __init__(self, core_view):
        object.__setattr__(self, "_view", core_view)

    def __getattr__(self, name):
        if name in _view_settings:
            return getattr(self._view, name)
        raise AttributeError(name)

    def __setattr__(self, name, value):
        if name not in _view_settings:
            raise AttributeError(f"View: unknown setting '{name}'")
        setattr(self._view, name, _setting(name, value))

    def camera(self, view: str | None = None, *, direction: Sequence[float] | None = None,
               up: Sequence[float] | None = None, focus: Any = None,
               zoom: float | None = None) -> dict[str, Any] | None:
        """Like Figure.camera(), for this view only."""
        if view is None and direction is None and up is None and focus is None and zoom is None:
            return self._view.camera_state()
        self._view.camera(view, direction, up, focus, zoom)
        return None

    def show(self, *meshes: Any) -> None:
        """Shows these meshes in this view."""
        for m in meshes:
            self._view.show_meshes(m)

    def hide(self, *meshes: Any) -> None:
        """Hides these meshes in this view (the figure's other views keep them)."""
        for m in meshes:
            self._view.hide_meshes(m)

    def shows(self, mesh: Any) -> bool:
        """Whether this view shows ``mesh`` (a MeshObject of the figure)."""
        return self._view.shows(mesh)

    def color(self, mesh: Any, field: str | None = None, *, component: int | str | None = None,
              part: str | None = None, cmap: str | None = None,
              range: tuple[float, float] | None = None, legend: bool | None = None,
              blocks: bool = False) -> None:
        """Colors ``mesh`` in this view only (other views keep their own coloring)."""
        self._view.color(mesh, field, component, part, cmap, range, legend, blocks)


class Figure:
    """Meshes and views of them (camera and display settings), rendered to images.

    ``shape=(rows, columns)``: several views in a grid (``fig[i]`` / ``fig[row, column]`` is a
    View); each has its own camera, settings and visible meshes (``add(..., view=i)``), the
    image shows them side by side under one ``title``, ``show()`` in one window.

    Display settings are attributes (also keyword arguments of the constructor), for all views
    (reading gives the first view's): ``legend`` ('right': beside the view, default; 'inside':
    over it; None), ``edges``, ``nodes``, ``surface``, ``lighting`` (headlight, default on),
    ``explode`` (gap 0..0.9, 0: off), ``opacity``, ``back_faces`` (tint faces seen from behind),
    ``background`` (RGB or RGBA; alpha 0: transparent, see ``save(transparent=True)``),
    ``surface_color``, ``edge_color`` (default black at 30 % opacity: the mesh shows without
    darkening the colors), ``highlight_color`` (RGBA in 0..1). ``title`` (centered above the
    views) belongs to the figure.
    """

    def __init__(self, size: Sequence[int] = (800, 500), shape: int | Sequence[int] = (1, 1), **settings: Any) -> None:
        """Creates an empty figure.

        Parameters
        ----------
        size : (width, height), default (800, 500)
            Image size in pixels (also the initial window size of show()).
        shape : int or (rows, columns), default (1, 1)
            Views in a grid; an int is one row with that many views.
        **settings
            Display settings (see the class docstring) and ``title``, ``link_cameras``.
        """
        rows, columns = (1, int(shape)) if isinstance(shape, int) else (int(shape[0]), int(shape[1]))
        object.__setattr__(self, "_fig", _core._Figure(int(size[0]), int(size[1]), rows, columns))
        object.__setattr__(self, "_next_color", 0)
        # Figures for images keep their own defaults (the app's differ): the legend beside the
        # view (never over the mesh), no tint of faces seen from behind (inside of open surfaces)
        self.edge_color = (0.0, 0.0, 0.0, 0.3)
        self.legend = "right"
        self.back_faces = False
        for key, value in settings.items():
            if key not in _view_settings and key not in ("title", "link_cameras"):
                raise TypeError(f"Figure: unknown setting '{key}'")
            setattr(self, key, value)

    @property
    def views(self) -> list[View]:
        """The views, row by row."""
        return [View(self._fig.view(i)) for i in range(self._fig.num_views)]

    @property
    def shape(self) -> tuple[int, int]:
        """(rows, columns) of views."""
        return self._fig.shape

    def __getitem__(self, index: int | tuple[int, int]) -> View:
        if isinstance(index, tuple):
            row, column = index
            rows, columns = self._fig.shape
            if not (0 <= row < rows and 0 <= column < columns):
                raise IndexError(f"view {index} of a {rows} x {columns} figure")
            index = row * columns + column
        return View(self._fig.view(int(index)))

    def __len__(self) -> int:
        return self._fig.num_views

    # display settings: all views (reading: the first view's)
    def __getattr__(self, name):
        if name in _view_settings:
            return getattr(self._fig.view(0), name)
        if name == "title":
            return self._fig.title
        if name == "link_cameras":
            return self._fig.view(0).camera_linked
        raise AttributeError(name)

    def __setattr__(self, name, value):
        if name in _view_settings:
            value = _setting(name, value)
            for i in range(self._fig.num_views):
                setattr(self._fig.view(i), name, value)
        elif name == "title":
            self._fig.title = value
        elif name == "link_cameras":
            for i in range(self._fig.num_views):
                self._fig.view(i).camera_linked = bool(value)
        else:
            object.__setattr__(self, name, value)

    @property
    def size(self) -> tuple[int, int]:
        """Image size in pixels (width, height)."""
        return (self._fig.width, self._fig.height)

    @size.setter
    def size(self, value):
        self._fig.width, self._fig.height = int(value[0]), int(value[1])

    def add(self, data: Any, name: str | None = None, *, view: Any = None, color: str | None = None,
            component: int | str | None = None, part: str | None = None, cmap: str | None = None,
            range: tuple[float, float] | None = None, legend: bool = True, blocks: bool = False,
            visible: bool = True, step: int | None = None) -> MeshObject:
        """Adds a mesh: a mesh_io.Mesh or a file (anything mesh_io reads, time series included).

        view: the views that show it (an index, (row, column), or a list of them; default: all);
        color: a point or cell data array to color by (None: solid; ``blocks=True``: one color
        per cell block); component: index, 'x' / 'y' / 'z' or 'magnitude' (default);
        part: complex arrays 'real', 'imag', 'magnitude' (default) or 'phase';
        cmap: a name from color_maps(); range: (min, max), default: the data's range;
        step: time step of a time series. Returns the MeshObject.
        """
        views = None
        if view is not None:
            items = view if isinstance(view, list) else [view]
            views = [self._view_index(v) for v in items]
        obj = self._fig.add(data, name, views)
        if color is not None or blocks or cmap is not None:
            obj.color(color, component, part, cmap, range, legend, blocks)
        obj.visible = visible
        if step is not None:
            obj.step = step
        return obj

    def add_glyphs(self, mesh: MeshObject, field: str | None = None, *, part: str = "real",
                   phase: float | None = None, scale: float | None = None,
                   reference: float | GlyphsObject | None = None, length: str | None = None,
                   thickness: float | None = None, color: Sequence[float] | None = None, cmap: str | None = None,
                   range: tuple[float, float] | None = None, legend: bool = True, same_scale: bool = True,
                   thinning: str = "even",
                   max_glyphs: int = 20000,
                   stride: int = 10, surface_only: bool = True, view: Any = None) -> GlyphsObject:
        """Arrows for a vector array of ``mesh`` (point or cell data, 2 or 3 components). They
        follow the mesh: another time step makes them again.

        Complex arrays: part 'real' (default) or 'imag', or phase: the vectors
        Re(u exp(i phase)) at that phase angle of the oscillation (radians; 0: real part,
        -pi/2: imaginary part). Abs / phase per component are no vectors: color the mesh by them
        instead (``mesh.color(field, part="magnitude")``). Real and imaginary parts as two arrow
        sets on one scale (``reference=`` the first set) show the phase offset: parallel arrows
        are in phase, perpendicular ones 90 degrees apart.

        reference: the magnitude drawn one glyph spacing long (times ``scale``): a number, or
        another GlyphsObject to use its scale (several sets comparable); default: each set's
        longest arrow. A value below the largest magnitudes makes the bulk readable when a few
        arrows are huge (e.g. near a source).

        field: the array (default: the first vector array); scale: arrow size (1: the longest
        spans about one glyph spacing); length: 'magnitude' (default) or 'uniform' (direction
        only); thickness: relative shaft radius; color: one RGB(A) color, or cmap (a name from
        color_maps(), by |v|) with an optional range (min, max); legend: the color legend of |v|
        (with a color map; default on); same_scale: on a time series or an animated complex field
        (``mesh.harmonic(n)``), lengths and colors use the largest / smallest magnitude of all steps
        (animated complex fields: exact over all phases; series from a file: the steps shown so far),
        so the arrows of a linearly growing field also grow linearly (default on; off: every step
        scaled to its own longest arrow); thinning: 'even' (about
        max_glyphs, spread evenly in space; default), 'stride' (every n-th) or 'all';
        surface_only: point data on the outer surface only (inner arrows are hidden by an
        opaque surface anyway); view: the views that show them (default: those showing the
        mesh). Returns the GlyphsObject.
        """
        views = None
        if view is not None:
            items = view if isinstance(view, list) else [view]
            views = [self._view_index(v) for v in items]
        if phase is None:
            parts = {"real": 0.0, "re": 0.0, "imag": -_math.pi / 2, "imaginary": -_math.pi / 2, "im": -_math.pi / 2}
            if part not in parts:
                raise ValueError("part: 'real' or 'imag' (or phase=...): arrows need vectors; abs and phase per "
                                 "component are not, color the mesh by them instead")
            phase = parts[part]
        g = self._fig.add_glyphs(mesh, field, float(phase), thinning, int(max_glyphs), int(stride),
                                 bool(surface_only), views)
        if isinstance(reference, GlyphsObject):
            reference = reference.reference
        g.style(scale, length, thickness, None if color is None else _rgba(color), cmap, range,
                None if reference is None else float(reference), bool(legend), bool(same_scale))
        return g

    def mark(self, mesh: MeshObject, *, nodes: Any = None, edges: Any = None, faces: Any = None,
             cells: Any = None, block: int = 0, color: Sequence[float] | None = None, label: str | None = None,
             size: float | None = None, view: Any = None) -> MarksObject:
        """Marks nodes, edges, faces or cells of ``mesh`` in one color, with a legend entry ``label``.

        Exactly one of: nodes (node ids), edges (pairs of node ids, e.g. an (n, 2) array), faces
        (node ids per face in mesh_io node order, like ``mesh_proc.topology(mesh).face_nodes()``
        rows: -1 entries are ignored, quads in mesh_io's order; more corners: cyclic), cells (cell
        ids of cell block ``block``).
        ``camera(focus=marks)`` frames them. color: RGB(A) (default: the next of a palette;
        faces / cells: alpha is the tint strength, default 0.8); size: node diameter / edge
        width in pixels;
        view: the views that show them (default: those showing the mesh). Drawn at the true
        geometry, depth tested: on the surface, inside with ``explode`` / ``opacity``.
        Returns the MarksObject (label, color, size, visible, count).
        """
        given = [k for k, v in (("nodes", nodes), ("edges", edges), ("faces", faces), ("cells", cells))
                 if v is not None]
        if len(given) != 1:
            raise ValueError("mark: exactly one of nodes=, edges=, faces=, cells=")
        kind = given[0]
        if color is None:
            color = _palette[self._next_color % len(_palette)]
            object.__setattr__(self, "_next_color", self._next_color + 1)
        rgba = _rgba(color)
        if kind in ("cells", "faces") and len(color) == 3:
            rgba[3] = 0.8
        ids, pairs, loops = [], [], []
        if kind == "edges":
            import numpy as _np
            pairs = _np.asarray(edges, dtype=_np.int64).reshape(-1, 2).tolist()
        elif kind == "faces":
            for face in faces:
                loop = [int(n) for n in face if int(n) >= 0]
                if len(loop) == 4:
                    loop = [loop[0], loop[1], loop[3], loop[2]]  # mesh_io quad order -> cyclic
                loops.append(loop)
        else:
            ids = [int(i) for i in (nodes if kind == "nodes" else cells)]
        views = None
        if view is not None:
            items = view if isinstance(view, list) else [view]
            views = [self._view_index(v) for v in items]
        return self._fig.mark(mesh, kind, ids, pairs, loops, int(block), rgba, label or "",
                              0.0 if size is None else float(size), views)

    def _view_index(self, v):
        if isinstance(v, tuple):
            rows, columns = self._fig.shape
            return int(v[0]) * columns + int(v[1])
        return int(v)

    def camera(self, view: str | None = None, *, direction: Sequence[float] | None = None,
               up: Sequence[float] | None = None, focus: Any = None,
               zoom: float | None = None) -> dict[str, Any] | None:
        """Sets up the camera of every view, or returns the first view's state (position, target,
        up, distance) without arguments. Per view: ``fig[i].camera(...)``.

        view: 'iso' (default), '+x', '-x', '+y', '-y', '+z', '-z' (looking along that axis);
        direction / up: looking along any direction; focus: meshes, ``mesh.cells([...])`` or
        ``mesh.blocks([...])`` (or a list) to frame and orbit around (default: what the view
        shows); zoom: > 1 moves closer.
        """
        if view is None and direction is None and up is None and focus is None and zoom is None:
            return self._fig.view(0).camera_state()
        for i in range(self._fig.num_views):
            self._fig.view(i).camera(view, direction, up, focus, zoom)
        return None

    def highlight(self, *what: Any, color: Sequence[float] | None = None) -> None:
        """Highlights meshes, cells or blocks (outline and tint, like the app's selection)."""
        for w in what:
            self._fig.highlight(w)
        if color is not None:
            self.highlight_color = color

    def clear_highlight(self) -> None:
        """Removes all highlights (see highlight())."""
        self._fig.clear_highlight()

    @property
    def times(self) -> list[float]:
        """The steps of the figure's shared timeline (all its time series play together). Empty
        without any time series.

        Each time series shows its last step at or before the timeline's position, on one of three
        axes:

        - time series of real times covering the same range (or just one): their times; harmonic
          animations follow at the phase t * frequency (without ``frequency`` field data: at the
          timeline's progress)
        - only harmonic animations (``mesh.harmonic(n)``): the phase in periods, 0 <= t < 1; all
          show the same point of the period, whatever their frequencies and step counts
        - time series of different time ranges (other simulations, other units): the progress,
          0..1, each running from its first to its last step, so they start and end together"""
        return self._fig.times

    @property
    def time(self) -> float:
        """The timeline's position (a time, a phase or the progress, see ``times``). Setting
        it moves every time series to its last step at or before it (``mesh.step`` does the same
        through one mesh's steps)."""
        return self._fig.time

    @time.setter
    def time(self, t: float) -> None:
        self._fig.time = float(t)

    def show(self, play: bool = False, fps: float | None = None) -> None:
        """Shows the figure with the backend chosen by set_backend().

        'static': as an image (in a notebook: displayed in the cell's output) at ``time``.
        'interactive': a native window; blocks until it is closed. Its time bar plays the time
        series (Space / Play; arrow keys step); ``play=True`` starts playing, ``fps`` steps per
        second. The time shown when closing stays.
        """
        if _backend == "interactive":
            self._fig.show("", False, bool(play), None if fps is None else float(fps))
        else:
            try:
                from IPython.display import display
            except ImportError:
                raise RuntimeError("show() with the static backend needs IPython; use save() or render()") from None
            display(self)

    def render(self, size: Sequence[int] | None = None, transparent: bool = False) -> _np.ndarray:
        """The image as a NumPy array (height, width, 4) of uint8 RGBA (straight alpha).

        transparent: no background (alpha 0 around the mesh), e.g. for papers; the same as a
        background with alpha 0 (``fig.background = (1, 1, 1, 0)``) for this image only.
        """
        saved = [self._fig.view(i).background for i in range(self._fig.num_views)]
        if transparent:
            for i, b in enumerate(saved):
                self._fig.view(i).background = [b[0], b[1], b[2], 0.0]
        try:
            if size is None:
                return self._fig.render()
            return self._fig.render(int(size[0]), int(size[1]))
        finally:
            for i, b in enumerate(saved):
                self._fig.view(i).background = b

    def save(self, path: str | _os.PathLike[str], size: Sequence[int] | None = None,
             transparent: bool = False) -> None:
        """Saves the image as PNG (transparent: no background, see render())."""
        data = _core.encode_png(self.render(size, transparent))
        with open(path, "wb") as f:
            f.write(data)

    def _repr_png_(self) -> bytes:
        return _core.encode_png(self.render())

    def __repr__(self) -> str:
        return f"<mesh_viewer.Figure {self._fig.width}x{self._fig.height}>"


# Distinct colors for marks (matplotlib's tab10, without gray).
_palette = [(0.84, 0.15, 0.16), (0.12, 0.47, 0.71), (0.17, 0.63, 0.17), (1.0, 0.5, 0.05), (0.58, 0.4, 0.74),
            (0.55, 0.34, 0.29), (0.89, 0.47, 0.76), (0.74, 0.74, 0.13), (0.09, 0.75, 0.81)]


def _rgba(value):
    v = [float(c) for c in value]
    if len(v) == 3:
        v.append(1.0)
    if len(v) != 4:
        raise ValueError("a color: (r, g, b) or (r, g, b, a) in 0..1")
    return v
