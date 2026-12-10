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
import os as _os

from . import _core

_core._set_data_dir(_os.path.dirname(_os.path.abspath(__file__)))

from ._core import Cells, MeshObject, color_maps, set_log_level  # noqa: E402

__all__ = ["Figure", "MeshObject", "Cells", "color_maps", "set_log_level", "set_backend", "get_backend"]

# How figures are shown: a deliberate choice, never guessed from the environment.
_backends = ("static", "interactive")
_backend = "static"


def set_backend(name):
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


def get_backend():
    """The backend chosen with set_backend(): 'static' or 'interactive'."""
    return _backend


class Figure:
    """Meshes and one view of them (camera and display settings), rendered to images.

    Display settings are attributes (also keyword arguments of the constructor): ``title``
    (centered above the view), ``legend`` ('right': beside the view, default; 'inside': over
    it; None), ``edges``, ``nodes``, ``surface``, ``lighting`` (headlight, default on),
    ``explode`` (gap 0..0.9, 0: off), ``opacity``, ``back_faces`` (tint faces seen from behind),
    ``background`` (RGB or RGBA; alpha 0: transparent, see ``save(transparent=True)``),
    ``surface_color``, ``edge_color`` (default black at 30 % opacity: the mesh
    shows without darkening the colors), ``highlight_color`` (RGBA in 0..1).
    """

    _settings = ("title", "legend", "edges", "nodes", "surface", "lighting", "back_faces", "explode",
                 "opacity", "background", "surface_color", "edge_color", "highlight_color")

    def __init__(self, size=(800, 500), **settings):
        object.__setattr__(self, "_fig", _core._Figure(int(size[0]), int(size[1])))
        self.edge_color = (0.0, 0.0, 0.0, 0.3)
        for key, value in settings.items():
            if key not in Figure._settings:
                raise TypeError(f"Figure: unknown setting '{key}'")
            setattr(self, key, value)

    # display settings live in the C++ figure
    def __getattr__(self, name):
        if name in Figure._settings:
            return getattr(self._fig, name)
        raise AttributeError(name)

    def __setattr__(self, name, value):
        if name in Figure._settings:
            if name.endswith("color") or name == "background":
                value = _rgba(value)
            elif name == "legend" and value is None:
                value = "none"
            setattr(self._fig, name, value)
        else:
            object.__setattr__(self, name, value)

    @property
    def size(self):
        """Image size in pixels (width, height)."""
        return (self._fig.width, self._fig.height)

    @size.setter
    def size(self, value):
        self._fig.width, self._fig.height = int(value[0]), int(value[1])

    def add(self, data, name=None, *, color=None, component=None, part=None, cmap=None, range=None,
            legend=True, blocks=False, visible=True, step=None):
        """Adds a mesh: a mesh_io.Mesh or a file (anything mesh_io reads, time series included).

        color: a point or cell data array to color by (None: solid; ``blocks=True``: one color
        per cell block); component: index, 'x' / 'y' / 'z' or 'magnitude' (default);
        part: complex arrays 'real', 'imag', 'magnitude' (default) or 'phase';
        cmap: a name from color_maps(); range: (min, max), default: the data's range;
        step: time step of a time series. Returns the MeshObject.
        """
        obj = self._fig.add(data, name)
        if color is not None or blocks or cmap is not None:
            obj.color(color, component, part, cmap, range, legend, blocks)
        obj.visible = visible
        if step is not None:
            obj.step = step
        return obj

    def camera(self, view=None, *, direction=None, up=None, focus=None, zoom=None):
        """Sets up the camera, or returns its state (position, target, up, distance) without arguments.

        view: 'iso' (default), '+x', '-x', '+y', '-y', '+z', '-z' (looking along that axis);
        direction / up: looking along any direction; focus: meshes, ``mesh.cells([...])`` or
        ``mesh.blocks([...])`` (or a list) to frame and orbit around (default: everything);
        zoom: > 1 moves closer.
        """
        if view is None and direction is None and up is None and focus is None and zoom is None:
            return self._fig.camera_state()
        self._fig.camera(view, direction, up, focus, zoom)
        return None

    def highlight(self, *what, color=None):
        """Highlights meshes, cells or blocks (outline and tint, like the app's selection)."""
        for w in what:
            self._fig.highlight(w)
        if color is not None:
            self.highlight_color = color

    def clear_highlight(self):
        self._fig.clear_highlight()

    def show(self):
        """Shows the figure with the backend chosen by set_backend().

        'static': as an image (in a notebook: displayed in the cell's output). 'interactive': a
        native window; blocks until it is closed.
        """
        if _backend == "interactive":
            self._fig.show()
        else:
            try:
                from IPython.display import display
            except ImportError:
                raise RuntimeError("show() with the static backend needs IPython; use save() or render()") from None
            display(self)

    def render(self, size=None, transparent=False):
        """The image as a NumPy array (height, width, 4) of uint8 RGBA (straight alpha).

        transparent: no background (alpha 0 around the mesh), e.g. for papers; the same as a
        background with alpha 0 (``fig.background = (1, 1, 1, 0)``) for this image only.
        """
        saved = self._fig.background
        if transparent:
            self._fig.background = [saved[0], saved[1], saved[2], 0.0]
        try:
            if size is None:
                return self._fig.render()
            return self._fig.render(int(size[0]), int(size[1]))
        finally:
            self._fig.background = saved

    def save(self, path, size=None, transparent=False):
        """Saves the image as PNG (transparent: no background, see render())."""
        data = _core.encode_png(self.render(size, transparent))
        with open(path, "wb") as f:
            f.write(data)

    def _repr_png_(self):
        return _core.encode_png(self.render())

    def __repr__(self):
        return f"<mesh_viewer.Figure {self._fig.width}x{self._fig.height}>"


def _rgba(value):
    v = [float(c) for c in value]
    if len(v) == 3:
        v.append(1.0)
    if len(v) != 4:
        raise ValueError("a color: (r, g, b) or (r, g, b, a) in 0..1")
    return v
