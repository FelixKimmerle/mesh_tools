"""pytest suite for the mesh_viewer Python package (offscreen images; needs a Vulkan driver, no display:
a GPU or Mesa's lavapipe on the CPU, see mesh_viewer.vulkan_install_hint()).

    PYTHONPATH=build/nob/release/python python3 -m pytest mesh_viewer/src/python/tests
"""
import os

import numpy as np
import pytest

import mesh_io
import mesh_proc
import mesh_viewer as mv


ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))))
RES = os.path.join(ROOT, "res")


def sphere_with_z():
    s = mesh_proc.generate.icosphere(1.0, 3)
    s.point_data["z"] = np.ascontiguousarray(np.asarray(s.points)[:, 2])
    return s


def background_fraction(img, fig):
    bg = np.round(np.array(fig.background[:3]) * 255)
    return np.mean(np.all(np.abs(img[:, :, :3].astype(int) - bg) <= 2, axis=2))


def test_render_shape_and_content():
    fig = mv.Figure(size=(200, 120))
    fig.add(sphere_with_z())
    img = fig.render()
    assert img.shape == (120, 200, 4) and img.dtype == np.uint8
    assert 0.3 < background_fraction(img, fig) < 0.95  # the sphere is in the picture
    assert fig.render((64, 48)).shape == (48, 64, 4)


def test_png():
    fig = mv.Figure(size=(64, 48))
    fig.add(sphere_with_z())
    png = fig._repr_png_()
    assert png[:8] == b"\x89PNG\r\n\x1a\n"


def test_color_and_legend():
    fig = mv.Figure(size=(320, 240))
    s = fig.add(sphere_with_z())
    solid = fig.render()
    s.color("z", cmap="viridis")
    colored = fig.render()
    assert not np.array_equal(solid, colored)
    # the legend sits in a strip at the right edge
    assert background_fraction(colored[40:200, 230:], fig) < background_fraction(solid[40:200, 230:], fig)
    with pytest.raises(ValueError):
        s.color("no_such_field")
    with pytest.raises(ValueError):
        s.color("z", cmap="no_such_map")


def test_camera_views_differ_and_state():
    fig = mv.Figure(size=(160, 120))
    m = fig.add(os.path.join(RES, "heart_coarse.vtu"))
    fig.camera(view="+x")
    a = fig.render()
    fig.camera(view="+z")
    b = fig.render()
    assert not np.array_equal(a, b)
    state = fig.camera()
    assert set(state) == {"position", "target", "up", "distance"}
    far = state["distance"]
    fig.camera(zoom=2.0)
    assert fig.camera()["distance"] == pytest.approx(far / 2.0, rel=1e-4)
    fig.camera(focus=m.cells([5]))
    assert fig.camera()["distance"] < far / 2.0  # one cell is much smaller than the heart


def test_time_series_steps():
    fig = mv.Figure(size=(160, 120))
    w = fig.add(os.path.join(RES, "heart_wave.exo"), color="wave", range=(-1.3, 1.3))
    assert w.num_steps == 8 and len(w.times) == 8
    w.step = 0
    a = fig.render()
    w.step = 4
    assert w.step == 4
    b = fig.render()
    assert not np.array_equal(a, b)
    with pytest.raises(IndexError):
        w.step = 8


def test_explode_highlight_and_settings():
    fig = mv.Figure(size=(160, 120), edges=False, background=(1, 1, 1))
    m = fig.add(os.path.join(RES, "heart_coarse.vtu"))
    plain = fig.render()
    fig.explode = 0.4
    exploded = fig.render()
    assert not np.array_equal(plain, exploded)
    fig.highlight(m.cells([0, 1, 2]), color=(0, 1, 0))
    assert not np.array_equal(exploded, fig.render())
    with pytest.raises(ValueError):
        fig.explode = 2.0
    other = mv.Figure(size=(32, 32)).add(sphere_with_z())
    with pytest.raises(ValueError):
        fig.highlight(other)  # not a mesh of this figure


def test_title_legend_and_backend():
    fig = mv.Figure(size=(320, 200), title="A sphere")
    s = fig.add(sphere_with_z(), color="z")
    assert fig.title == "A sphere" and fig.legend == "bottom-right"
    with_title = fig.render()
    fig.title = ""
    assert not np.array_equal(with_title, fig.render())  # the title band is gone
    fig.legend = None
    no_legend = fig.render()
    for pos in ("inside", "bottom-right", "top-right", "top-left", "bottom-left", "right"):
        fig.legend = pos
        assert not np.array_equal(no_legend, fig.render())
    with pytest.raises(ValueError):
        fig.legend = "left"
    with pytest.raises(TypeError):
        mv.Figure(no_such_setting=1)
    assert fig.lighting is True  # the headlight is on by default
    assert mv.get_backend() == "static"
    with pytest.raises(ValueError):
        mv.set_backend("qt")
    mv.set_backend("interactive")
    assert mv.get_backend() == "interactive"
    mv.set_backend("static")


@pytest.mark.skipif(not os.environ.get("MESH_VIEWER_TEST_WINDOW"),
                    reason="opens a window for a moment (set MESH_VIEWER_TEST_WINDOW=1, needs a display)")
def test_window(tmp_path):
    """The interactive window on a figure's scene: it draws, closes itself (test hook), and images
    work again afterwards (the offscreen ImGui context is restored)."""
    fig = mv.Figure(size=(320, 200), title="window test")
    m = fig.add(sphere_with_z(), color="z")
    fig.highlight(m.cells([0, 1]))
    before = fig.render()
    shot = tmp_path / "window.png"
    fig._fig.show(str(shot))           # the window's 3D view, saved, then closed
    assert shot.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    after = fig.render()
    assert after.shape == before.shape
    fig._fig.show(str(shot))           # a second window in the same process
    assert fig.render().shape == before.shape
    two = mv.Figure(size=(640, 300), shape=(1, 2))
    a = two.add(sphere_with_z(), view=0)
    two.add(sphere_with_z(), view=1, color="z")
    two._fig.show(str(shot), True)     # two views, full app
    assert two[0].shows(a) and not two[1].shows(a)



def test_background_and_transparency(tmp_path):
    fig = mv.Figure(size=(200, 150), background=(1, 1, 1))
    fig.add(sphere_with_z(), color="z")
    white = fig.render()
    assert tuple(white[2, 2]) == (255, 255, 255, 255)
    fig.background = (0.2, 0.3, 0.4)
    assert np.abs(fig.render()[2, 2][:3].astype(int) - [51, 77, 102]).max() <= 1
    clear = fig.render(transparent=True)
    assert clear[2, 2, 3] == 0                      # no background
    assert clear[75, 60, 3] == 255                  # the sphere is opaque
    edge_alpha = clear[:, :, 3][(clear[:, :, 3] > 0) & (clear[:, :, 3] < 255)]
    assert edge_alpha.size > 0                      # antialiased outline: partial alpha
    assert fig.background[3] == 1.0                 # render(transparent=True) does not keep it
    path = tmp_path / "t.png"
    fig.save(path, transparent=True)
    assert path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"


def test_several_views():
    fig = mv.Figure(size=(400, 200), shape=(1, 2), background=(1, 1, 1))
    assert fig.shape == (1, 2) and len(fig) == 2 and len(fig.views) == 2
    a = fig.add(sphere_with_z(), view=0)
    b = fig.add(sphere_with_z(), view=(0, 1), color="z")
    assert fig[0].shows(a) and not fig[0].shows(b)
    assert fig[1].shows(b) and not fig[1].shows(a)
    img = fig.render()
    assert img.shape == (200, 400, 4)
    left, right = img[:, :200], img[:, 200:]
    assert background_fraction(left, fig) < 0.99 and background_fraction(right, fig) < 0.99
    assert not np.array_equal(left, right)  # solid vs colored (and a legend)

    # settings: the figure sets all views, a view only itself
    fig.edges = False
    assert fig[0].edges is False and fig[1].edges is False
    fig[1].explode = 0.3
    assert fig[1].explode == pytest.approx(0.3) and fig[0].explode == 0.0
    # visibility per view
    fig[0].hide(a)
    assert background_fraction(fig.render()[:, :200], fig) > 0.99  # view 0 is empty now
    fig[0].show(a, b)
    assert fig[0].shows(b)
    # cameras per view
    fig[0].camera(view="+x")
    fig[1].camera(view="+z")
    assert fig[0].camera()["position"] != fig[1].camera()["position"]
    fig.link_cameras = True
    assert fig.link_cameras and fig[1]._view.camera_linked
    with pytest.raises(IndexError):
        fig[2]
    with pytest.raises(IndexError):
        fig.add(sphere_with_z(), view=5)
    grid = mv.Figure(size=(300, 300), shape=(2, 2))
    grid.add(sphere_with_z())
    assert grid.render().shape == (300, 300, 4) and grid[1, 1].edges


def test_glyphs():
    s = sphere_with_z()
    s.point_data["n"] = np.ascontiguousarray(np.asarray(s.points), dtype=float)   # outward vectors
    fig = mv.Figure(size=(320, 240), shape=(1, 2), background=(1, 1, 1))
    m = fig.add(s, color="z")
    plain = fig.render()
    g = fig.add_glyphs(m, "n", color=(1, 0, 0), max_glyphs=200, scale=2.0, view=1)
    assert isinstance(g, mv.GlyphsObject) and 0 < g.count <= 400
    lo, hi = g.magnitude_range
    assert lo == pytest.approx(1.0, rel=1e-3) and hi == pytest.approx(1.0, rel=1e-3)   # unit sphere
    arrows = fig.render()
    assert np.array_equal(arrows[:, :160], plain[:, :160])        # view 0 does not show them
    assert not np.array_equal(arrows[:, 160:], plain[:, 160:])    # view 1 does
    assert fig[1].shows(g) and not fig[0].shows(g)
    fig[0].show(g)
    assert fig[0].shows(g)
    g.style(cmap="viridis", range=(0, 2), length="uniform", thickness=2.0)
    g.visible = False
    assert np.array_equal(fig.render(), plain)
    # the first vector array by default; errors
    assert fig.add_glyphs(m).count > 0
    with pytest.raises(ValueError):
        fig.add_glyphs(m, "z")          # a scalar
    with pytest.raises(ValueError):
        fig.add_glyphs(m, "nothing")
    with pytest.raises(ValueError):
        fig.add_glyphs(m, "n", thinning="random")
    plain_mesh = mv.Figure(size=(64, 64))
    with pytest.raises(ValueError):
        plain_mesh.add_glyphs(plain_mesh.add(sphere_with_z()))     # no vector arrays


def test_glyphs_follow_time_steps(tmp_path):
    s = sphere_with_z()
    path = tmp_path / "rot.exo"
    pts = np.asarray(s.points)
    with mesh_io.TimeSeriesWriter(str(path)) as w:
        w.write_points_cells(s.points, s.cells)
        for t in (0.0, 1.0):
            v = np.c_[-pts[:, 1], pts[:, 0], 0 * pts[:, 0]] * (1 + t)   # rotation, twice as fast at t = 1
            w.write_data(t, point_data={"v": v})
    fig = mv.Figure(size=(160, 120))
    m = fig.add(str(path), step=0)
    g = fig.add_glyphs(m, "v")
    first = g.magnitude_range[1]
    m.step = 1
    fig.render()                         # the filter runs again on the new step
    assert g.magnitude_range[1] == pytest.approx(2 * first, rel=1e-3)


def test_complex_glyph_parts():
    s = sphere_with_z()
    p = np.asarray(s.points)
    s.point_data["c"] = np.ascontiguousarray(p + 2j * p)          # |Im| = 2 |Re|
    fig = mv.Figure(size=(160, 120))
    m = fig.add(s)
    real = fig.add_glyphs(m, "c")
    imag = fig.add_glyphs(m, "c", part="imag")
    assert imag.magnitude_range[1] == pytest.approx(2 * real.magnitude_range[1], rel=1e-3)
    half = fig.add_glyphs(m, "c", phase=-np.pi / 4)                # Re((1 + 2i) e^{-i pi/4}) = 3 / sqrt(2)
    assert half.magnitude_range[1] == pytest.approx(3 / np.sqrt(2) * real.magnitude_range[1], rel=1e-3)
    for part in ("magnitude", "phase"):
        with pytest.raises(ValueError):
            fig.add_glyphs(m, "c", part=part)


def test_time():
    fig = mv.Figure(size=(160, 120))
    with pytest.raises(RuntimeError):
        fig.time = 0.5                                            # no time series yet
    assert fig.times == []
    w = fig.add(os.path.join(RES, "heart_wave.exo"), color="wave")
    assert len(fig.times) == 8
    fig.time = 0.4
    assert w.step == 3 and fig.time == pytest.approx(0.375)       # the last step at or before
    w.step = 5
    assert fig.time == pytest.approx(0.625)


def test_harmonic_animations_share_the_phase():
    """Complex fields of different frequencies and step counts animate in phase: the shared timeline
    runs over the phase (0 to 1 period), each mesh shows its step at or before it."""
    def complex_mesh(frequency):
        m = mesh_proc.generate.icosphere(1.0, 1)
        z = m.points[:, 2]
        m.point_data["u"] = (z + 1j * z).astype(np.complex128)
        if frequency:
            m.field_data["frequency"] = np.array([frequency])
        return m

    fig = mv.Figure(size=(160, 120))
    a = fig.add(complex_mesh(50.0), color="u")      # 50 Hz
    b = fig.add(complex_mesh(None), color="u")      # no frequency given
    a.harmonic(24)
    b.harmonic(16)
    times = fig.times
    assert times[0] == 0.0 and times[-1] < 1.0      # phases in periods, not seconds
    assert len(times) == 32                         # union of k/24 and k/16 (8 shared: k/48 * 6)
    for phase, step_a, step_b in [(0.0, 0, 0), (0.25, 6, 4), (0.5, 12, 8), (0.75, 18, 12)]:
        fig.time = phase
        assert (a.step, b.step) == (step_a, step_b)
    fig.time = 0.1                                  # best effort: each its last step at or before
    assert (a.step, b.step) == (2, 1)


def test_time_series_of_different_ranges_play_together(tmp_path):
    """Time series of different time ranges (other simulations, units) play together on a progress
    axis: each runs from its first to its last step over 0..1."""
    m = mesh_proc.generate.icosphere(1.0, 1)
    short = str(tmp_path / "short.exo")
    with mesh_io.TimeSeriesWriter(short) as w:          # 24 steps over 0 .. 0.0192 s
        w.write_mesh(m)
        for k in range(24):
            w.write_data(k * 0.02 / 24, point_data={"u": m.points[:, 2] * k})
    fig = mv.Figure(size=(160, 120))
    a = fig.add(os.path.join(RES, "heart_wave.exo"), color="wave")   # 8 steps over 0 .. 0.875
    b = fig.add(short, color="u")
    assert fig.times[0] == 0.0 and fig.times[-1] == pytest.approx(1.0)
    for progress, step_a, step_b in [(0.0, 0, 0), (0.5, 3, 11), (1.0, 7, 23)]:
        fig.time = progress
        assert (a.step, b.step) == (step_a, step_b)


def test_glyph_legend():
    """Arrows colored by magnitude get a color legend by default, legend=False omits it."""
    def strip_pixels(legend):
        m = mesh_proc.generate.icosphere(1.0, 2)
        m.point_data["v"] = m.points * np.linspace(1.0, 2.0, len(m.points))[:, None]
        fig = mv.Figure(size=(320, 200), legend="right")
        fig.add_glyphs(fig.add(m), "v", cmap="viridis", legend=legend)
        img = fig.render()
        bg = img[2, 2, :3].astype(int)
        return int((np.abs(img[:, -60:, :3].astype(int) - bg).sum(axis=2) > 30).sum())

    assert strip_pixels(True) > 10 * max(1, strip_pixels(False))



def test_glyph_scale_over_all_steps():
    """An animated complex field: same_scale keeps the arrows on the scale of the largest |v| of
    all phases (exact: for u = a + i b with a, b perpendicular, |a| = 1, |b| = 0.25 it is 1);
    without it every step is stretched to its own longest arrow."""
    s = sphere_with_z()
    p = np.asarray(s.points)
    d = np.cross(p, [0.0, 0.0, 1.0]) + np.cross(p, [1.0, 0.0, 0.0]) * 1e-3   # tangential, nonzero
    d /= np.linalg.norm(d, axis=1)[:, None]
    e = np.cross(p, d)
    e /= np.linalg.norm(e, axis=1)[:, None]
    s.point_data["u"] = np.ascontiguousarray(d + 0.25j * e)                 # an ellipse per node
    fig = mv.Figure(size=(200, 150))
    m = fig.add(s)
    m.harmonic(8)
    same = fig.add_glyphs(m, "u")
    own = fig.add_glyphs(m, "u", same_scale=False)
    refs_same, refs_own = [], []
    for k in range(8):
        m.step = k
        fig.render()
        refs_same.append(same.reference)
        refs_own.append(own.reference)
    assert refs_same == pytest.approx([1.0] * 8, rel=1e-3)
    assert min(refs_own) < 0.5 < max(refs_own)   # a quarter period apart: |a| = 1 vs |b| = 0.25

def test_glyph_reference_scale():
    s = sphere_with_z()
    p = np.asarray(s.points)
    s.point_data["c"] = np.ascontiguousarray(p + 0.25j * p)       # Im is a quarter of Re
    fig = mv.Figure(size=(200, 150), background=(1, 1, 1))
    m = fig.add(s)
    re = fig.add_glyphs(m, "c", color=(1, 0, 0))
    im_own = fig.add_glyphs(m, "c", part="imag", color=(0, 0, 1))
    assert re.reference == pytest.approx(1.0, rel=1e-3) and im_own.reference == pytest.approx(0.25, rel=1e-3)
    im_own.visible = False
    im = fig.add_glyphs(m, "c", part="imag", color=(0, 0, 1), reference=re)   # the scale of `re`
    assert im.reference == pytest.approx(re.reference)
    shared = fig.render()
    im.style(reference=0.25)                                    # own scale: as long as the real arrows
    assert not np.array_equal(shared, fig.render())
    with pytest.raises(ValueError):
        im.style(reference=-1.0)


def test_marks():
    import mesh_proc
    heart = mesh_io.read(os.path.join(RES, "heart_coarse.vtu"))
    t = mesh_proc.topology(heart)
    fig = mv.Figure(size=(320, 240), shape=(1, 2), background=(1, 1, 1))
    h = fig.add(heart)
    plain = fig.render()
    n = fig.mark(h, nodes=[0, 1, 2], label="nodes", size=12)
    e = fig.mark(h, edges=t.edge_nodes()[:50], label="edges")
    boundary = np.flatnonzero(np.diff(t.face_volumes()[0]) == 1)[:200]
    f = fig.mark(h, faces=t.face_nodes()[boundary], label="faces", color=(0, 0.7, 0))
    c = fig.mark(h, cells=[0, 1, 2], view=1)
    assert (n.count, e.count, f.count, c.count) == (3, 50, 200, 3)
    assert isinstance(f, mv.MarksObject) and f.label == "faces" and f.color[3] == pytest.approx(0.8)
    assert fig[0].shows(n) and not fig[0].shows(c) and fig[1].shows(c)
    marked = fig.render()
    assert not np.array_equal(plain, marked)
    for m in (n, e, f, c):
        m.visible = False
    assert np.array_equal(fig.render(), plain)          # nothing else changed
    # focus on marks: framing the marked nodes moves the camera close
    far = fig.camera()["distance"]
    fig.camera(focus=n)
    assert fig.camera()["distance"] < far
    with pytest.raises(ValueError):
        fig.mark(h, nodes=[1], cells=[1])
    with pytest.raises(IndexError):
        fig.mark(h, nodes=[10**9])
    with pytest.raises(ValueError):
        fig.mark(h, faces=[[0, 1]])


def test_per_view_coloring():
    s = sphere_with_z()
    p = np.asarray(s.points)
    s.point_data["neg_z"] = np.ascontiguousarray(-p[:, 2])
    fig = mv.Figure(size=(640, 240), shape=(1, 2), legend="inside")
    m = fig.add(s)
    fig[0].color(m, "z")
    fig[1].color(m, "neg_z")
    img = fig.render()
    left = img[:, :320, :3].astype(float)
    right = img[:, 320:, :3].astype(float)
    assert not np.array_equal(left, right)
    # Left view (+z): top warmer than bottom; right view (-z): bottom warmer than top.
    l_top = left[90:100, 152:168].mean(axis=(0, 1))
    l_bot = left[145:155, 152:168].mean(axis=(0, 1))
    r_top = right[90:100, 152:168].mean(axis=(0, 1))
    r_bot = right[145:155, 152:168].mean(axis=(0, 1))
    assert (l_top[0] - l_top[2]) > (l_bot[0] - l_bot[2]) + 20.0
    assert (r_bot[0] - r_bot[2]) > (r_top[0] - r_top[2]) + 20.0
