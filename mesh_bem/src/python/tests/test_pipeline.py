"""The Python pipeline across the libraries: a mesh from mesh_io / mesh_proc, a solve with
mesh_bem, results back as mesh_io.Mesh objects written with mesh_io.

    PYTHONPATH=build/nob/release/python python3 -m pytest mesh_bem/src/python/tests
"""
import numpy as np
import pytest

import mesh_bem
from mesh_bem.drivers import eddy3d_hpsi
import mesh_io
import mesh_proc


def plane_xz(half, n):
    """A quad grid in the xz-plane as a mesh_io.Mesh."""
    xs = np.linspace(-half, half, n)
    X, Z = np.meshgrid(xs, xs)
    pts = np.c_[X.ravel(), np.zeros(n * n), Z.ravel()]
    i = np.arange(n * n).reshape(n, n)
    quads = np.c_[i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, 1:].ravel(), i[1:, :-1].ravel()]
    return mesh_io.Mesh(pts, [("quad", quads)])


def test_mesh_round_trip_through_mesh_io(tmp_path):
    io = mesh_proc.generate.icosphere(0.05, 2)
    assert type(io) is mesh_io.Mesh
    assert set(io.cells[0].cell_data.keys()) == {"dom_minus", "dom_plus"}
    sphere = mesh_bem.Mesh(io)
    assert type(sphere.to_mesh_io()) is mesh_io.Mesh
    path = str(tmp_path / "sphere.vtu")
    mesh_io.write(path, io)
    back = mesh_bem.from_mesh_io(mesh_io.read(path))
    assert back.num_cells == sphere.num_cells
    assert np.allclose(back.nodes, sphere.nodes)
    assert np.array_equal(back.dom_minus, sphere.dom_minus)


def test_region_field_and_implicit_conversion():
    # a surface from mesh_proc, domains given as `region` (e.g. from gmsh): mesh_bem takes the
    # mesh_io.Mesh directly
    s = mesh_proc.generate.uv_sphere(24, 12)
    s.points = 0.05 * s.points
    s.cells[0].cell_data["region"] = np.ones(len(s.cells[0]), dtype=np.int32)
    t = mesh_proc.surface_topology(s)
    assert t.num_components == 1 and t.components()[0]["genus"] == 0
    assert t.consistently_oriented
    sol = eddy3d_hpsi.run(s, mesh_bem.EddyScene(1000, [dict(domain=1, sigma=1e6)], uniform_H=(0, 0, 1)))
    assert sol["conductors"][0]["loss_W"] > 0


def test_eddy3d_pipeline(tmp_path):
    ring = mesh_proc.generate.torus(0.1, 0.01, 24, 8)
    path = str(tmp_path / "ring.vtu")
    mesh_io.write(path, ring)
    ring = mesh_io.read(path)

    sol = eddy3d_hpsi.run(ring, mesh_bem.EddyScene(50, [dict(domain=1, sigma=3.5e7)],
                                                   coils=[(0, 0, -0.01, 0, 0, 1, 0.08, 100)]))
    loss = sol["conductors"][0]["loss_W"]
    assert loss > 0

    # the result as a mesh_io.Mesh, written and loaded again without solving
    res = sol.to_mesh()
    assert type(res) is mesh_io.Mesh
    result_path = str(tmp_path / "ring_result.vtu")
    mesh_io.write(result_path, res)
    again = mesh_bem.load_solution(mesh_io.read(result_path))
    again_file = mesh_bem.load_solution(result_path)
    probes = np.array([[0.0, 0.0, 0.03], [0.1, 0.0, 0.02], [0.1, 0.0, 0.0]])  # air, air, inside the ring
    want = sol.fields(probes)
    for loaded in (again, again_file):
        got = loaded.fields(probes)
        assert np.array_equal(got["domain"], want["domain"])
        for name in ("B", "J"):  # same up to round-off (relative to the field's size)
            assert np.allclose(got[name], want[name], rtol=0, atol=1e-10 * np.abs(want[name]).max())

    # fields on a plane through the ring, as point data of a mesh_io.Mesh
    plane = plane_xz(0.15, 21)
    ev = again.evaluate_on(plane)
    assert type(ev) is mesh_io.Mesh
    for name in ("H", "B", "A", "E", "J"):
        assert ev.point_data[name].shape == (plane.num_points, 3)
        assert ev.point_data[name].dtype == np.complex128
    direct = sol.fields(plane.points)
    assert np.allclose(ev.point_data["B"], direct["B"])
    lo, hi, bad = mesh_proc.field_range(ev, "B")
    assert bad == 0 and 0 < lo < hi

    plane_path = str(tmp_path / "plane.vtu")
    mesh_io.write(plane_path, ev)
    back = mesh_io.read(plane_path, merge_complex=True)
    assert np.allclose(back.point_data["B"], ev.point_data["B"])


def test_eddy2d_evaluate_on_grid():
    wire = mesh_proc.generate.circle(0.01, 64)
    sol = mesh_bem.solve_eddy2d(wire, frequency=1000, conductors=[dict(domain=1, sigma=5.8e7, current=1.0)])
    assert type(sol.to_mesh()) is mesh_io.Mesh
    xs = np.linspace(-0.02, 0.02, 9)
    X, Y = np.meshgrid(xs, xs)
    pts = np.c_[X.ravel(), Y.ravel(), np.zeros(X.size)]
    grid = mesh_io.Mesh(pts, [("vertex", np.arange(len(pts)).reshape(-1, 1))])
    ev = sol.evaluate_on(grid)
    assert ev.point_data["B"].shape == (len(pts), 3)
    inside = ev.point_data["domain"] == 1
    assert np.any(inside) and np.all(np.abs(ev.point_data["J"][~inside]) == 0)
