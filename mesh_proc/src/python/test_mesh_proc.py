"""pytest suite for the mesh_proc Python module (functions on mesh_io.Mesh objects).

    PYTHONPATH=build/nob/release/python python3 -m pytest mesh_proc/src/python
"""
import os

import numpy as np
import pytest

import mesh_io
import mesh_proc

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))


def unit_cube_tets():
    """The unit cube as 6 tetrahedra (Kuhn triangulation), outward-oriented."""
    p = np.array([[x, y, z] for z in (0, 1) for y in (0, 1) for x in (0, 1)], dtype=float)
    tets = np.array([[0, 1, 3, 7], [0, 1, 7, 5], [0, 5, 7, 4], [0, 3, 2, 7], [0, 2, 6, 7], [0, 6, 4, 7]])
    return mesh_io.Mesh(p, [("tetra", tets)])


def test_types_are_shared_with_mesh_io():
    s = mesh_proc.extract_surface(unit_cube_tets())
    assert type(s) is mesh_io.Mesh


def test_surface_of_cube():
    m = unit_cube_tets()
    s = mesh_proc.extract_surface(m)
    assert [b.type for b in s.cells] == ["triangle"]
    assert len(s.cells[0]) == 12  # 2 triangles per cube face
    assert set(s.cells[0].cell_data.keys()) == {"original_block_id", "original_cell_id"}
    assert s.num_points == m.num_points  # points are kept, ids stay valid


def test_topology_of_cube():
    t = mesh_proc.topology(unit_cube_tets())
    assert (t.num_nodes, t.num_edges, t.num_faces, t.num_elements) == (8, 19, 18, 6)
    # Euler characteristic of a ball
    assert t.num_nodes - t.num_edges + t.num_faces - t.num_elements == 1
    off, vols = t.face_volumes()
    per_face = np.diff(off)
    assert np.sum(per_face == 1) == 12 and np.sum(per_face == 2) == 6
    assert t.edge_nodes().shape == (19, 2)
    fn = t.face_nodes()
    assert fn.shape == (18, 4) and np.all(fn[:, 3] == -1)  # triangles only
    eoff, efaces = t.element_faces()
    assert np.all(np.diff(eoff) == 4)
    assert np.all(t.face_element() == -1)  # all faces induced by the tetrahedra
    assert t.element_cell(5) == (0, 5)


def test_geometry():
    m = unit_cube_tets()
    lo, hi = mesh_proc.bounds(m)
    assert np.allclose(lo, 0) and np.allclose(hi, 1)
    centers = mesh_proc.cell_centers(m)
    assert len(centers) == 1 and centers[0].shape == (6, 3)
    assert np.allclose(centers[0].mean(axis=0), 0.5)
    assert mesh_proc.mean_edge_length(m) > 1.0


def test_gradient_of_linear_field_is_exact():
    m = unit_cube_tets()
    m.point_data["f"] = 2.0 * m.points[:, 0] - 3.0 * m.points[:, 2]
    name = mesh_proc.add_gradient(m, "f")
    assert name == "grad(f)"
    assert np.allclose(m.point_data[name], [2.0, 0.0, -3.0])
    cell = mesh_proc.add_gradient(m, "f", location="cell", name="g")
    assert np.allclose(m.cells[0].cell_data[cell], [2.0, 0.0, -3.0])
    lo, hi, bad = mesh_proc.field_range(m, "g", location="cell")
    assert bad == 0 and lo == pytest.approx(np.sqrt(13)) and hi == pytest.approx(np.sqrt(13))


def test_extract_cells_and_triangulate(tmp_path):
    m = unit_cube_tets()
    sub = mesh_proc.extract_cells(m, np.array([[0, 0], [0, 3]], dtype=np.int64))
    assert len(sub.cells[0]) == 2 and sub.num_points == 5  # the two tets share 3 nodes
    quad = mesh_io.Mesh(np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]], dtype=float), [("quad", [[0, 1, 2, 3]])])
    tri = mesh_proc.triangulate(quad)
    assert [(b.type, len(b)) for b in tri.cells] == [("triangle", 2)]
    path = str(tmp_path / "tri.vtu")
    mesh_io.write(path, tri)
    assert mesh_io.read(path).num_points == 4


def test_heart_surface():
    path = os.path.join(ROOT, "res", "heart_coarse.vtu")
    if not os.path.exists(path):
        pytest.skip("res/heart_coarse.vtu not found")
    m = mesh_io.read(path)
    s = mesh_proc.extract_surface(m)
    t = mesh_proc.topology(m)
    off, _ = t.face_volumes()
    assert len(s.cells[0]) == int(np.sum(np.diff(off) == 1))


def test_uv_sphere():
    s = mesh_proc.generate.uv_sphere(16, 8)
    assert type(s) is mesh_io.Mesh
    r = np.linalg.norm(s.points, axis=1)
    assert np.allclose(r, 1.0)


# ---------------------------------------------------------------------- surface meshes


@pytest.mark.parametrize("triangles", [True, False])
def test_torus_surface_topology(triangles):
    t = mesh_proc.generate.torus(2.0, 0.5, 24, 12, triangles=triangles)
    st = mesh_proc.surface_topology(t)
    assert st.dim == 3 and st.consistently_oriented and st.num_components == 1
    comp = st.components()[0]
    assert comp["closed"] and comp["genus"] == 1 and comp["euler"] == 0
    assert st.edges.shape == (st.num_edges, 2) and np.all(st.edges[:, 0] < st.edges[:, 1])
    assert len(st.boundary_edges) == 0 and len(st.nonmanifold_edges) == 0
    # curl grad = 0
    r0, c0, v0, s0 = st.edge_node_incidence()
    r1, c1, v1, s1 = st.cell_edge_incidence()
    D0 = np.zeros(s0)
    np.add.at(D0, (r0, c0), v0)
    D1 = np.zeros(s1)
    np.add.at(D1, (r1, c1), v1)
    assert np.abs(D1 @ D0).max() == 0
    assert mesh_proc.enclosed_volume(t, 1) == pytest.approx(2 * np.pi**2 * 2.0 * 0.25, rel=0.06)  # coarse polygon


def test_generators_and_operations():
    s = mesh_proc.generate.icosphere(1.0, 3)
    assert type(s) is mesh_io.Mesh and len(s.cells[0]) == 1280
    assert np.allclose(np.linalg.norm(s.points, axis=1), 1.0)
    assert mesh_proc.enclosed_volume(s, 1) == pytest.approx(4 / 3 * np.pi, rel=0.01)
    assert mesh_proc.enclosed_volume(mesh_proc.flip_orientation(s), 1) == pytest.approx(mesh_proc.enclosed_volume(s, 1))
    two = mesh_proc.merge(s, mesh_proc.transformed(s, 2.0, (5, 0, 0)))
    assert mesh_proc.surface_topology(two).num_components == 2
    assert mesh_proc.enclosed_volume(two, 1) == pytest.approx(9 * mesh_proc.enclosed_volume(s, 1))
    r = mesh_proc.refine_uniform(mesh_proc.generate.box((0, 0, 0), (1, 2, 3), (1, 1, 1)))
    assert sum(len(b) for b in r.cells) == 24 and mesh_proc.total_measure(r) == pytest.approx(22.0)
    a = mesh_proc.generate.annulus(1.0, 0.5, 256, 128)
    assert mesh_proc.surface_topology(a).dim == 2
    assert mesh_proc.enclosed_volume(a, 1) == pytest.approx(0.75 * np.pi, rel=1e-3)
    sw = mesh_proc.with_domains(s, 3, 4)
    assert np.all(sw.cells[0].cell_data["dom_minus"] == 3)


def test_surface_cohomology_of_two_tori():
    m = mesh_proc.merge(mesh_proc.generate.torus(2.0, 0.5, 24, 12),
                        mesh_proc.generate.torus(1.0, 0.3, 24, 12, center=(8, 0, 0)))
    c = mesh_proc.surface_cohomology(m)
    assert c["genus"] == 2 and len(c["generators"]) == 4
    assert set(c) == {"genus", "generators", "dual"}  # combinatorial only
    ne = mesh_proc.surface_topology(m).num_edges
    chains = np.zeros((4, ne))
    for i, g in enumerate(c["generators"]):
        np.add.at(chains[i], g["edges"], g["orient"])
    assert np.allclose(c["dual"] @ chains.T, np.eye(4))
    k = mesh_proc.classify_loops(m, c)
    assert np.allclose(k["current_fields"] @ k["inside_chains"].T, np.eye(2))
    assert np.allclose(k["current_fields"] @ k["outside_chains"].T, 0)


def test_classify_loops_rejects_another_mesh():
    torus = mesh_proc.generate.torus(2.0, 0.5, 24, 12)
    c = mesh_proc.surface_cohomology(torus)
    with pytest.raises(ValueError):
        mesh_proc.classify_loops(mesh_proc.generate.torus(2.0, 0.5, 12, 6), c)


def test_linking_number():
    u = np.linspace(0, 2 * np.pi, 64, endpoint=False)
    a = np.c_[np.cos(u), np.sin(u), 0 * u]
    b = np.c_[1 + np.cos(u), 0 * u, np.sin(u)]
    assert abs(mesh_proc.linking_number(a, b)) == pytest.approx(1.0)
    assert mesh_proc.linking_number(a, b + [5, 0, 0]) == pytest.approx(0.0, abs=1e-12)


def test_real_at_phase():
    m = mesh_proc.generate.icosphere(1.0, 1)
    m.point_data["u"] = m.points[:, 0] + 1j * m.points[:, 1]
    q = mesh_proc.real_at_phase(m, np.pi / 2)  # Re(u * i) = -Im(u)
    assert q.point_data["u"].dtype == np.float64
    assert np.allclose(q.point_data["u"], -m.points[:, 1])
    assert m.point_data["u"].dtype == np.complex128  # the input is unchanged


def test_harmonic_time_series_and_harmonics(tmp_path):
    m = mesh_proc.generate.icosphere(1.0, 1)
    u = m.points[:, 0] + 1j * m.points[:, 1]
    m.point_data["u"] = u
    ts = mesh_proc.harmonic_time_series(m, 8, frequency=50.0)
    assert type(ts) is mesh_io.TimeSeries and len(ts) == 8
    assert ts.times[2] == pytest.approx(2 / 400)
    h = mesh_proc.harmonics_of(ts, 2)
    assert type(h) is mesh_io.Mesh
    assert np.allclose(h.point_data["u_h1"], u) and np.allclose(h.point_data["u_h0"], 0, atol=1e-12)
    path = str(tmp_path / "u.exo")
    mesh_io.write_time_series(path, ts)
    back = mesh_io.read_time_series(path)
    assert len(back) == 8


def test_dft_round_trip_matches_numpy():
    rng = np.random.default_rng(1)
    x = rng.standard_normal((16, 5))
    h = mesh_proc.dft(x, 8)
    ref = np.fft.rfft(x, axis=0) / 16
    ref[1:8] *= 2
    assert np.allclose(h, ref)
    assert np.allclose(mesh_proc.idft(h, 16), x)


def test_solid_bodies_and_orientation():
    g = mesh_proc.generate
    hollow = mesh_proc.merge(g.icosphere(1.0, 2), mesh_proc.flip_orientation(g.icosphere(0.6, 2)))
    inner = g.icosphere(0.3, 2)
    away = mesh_proc.flip_orientation(mesh_proc.transformed(g.icosphere(0.5, 2), shift=[3, 0, 0]))
    m = mesh_proc.merge(mesh_proc.merge(hollow, inner), away)
    b = mesh_proc.solid_bodies(m)
    assert b["num_bodies"] == 3
    assert list(b["body_of_component"]) == [0, 0, 1, 2]
    assert list(b["body_parent"]) == [-1, 0, -1]
    assert list(b["component_flipped"]) == [0, 0, 0, 1] and b["needs_orientation"]
    assert len(b["body_of_cell"]) == sum(len(c.data) for c in m.cells)
    o = mesh_proc.orient_solids(m)
    assert not mesh_proc.solid_bodies(o)["needs_orientation"]
    assert mesh_proc.enclosed_volume(o, 1) == pytest.approx(b["body_volume"][0])


def test_rotation():
    R = mesh_proc.rotation([1, 0, 0], np.pi / 2)
    assert np.allclose(R @ [0, 1, 0], [0, 0, 1])
    t = mesh_proc.transformed(mesh_proc.generate.torus(1.0, 0.3, 24, 8), matrix=R, shift=[0, 0, 1])
    lo, hi = mesh_proc.bounds(t)
    assert np.allclose(lo, [-1.3, -0.3, -0.3]) and np.allclose(hi, [1.3, 0.3, 2.3])
    assert not mesh_proc.solid_bodies(t)["needs_orientation"]
