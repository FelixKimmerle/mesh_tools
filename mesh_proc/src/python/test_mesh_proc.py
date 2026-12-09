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
