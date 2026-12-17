"""pytest suite for the Python bindings (fast cases only; the C++ tests cover accuracy)."""
import os
import sys

import numpy as np
import pytest

import mesh_bem  # noqa: E402  (PYTHONPATH=build/nob/<profile>/python)
import mesh_proc  # noqa: E402
from mesh_bem.drivers import eddy2d, eddy3d_hpsi  # noqa: E402


def test_mesh_roundtrip(tmp_path):
    m = mesh_bem.Mesh(mesh_proc.generate.icosphere(1.0, 2))
    assert m.nodes.shape == (m.num_nodes, 3)
    m2 = mesh_bem.Mesh(m.nodes, m.cells[:, :3].copy(), m.dom_minus, m.dom_plus)
    assert m2.num_cells == m.num_cells
    path = str(tmp_path / "s.vtu")
    mesh_bem.write_mesh(path, m, point_data={"z": m.nodes[:, 2].copy()},
                     cell_data={"c": np.arange(m.num_cells, dtype=complex)})
    r = mesh_bem.read_mesh(path)
    assert r.num_nodes == m.num_nodes


def test_single_layer_sphere():
    # unit sphere, constant density: V 1 = 1 on the surface, so 1^T V 1 = int 1 = 4 pi
    surf = mesh_bem.Surface(mesh_proc.generate.icosphere(1.0, 3))
    V = mesh_bem.assemble("V", surf.P0(), surf.P0(), compression=mesh_bem.Dense()).dense()
    one = np.ones(V.shape[1])
    assert abs((one @ V.real @ one) / (4 * np.pi) - 1.0) < 0.01


def test_hmatrix_matvec():
    surf = mesh_bem.Surface(mesh_proc.generate.icosphere(1.0, 3))
    P0 = surf.P0()
    V = mesh_bem.assemble("V", P0, P0, compression=mesh_bem.Dense()).dense()
    H = mesh_bem.assemble("V", P0, P0, compression=mesh_bem.HMatrix(eps=1e-7))
    assert H.hmatrix_stats["compression"] < 1.0
    x = np.random.default_rng(0).standard_normal(V.shape[1]) + 0j
    assert np.linalg.norm(H @ x - V @ x) < 1e-5 * np.linalg.norm(V @ x)


def test_eddy2d_round_wire():
    from scipy.special import iv
    a, sigma, f = 0.01, 5.8e7, 1000.0
    w = 2 * np.pi * f
    mu0 = 4e-7 * np.pi
    gamma = np.sqrt(1j * w * mu0 * sigma)
    Zi = gamma * iv(0, gamma * a) / (2 * np.pi * a * sigma * iv(1, gamma * a))
    r = eddy2d.run(mesh_proc.generate.circle(a, 128), mesh_bem.Eddy2DScene(f, [dict(domain=1, sigma=sigma, current=1.0)]))
    Z = r["conductors"][0]["impedance_per_m"]
    assert abs(Z.real - Zi.real) / Zi.real < 1e-3


def test_eddy3d_sphere_and_topology():
    m = mesh_proc.generate.icosphere(0.05, 2)
    r = eddy3d_hpsi.run(m, mesh_bem.EddyScene(2000.0, [dict(domain=1, sigma=1e6)], uniform_H=(0, 0, 1)))
    assert r["conductors"][0]["loss_W"] > 0
    t = mesh_proc.generate.torus(1.0, 0.3, 24, 8)
    assert mesh_proc.surface_topology(t).components()[0]["genus"] == 1
    c = mesh_proc.surface_cohomology(t)
    assert c["genus"] == 1 and len(mesh_proc.classify_loops(t, c)["current_fields"]) == 1


def test_eddy3d_free_space_evaluation(tmp_path):
    m = mesh_proc.generate.icosphere(0.05, 2)
    sol = eddy3d_hpsi.run(m, mesh_bem.EddyScene(2000.0, [dict(domain=1, sigma=1e6)], coils=[(0, 0, 0.1, 0, 0, 1, 0.075, 1.0)]))
    pts = np.array([[0.0, 0.0, 0.15], [0.01, 0.0, 0.0]])
    f = sol.fields(pts)
    assert list(f["domain"]) == [0, 1]
    assert f["H"].shape == (2, 3) and abs(f["H"][0, 2]) > 0 and abs(f["J"][1]).max() > 0
    c = sol.coil_circle((0, 0, 0.12), (0, 0, 1), 0.05)
    path = str(tmp_path / "r.vtu")
    sol.save(path)
    again = mesh_bem.load_solution(path)
    assert np.allclose(again.fields(pts)["H"], f["H"])
    assert abs(again.coil_circle((0, 0, 0.12), (0, 0, 1), 0.05)["flux"] - c["flux"]) < 1e-12 * abs(c["flux"])


def test_run_command(tmp_path):
    out = str(tmp_path / "c.vtu")
    s = mesh_bem.run("generate", shape="circle", radius=0.5, n=32, out=out)
    assert s["cells"] == 32
    info = mesh_bem.run("info", mesh=out)
    assert info["dim"] == 2
    with pytest.raises(RuntimeError):
        mesh_bem.run("generate", shape="nonsense")
