"""Excitation of the H-psi drivers: wire loops from line meshes (current or voltage driven), driven
rings, and the total / reaction / source parts of the evaluated fields."""
import numpy as np
import pytest

import mesh_bem
from mesh_bem.drivers import eddy3d_hpsi
import mesh_io
import mesh_proc


def circle(center, radius, n=64):
    t = 2 * np.pi * np.arange(n) / n
    return np.column_stack([center[0] + radius * np.cos(t), center[1] + radius * np.sin(t),
                            np.full(n, center[2])])


def line_mesh(loops):
    """A mesh_io line mesh of closed polygons (what a gmsh curve gives)."""
    pts, conn, off = [], [], 0
    for p in loops:
        n = len(p)
        pts.append(p)
        conn += [[off + i, off + (i + 1) % n] for i in range(n)]
        off += n
    return mesh_io.Mesh(np.vstack(pts), [("line", np.array(conn))])


def two_spheres_and_ring():
    g = mesh_proc.generate
    s1 = g.icosphere(0.02, 2, [-0.03, 0, 0], inside=1)
    s2 = g.icosphere(0.02, 2, [0.03, 0, 0], inside=2)
    ring = g.torus(0.08, 0.008, 32, 8, inside=3)
    return mesh_proc.merge(mesh_proc.merge(s1, s2), ring)


CONDUCTORS = [dict(domain=1, sigma=5.8e7, name="left"), dict(domain=2, sigma=1e6, name="right"),
              dict(domain=3, sigma=5.8e7, name="ring")]


def test_wire_loops_from_line_mesh():
    a, b = circle((0, 0, 0.02), 0.06), circle((0, 0, -0.02), 0.06, 40)
    loops = mesh_bem.wire_loops(line_mesh([a, b]))
    assert len(loops) == 2 and loops[0].shape == (64, 3) and loops[1].shape == (40, 3)
    assert np.allclose(loops[0], a)


@pytest.mark.slow  # a full eddy current solve: skipped in CI (-m "not slow")
def test_voltage_driven_coil_and_field_parts(tmp_path):
    mesh = two_spheres_and_ring()
    coil = mesh_bem.wire_loops(line_mesh([circle((0, 0, 0.02), 0.06)]))[0]
    f = 1000.0
    # wire terminal quantities and voltage drive: the C++ driver
    s1 = mesh_bem.cpp_drivers.eddy3d_hpsi(mesh, mesh_bem.EddyScene(
        f, CONDUCTORS, wires=[dict(points=coil, current=10.0, radius=1e-3, resistance=0.05, name="coil")]))
    w1 = s1["wires"][0]
    assert w1["name"] == "coil" and abs(w1["current"] - 10) < 1e-12
    assert w1["impedance"].real > 0.05 and w1["impedance"].imag > 0  # resistive losses + inductance
    assert s1["genus"] == 1 and s1["handle_domains"] == [3]
    # the same circuit driven by its voltage: current 10 A again
    s2 = mesh_bem.cpp_drivers.eddy3d_hpsi(mesh, mesh_bem.EddyScene(
        f, CONDUCTORS, wires=[dict(points=coil, voltage=w1["voltage"], radius=1e-3, resistance=0.05)]))
    assert abs(s2["wires"][0]["current"] - 10) < 1e-6
    for a, b in zip(s1["conductors"], s2["conductors"]):
        assert abs(a["loss_W"] - b["loss_W"]) < 1e-9 * a["loss_W"]
    # total = source + reaction (air and inside a sphere); the source part is the coil alone
    pts = np.array([[0.0, 0.0, 0.05], [-0.03, 0.0, 0.0]])
    tot, rea, src = (s2.fields(pts, part=p) for p in ("total", "reaction", "source"))
    assert list(tot["domain"]) == [0, 1]
    assert np.allclose(tot["H"], rea["H"] + src["H"], rtol=1e-10, atol=1e-12)
    assert np.allclose(tot["E"], src["E"])  # E is always total
    alone = eddy3d_hpsi.run(mesh, mesh_bem.EddyScene(f, CONDUCTORS, wires=[dict(points=coil, current=10.0)]))
    assert np.allclose(src["H"][0], alone.fields(pts[:1], part="source")["H"][0], rtol=1e-6)
    # saved and loaded: the solved coil current comes back with the source
    path = str(tmp_path / "r.vtu")
    s2.save(path)
    again = mesh_bem.load_solution(path)
    assert np.allclose(again.fields(pts, part="source")["H"], src["H"], rtol=1e-9)


def test_voltage_driven_wires_python_matches_cpp():
    """The circuit equations of the Python H-psi driver (superposition of unit wire currents) give the
    C++ driver's currents, fluxes and losses: one voltage-driven and one current-driven wire."""
    mesh = mesh_proc.generate.icosphere(0.02, 1, [0, 0, 0], inside=1)
    wires = [dict(points=circle((0, 0, 0.02), 0.04, 32), voltage=0.3 + 0.1j, resistance=0.05, name="v"),
             dict(points=circle((0, 0, -0.03), 0.03, 24), current=4.0)]
    scene = mesh_bem.EddyScene(1000.0, [dict(domain=1, sigma=5.8e7)], uniform_H=(0, 0, 50), wires=wires)
    a, b = mesh_bem.cpp_drivers.eddy3d_hpsi(mesh, scene), eddy3d_hpsi.run(mesh, scene)
    for wa, wb in zip(a["wires"], b["wires"]):
        for key in ("current", "voltage", "flux"):
            assert abs(wa[key] - wb[key]) < 1e-10 * abs(wa[key])
    assert abs(b["wires"][0]["voltage"] - (0.3 + 0.1j)) < 1e-12
    assert abs(a["conductors"][0]["loss_W"] - b["conductors"][0]["loss_W"]) < 1e-10 * a["conductors"][0]["loss_W"]
    p = np.array([[0.0, 0.0, 0.05]])
    assert np.allclose(a.fields(p)["H"], b.fields(p)["H"], rtol=1e-10)


def test_driven_ring():
    mesh = mesh_proc.generate.torus(0.1, 0.01, 32, 8)
    s = eddy3d_hpsi.run(mesh, mesh_bem.EddyScene(10.0, [dict(domain=1, sigma=5.8e7, current=2.0, axis=(0, 0, 1))]))
    sign = np.sign(s["handle_axes"][0][2])
    assert abs(sign * s["handle_currents"][0] - 2.0) < 1e-10
    H = s.fields(np.array([[0.0, 0.0, 0.0]]))["H"][0]
    assert abs(H[2].real - 2.0 / (2 * 0.1)) < 0.03 * 10  # thin ring: I / (2 R) = 10 A/m
