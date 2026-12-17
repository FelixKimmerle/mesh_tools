"""The Python and C++ drivers compose the same formulation from the same building blocks: they must
agree to rounding (genus 0) or to the quadrature of the Faraday loops (handles)."""
import numpy as np
import pytest

import mesh_bem as bem
import mesh_proc
from mesh_bem.drivers import eddy3d_hpsi

CASES = {
    "sphere_uniform": (lambda: mesh_proc.generate.icosphere(0.05, 2),
                       lambda: bem.EddyScene(2000.0, [dict(domain=1, sigma=1e6)], uniform_H=(0, 0, 1)), 1e-12),
    "sphere_impedance": (lambda: mesh_proc.generate.icosphere(0.05, 2),
                         lambda: bem.EddyScene(2e5, [dict(domain=1, sigma=5.8e7, impedance_bc=True)],
                                               uniform_H=(0, 0, 1)), 1e-12),
    "ring_axial": (lambda: mesh_proc.generate.torus(0.1, 0.01, 32, 8),
                   lambda: bem.EddyScene(10.0, [dict(domain=1, sigma=5.8e7)], uniform_H=(0, 0, 1)), 1e-7),
    "ring_driven": (lambda: mesh_proc.generate.torus(0.1, 0.01, 32, 8),
                    lambda: bem.EddyScene(10.0, [dict(domain=1, sigma=5.8e7, current=2.0, axis=(0, 0, 1))]), 1e-7),
}


@pytest.mark.parametrize("case", list(CASES))
def test_hpsi_python_and_cpp_drivers_agree(case):
    make_mesh, make_scene, tol = CASES[case]
    mesh, scene = make_mesh(), make_scene()
    py = eddy3d_hpsi.run(mesh, scene, compression=bem.Dense())
    cpp = bem.cpp_drivers.eddy3d_hpsi(mesh, scene)
    a, b = py.coefficients, cpp.coefficients
    assert np.linalg.norm(a["e"] - b["e"]) < tol * np.linalg.norm(b["e"])
    assert np.linalg.norm(a["h"] - b["h"]) < tol * np.linalg.norm(b["h"])
    assert np.allclose(a["loop_currents"], b["loop_currents"], rtol=tol, atol=0)
    assert py["conductors"][0]["loss_W"] == pytest.approx(cpp["conductors"][0]["loss_W"], rel=tol)
    pts = np.array([[0.0, 0.0, 0.2], [0.3, 0.1, 0.0]])
    assert np.allclose(py.fields(pts)["B"], cpp.fields(pts)["B"], rtol=max(tol, 1e-9))


def test_hpsi_driver_on_untagged_mesh():
    """A mesh without domain tags (e.g. an STL): the bodies come from the geometry."""
    m = mesh_proc.generate.icosphere(0.05, 2)
    for b in m.cells:
        for key in ("dom_minus", "dom_plus"):
            if key in b.cell_data:
                del b.cell_data[key]
    scene = bem.EddyScene(2000.0, [dict(domain=1, sigma=1e6)], uniform_H=(0, 0, 1))
    ref = eddy3d_hpsi.run(mesh_proc.generate.icosphere(0.05, 2), scene, compression=bem.Dense())
    sol = eddy3d_hpsi.run(m, scene, compression=bem.Dense())
    assert sol["conductors"][0]["loss_W"] == pytest.approx(ref["conductors"][0]["loss_W"], rel=1e-12)


def test_hpsi_driver_cli(tmp_path):
    import mesh_io
    path = str(tmp_path / "s.vtu")
    mesh_io.write(path, mesh_proc.generate.icosphere(0.05, 1))
    out = str(tmp_path / "r.vtu")
    eddy3d_hpsi.main(["--mesh", path, "--frequency", "2000", "--conductor", "domain=1,sigma=1e6",
                      "--uniform-H", "0,0,1", "--out", out])
    loaded = bem.load_solution(out)
    assert abs(loaded.fields(np.array([[0.0, 0.0, 0.2]]), part="reaction")["H"][0, 2]) > 0


def test_ephi_sphere_matches_exact_and_hpsi():
    """E-phi and H-psi converge to the same exact solution; they agree better than either agrees with it."""
    from mesh_bem.drivers import eddy3d_ephi
    a, sigma, f = 0.05, 1e6, 2000.0
    exact = bem.reference.sphere_in_uniform_field(a, sigma, 1.0, 2 * np.pi * f, 1.0)
    z = np.array([[0.0, 0.0, 4 * a]])
    Hx = exact.H_reaction(z)[0, 2]
    errors = []
    for level in (2, 3):
        m = mesh_proc.generate.icosphere(a, level)
        scene = bem.EddyScene(f, [dict(domain=1, sigma=sigma)], uniform_H=(0, 0, 1))
        e = eddy3d_ephi.run(m, scene, compression=bem.Dense())
        h = eddy3d_hpsi.run(m, scene, compression=bem.Dense())
        He, Hh = e.fields(z, part="reaction")["H"][0, 2], h.fields(z, part="reaction")["H"][0, 2]
        errors.append(abs(He - Hx) / abs(Hx))
        assert abs(He - Hh) < 0.1 * abs(He - Hx)
        assert e["conductors"][0]["loss_W"] == pytest.approx(h["conductors"][0]["loss_W"], rel=1e-3)
    assert errors[1] < 0.3 * errors[0] and errors[1] < 0.015  # O(h^2)


def test_ephi_ring_needs_no_classification():
    """Genus 1: E-phi uses both cohomology fields (no inside / outside classification) and agrees with
    H-psi (which needs it)."""
    from mesh_bem.drivers import eddy3d_ephi
    m = mesh_proc.generate.torus(0.1, 0.01, 48, 12)
    scene = bem.EddyScene(10.0, [dict(domain=1, sigma=5.8e7)], uniform_H=(0, 0, 1))
    e = eddy3d_ephi.run(m, scene, compression=bem.Dense())
    h = eddy3d_hpsi.run(m, scene, compression=bem.Dense())
    pts = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, 0.05]])
    Be, Bh = e.fields(pts)["B"], h.fields(pts)["B"]
    assert np.linalg.norm(Be - Bh) < 5e-3 * np.linalg.norm(Bh)
    assert e["conductors"][0]["loss_W"] == pytest.approx(h["conductors"][0]["loss_W"], rel=0.02)


@pytest.mark.parametrize("case", ["sphere_uniform", "ring_axial"])
def test_ephi_python_and_cpp_drivers_agree(case):
    from mesh_bem.drivers import eddy3d_ephi
    make_mesh, make_scene, _ = CASES[case]
    mesh, scene = make_mesh(), make_scene()
    py = eddy3d_ephi.run(mesh, scene, compression=bem.Dense())
    cpp = bem.cpp_drivers.eddy3d_ephi(mesh, scene)
    a, b = py.coefficients, cpp.coefficients
    assert np.linalg.norm(a["e"] - b["e"]) < 1e-12 * np.linalg.norm(b["e"])
    assert np.linalg.norm(a["h"] - b["h"]) < 1e-12 * np.linalg.norm(b["h"])


def test_compare_driver_differences_shrink():
    """The two formulations on the same sphere: every gauge-invariant difference is small and shrinks
    under refinement (both are discretisations of the same fields)."""
    from mesh_bem.drivers import eddy3d_compare
    scene = bem.EddyScene(2000.0, [dict(domain=1, sigma=1e6)], uniform_H=(0.2, 0, 1))
    rows, rates = eddy3d_compare.convergence(mesh_proc.generate.icosphere(0.05, 2), scene, refine=1)
    for key in ["n_x_E (surface L2)", "H_t (surface L2)", "E (inside points)"]:
        assert rows[-1][key] < rows[0][key] < 0.02, key
    # losses and the far field already agree to ~1e-4 / ~1e-6: both approach the same values, not
    # necessarily monotonically at that level
    assert max(r["losses"] for r in rows) < 1e-3
    assert max(r["B (air points)"] for r in rows) < 1e-4
    ring = bem.EddyScene(10.0, [dict(domain=1, sigma=5.8e7)], uniform_H=(0, 0.3, 1))
    m, hp, ep = eddy3d_compare.compare(mesh_proc.generate.torus(0.1, 0.01, 32, 8), ring, compression=bem.Dense())
    assert m["handle currents"] < 0.02 and m["H-psi currents vs its unknowns"] < 1e-12
