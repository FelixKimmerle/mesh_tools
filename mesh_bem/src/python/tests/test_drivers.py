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
