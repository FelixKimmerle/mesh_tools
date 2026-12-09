"""Tests of the mesh_io Python module.

Run directly or with pytest:
    PYTHONPATH=build/nob/release/python python3 mesh_io/src/python/test_mesh_io.py
    pytest mesh_io/src/python/test_mesh_io.py

Scratch files go to <repository>/tmp/.
"""
import gc
import sys
from pathlib import Path

import numpy as np

import mesh_io

ROOT = Path(__file__).resolve().parents[3]
T = str(ROOT / "mesh_io" / "test_meshes") + "/"
OUT = ROOT / "tmp" / "mesh_io_python_test"


def run_checks() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    fails = 0

    def check(ok: bool, what: str) -> None:
        nonlocal fails
        print(("[ok]  " if ok else "[FAIL]") + " " + what)
        fails += not ok

    m = mesh_io.read(T + "vtk_testing/elements.vtu")
    p = m.points
    check(p.shape == (112, 3) and p.dtype == np.float32, f"points view {p.shape} {p.dtype}")
    pd = m.point_data
    check("pointCVectors_i" in pd and pd["pointCVectors_i"].shape == (112, 3), "point vector field (n,3)")
    check(pd["pointScalars"].ndim == 1, "scalar field 1D")
    check(abs(np.linalg.norm(pd["pointCVectors_i"], axis=1).max() - 194.33615119) < 1e-3, "values match VTK range")
    check(sorted(pd.keys()) == list(pd) and len(pd) == 6, "keys / iter / len")
    blocks = m.cell_blocks
    check([b.meshio_type for b in blocks][:2] == ["triangle", "vertex"], "meshio types")
    c = blocks[0].connectivity
    check(c.shape == (4, 3) and c.dtype == np.int64, f"connectivity view {c.shape} {c.dtype}")

    # Views stay valid after the mesh variable is gone (owner keeps it alive)
    arr = mesh_io.read(T + "vtk_testing/elements.vtu").point_data["pointScalars"]
    gc.collect()
    _junk = [np.ones(10**5) for _ in range(20)]
    check(arr.max() == 112.0 and arr.min() == 0.0, "view survives the mesh object")

    # Views are live: writes go into the mesh
    p[0, 0] = 123.0
    check(m.points[0, 0] == 123.0, "points view is writable / live")

    # Assign new data (dtype preserved), complex, int8
    m.point_data["T"] = np.arange(112, dtype=np.int8)
    m.point_data["Z"] = (np.arange(112) + 1j * np.arange(112)).astype(np.complex128)
    check(
        m.point_data["T"].dtype == np.int8 and m.point_data["Z"].dtype == np.complex128,
        "assign keeps dtype (int8, complex)",
    )
    del m.point_data["T"]
    check("T" not in m.point_data, "delete field")
    b0 = m.cell_blocks[0]
    b0.cell_data["id"] = np.array([1, 2, 3, 4], dtype=np.int32)
    check(list(m.cell_blocks[0].cell_data["id"]) == [1, 2, 3, 4], "cell data assignment is live")

    # Build a mesh from numpy, write, read back
    pts = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=np.float64)
    new = mesh_io.Mesh(pts, [("tetra", np.array([[0, 1, 2, 3]]))])
    new.point_data["x"] = pts[:, 0].copy()
    new.cell_blocks[0].cell_data["mat"] = np.array([7], dtype=np.int32)
    new.write(str(OUT / "out.vtu"), format="appended", compress=True)
    back = mesh_io.read(str(OUT / "out.vtu"))
    check(back.cell_blocks[0].element_type == "Tetrahedron" and back.cell_blocks[0].num_cells == 1, "round trip cells")
    check(
        np.allclose(back.points, pts) and np.allclose(back.point_data["x"], pts[:, 0]),
        "round trip points / point data",
    )
    check(back.cell_blocks[0].cell_data["mat"][0] == 7, "round trip cell data")
    back.add_cells("triangle", np.array([[0, 1, 2]], dtype=np.int32), "skin")
    check(back.cell_blocks[1].name == "skin" and back.cell_blocks[1].connectivity.dtype == np.int32, "add_cells")
    back.points = pts.astype(np.float32)
    check(back.points.dtype == np.float32, "replace points (float32)")

    # Verify CellDataMap supports None for sparse per-block fields
    back.cell_data["vol_only"] = [np.array([42], dtype=np.int32), None]
    check(
        back.cell_data["vol_only"][0][0] == 42 and back.cell_data["vol_only"][1] is None,
        "CellDataMap supports None entries",
    )

    try:
        mesh_io.Mesh(pts, [("tetra", np.array([[0, 1, 2]]))])
        check(False, "bad connectivity rejected")
    except ValueError:
        check(True, "bad connectivity rejected")

    try:
        mesh_io.Mesh(pts, [("tetra", np.zeros((1, 1, 4), dtype=np.int64))])
        check(False, "3D connectivity rejected")
    except ValueError:
        check(True, "3D connectivity rejected")

    try:
        m.point_data["bad"] = np.array(["a"])
        check(False, "bad dtype rejected")
    except TypeError:
        check(True, "bad dtype rejected")

    f = m.field_data
    check("Name" in f, "field data")
    return fails


def test_mesh_io() -> None:
    assert run_checks() == 0


def test_surface_formats_refuse_volume_only_meshes(tmp_path):
    # STL / OBJ hold surfaces: a tetra mesh is an error (not an empty file), mixed meshes keep
    # their surface cells
    import pytest
    pts = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=float)
    tet = mesh_io.Mesh(pts, [("tetra", [[0, 1, 2, 3]])])
    for ext in ("stl", "obj"):
        with pytest.raises(ValueError, match="extract_surface"):
            mesh_io.write(str(tmp_path / f"t.{ext}"), tet)
    mixed = mesh_io.Mesh(pts, [("tetra", [[0, 1, 2, 3]]), ("triangle", [[0, 2, 1], [0, 1, 3]])])
    mesh_io.write(str(tmp_path / "m.stl"), mixed)
    assert len(mesh_io.read(str(tmp_path / "m.stl")).cells_dict["triangle"]) == 2


if __name__ == "__main__":
    sys.exit(run_checks())

