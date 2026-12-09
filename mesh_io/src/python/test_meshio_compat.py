"""Drop-in compatibility tests for mesh_io against nschloe/meshio and VTK.

    PYTHONPATH=build/nob/debug/python python3 mesh_io/src/python/test_meshio_compat.py

Cross-tests against `meshio` (nschloe/meshio) and `vtkmodules.vtkIOXML` when
available in the active Python environment. Exits with the number of failures.
"""
import sys
from pathlib import Path

import numpy as np

import mesh_io

try:
    import meshio as ref_meshio
except ImportError:
    ref_meshio = None

try:
    from vtkmodules.vtkCommonCore import vtkPoints
    from vtkmodules.vtkCommonDataModel import (
        VTK_HEXAHEDRON,
        VTK_LINE,
        VTK_PYRAMID,
        VTK_QUAD,
        VTK_TETRA,
        VTK_TRIANGLE,
        VTK_VERTEX,
        vtkUnstructuredGrid,
    )
    from vtkmodules.vtkIOExodus import vtkExodusIIReader
    from vtkmodules.vtkIOXML import vtkXMLUnstructuredGridReader, vtkXMLUnstructuredGridWriter

    HAS_VTK = True
except ImportError:
    HAS_VTK = False

ROOT = Path(__file__).resolve().parents[3]

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "tmp" / "mesh_io_compat_test"


def run_checks() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    fails = 0

    def check(ok: bool, what: str) -> None:
        nonlocal fails
        print(("[ok]  " if ok else "[FAIL]") + " " + what)
        if not ok:
            fails += 1

    # ---------------------------------------------------------------------------
    # 1. Drop-in nschloe/meshio Python API
    # ---------------------------------------------------------------------------
    pts_2d = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
    quad_cyclic = [[0, 1, 2, 3]]
    m2d = mesh_io.Mesh(
        pts_2d,
        {"quad": quad_cyclic},
        point_data={"p": [10.0, 20.0, 30.0, 40.0]},
        cell_data={"mat": [[7]]},
        field_data={"freq": [50.0]},
    )
    check(m2d.points.shape == (4, 3) and np.allclose(m2d.points[:, 2], 0.0), "2D points padded to (n, 3)")
    check(len(m2d.cells) == 1 and m2d.cells[0].type == "quad" and len(m2d.cells[0]) == 1, "Mesh.cells & CellBlock.type")
    check(m2d.cells[0].dim == 2, "CellBlock.dim == 2 for quad")
    check(m2d.cells[0].data.tolist() == [[0, 1, 2, 3]], "CellBlock.data uses cyclic VTK/meshio order")
    check(m2d.cells[0].connectivity.tolist() == [[0, 1, 3, 2]], "CellBlock.connectivity exposes raw prism order")
    check(mesh_io.to_vtk_order("quad") == [0, 1, 3, 2], "to_vtk_order('quad')")
    check(m2d.cells_dict["quad"].tolist() == [[0, 1, 2, 3]], "Mesh.cells_dict")
    check(m2d.get_cells_type("quad").tolist() == [[0, 1, 2, 3]], "Mesh.get_cells_type existing")
    check(m2d.get_cells_type("tetra").shape == (0, 4), "Mesh.get_cells_type absent returns empty (0, k)")
    check("mat" in m2d.cell_data and m2d.cell_data["mat"][0].tolist() == [7], "Mesh.cell_data meshio layout")
    check(m2d.cell_data_dict["mat"]["quad"].tolist() == [7], "Mesh.cell_data_dict")
    check(m2d.get_cell_data("mat", "quad").tolist() == [7], "Mesh.get_cell_data")

    # Non-contiguous slice without .copy()
    m2d.point_data["x_slice"] = m2d.points[:, 0]
    check(np.allclose(m2d.point_data["x_slice"], [0.0, 1.0, 1.0, 0.0]), "non-contiguous slice accepted without .copy()")

    # CellBlock constructor + PathLike + both write() argument orders + write_points_cells
    cb = mesh_io.CellBlock("quad", np.array([[0, 1, 2, 3]], dtype=np.int32))
    m_cb = mesh_io.Mesh(m2d.points, [cb])
    p1 = OUT / "api_order1.vtu"
    p2 = OUT / "api_order2.vtu"
    p3 = OUT / "api_wpc.vtu"
    mesh_io.write(p1, m_cb, binary=True, compression="zlib")  # meshio arg order + kwargs
    mesh_io.write(m_cb, p2, format="binary", compress=False)  # legacy arg order
    mesh_io.write_points_cells(p3, m2d.points, [("quad", quad_cyclic)], point_data={"p": m2d.point_data["p"]})
    for label, p in [("write(path, mesh)", p1), ("write(mesh, path)", p2), ("write_points_cells", p3)]:
        r = mesh_io.read(p)
        check(r.cells_dict["quad"].tolist() == [[0, 1, 2, 3]], f"{label}: quad round-trip")

    # Deep copy independence
    m_copy = m2d.copy()
    m_copy.points[0, 0] = 999.0
    check(m2d.points[0, 0] == 0.0, "Mesh.copy() is independent")

    # Complex point/cell/field data round-trip
    m_cplx = mesh_io.Mesh(
        m2d.points,
        [("quad", quad_cyclic)],
        point_data={"z_pt": np.array([1 + 2j, 3 - 4j, 5 + 0j, 0 - 1j], dtype=np.complex128)},
        cell_data={"z_cell": [np.array([7 + 8j], dtype=np.complex128)]},
        field_data={"z_fld": np.array([1.5 - 2.5j], dtype=np.complex128)},
    )
    p_cplx = OUT / "complex_all.vtu"
    mesh_io.write(p_cplx, m_cplx, format="binary", compress=True)
    r_cplx = mesh_io.read(p_cplx, merge_complex=True)
    check(
        np.allclose(r_cplx.point_data["z_pt"], m_cplx.point_data["z_pt"])
        and np.allclose(r_cplx.cell_data["z_cell"][0], m_cplx.cell_data["z_cell"][0])
        and np.allclose(r_cplx.field_data["z_fld"], m_cplx.field_data["z_fld"]),
        "complex point_data, cell_data, and field_data merge_complex round-trip",
    )

    # ---------------------------------------------------------------------------
    # 2. Mixed element mesh (all non-wedge linear types + > 32 KiB compressed data)
    # ---------------------------------------------------------------------------
    rng = np.random.default_rng(1234)
    n_large = 3200  # > 32 KiB for Float64 points (76.8 KB -> 3 zlib blocks)
    large_pts = rng.random((n_large, 3))
    # Ensure first 8 points form a unit cube so quad/pyramid/hex are non-degenerate
    large_pts[:8] = [
        [0, 0, 0],
        [1, 0, 0],
        [1, 1, 0],
        [0, 1, 0],
        [0, 0, 1],
        [1, 0, 1],
        [1, 1, 1],
        [0, 1, 1],
    ]
    mixed_cells = [
        ("vertex", np.array([[0], [1]], dtype=np.int64)),
        ("line", np.array([[0, 1], [1, 2]], dtype=np.int64)),
        ("triangle", np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int64)),
        ("quad", np.array([[0, 1, 2, 3], [4, 5, 6, 7]], dtype=np.int64)),
        ("tetra", np.arange(8, 8 + 4 * 500, dtype=np.int64).reshape(-1, 4)),
        ("pyramid", np.array([[0, 1, 2, 3, 4]], dtype=np.int64)),
        ("hexahedron", np.array([[0, 1, 2, 3, 4, 5, 6, 7]], dtype=np.int64)),
    ]
    pd_mixed = {
        "scalar_f64": np.linspace(-1.0, 1.0, n_large),
        "vec_f32": rng.random((n_large, 3)).astype(np.float32),
        "tag_i32": np.arange(n_large, dtype=np.int32),
    }
    cd_mixed = {
        "block_id": [np.full(len(c), i + 1, dtype=np.int32) for i, (_, c) in enumerate(mixed_cells)],
        "flux": [rng.random((len(c), 2)) for _, c in mixed_cells],
    }
    m_mixed = mesh_io.Mesh(large_pts, mixed_cells, point_data=pd_mixed, cell_data=cd_mixed)


    # ---------------------------------------------------------------------------
    # 3. Direct cross-check against nschloe/meshio
    # ---------------------------------------------------------------------------
    if ref_meshio is None:
        print("[skip] nschloe/meshio not installed")
    else:
        # 3a. mesh_io writes -> nschloe/meshio reads
        for fmt, comp in [("ascii", False), ("binary", False), ("binary", True)]:
            for ht in ("UInt32", "UInt64"):
                path = OUT / f"mi_to_ref_{fmt}_{comp}_{ht}.vtu"
                mesh_io.write(path, m_mixed, format=fmt, compress=comp, header_type=ht)
                rm = ref_meshio.read(path)
                pts_ok = np.allclose(rm.points, large_pts, rtol=1e-10, atol=1e-10)
                cells_ok = all(
                    np.array_equal(rm.cells_dict[ctype], conn) for ctype, conn in mixed_cells
                )
                pd_ok = (
                    rm.point_data["scalar_f64"].shape == (n_large,)
                    and np.allclose(rm.point_data["scalar_f64"], pd_mixed["scalar_f64"], rtol=1e-10)
                    and rm.point_data["vec_f32"].shape == (n_large, 3)
                    and np.allclose(rm.point_data["vec_f32"], pd_mixed["vec_f32"], rtol=1e-5)
                    and np.array_equal(rm.point_data["tag_i32"], pd_mixed["tag_i32"])
                )
                cd_ok = all(
                    np.array_equal(rm.cell_data_dict["block_id"][ctype], cd_mixed["block_id"][i])
                    and np.allclose(rm.cell_data_dict["flux"][ctype], cd_mixed["flux"][i], rtol=1e-10)
                    for i, (ctype, _) in enumerate(mixed_cells)
                )
                check(pts_ok and cells_ok and pd_ok and cd_ok, f"mesh_io -> nschloe/meshio ({fmt} comp={comp} {ht})")

        # 3b. nschloe/meshio writes -> mesh_io reads
        ref_m = ref_meshio.Mesh(large_pts, mixed_cells, point_data=pd_mixed, cell_data=cd_mixed)
        for binary, comp in [(False, None), (True, None), (True, "zlib")]:
            for ht in ("UInt32", "UInt64"):
                path = OUT / f"ref_to_mi_{binary}_{comp}_{ht}.vtu"
                ref_meshio.write(path, ref_m, binary=binary, compression=comp, header_type=ht)
                got = mesh_io.read(path)
                pts_ok = np.allclose(got.points, large_pts, rtol=1e-10, atol=1e-10)
                cells_ok = all(
                    np.array_equal(got.cells_dict[ctype], conn) for ctype, conn in mixed_cells
                )
                pd_ok = (
                    np.allclose(got.point_data["scalar_f64"], pd_mixed["scalar_f64"], rtol=1e-10)
                    and np.allclose(got.point_data["vec_f32"], pd_mixed["vec_f32"], rtol=1e-5)
                    and np.array_equal(got.point_data["tag_i32"], pd_mixed["tag_i32"])
                )
                cd_ok = all(
                    np.array_equal(got.cell_data_dict["block_id"][ctype], cd_mixed["block_id"][i])
                    and np.allclose(got.cell_data_dict["flux"][ctype], cd_mixed["flux"][i], rtol=1e-10)
                    for i, (ctype, _) in enumerate(mixed_cells)
                )
                check(pts_ok and cells_ok and pd_ok and cd_ok, f"nschloe/meshio -> mesh_io (bin={binary} comp={comp} {ht})")


    # ---------------------------------------------------------------------------
    # 4. Direct cross-check against VTK (including appended compressed & raw)
    # ---------------------------------------------------------------------------
    if not HAS_VTK:
        print("[skip] vtkmodules.vtkIOXML not installed")
    else:
        expected_cells = sum(len(c) for _, c in mixed_cells)
        for fmt in ("ascii", "binary", "appended"):
            for comp in (False, True):
                if fmt == "ascii" and comp:
                    continue
                for ht in ("UInt32", "UInt64"):
                    path = OUT / f"mi_to_vtk_{fmt}_{comp}_{ht}.vtu"
                    mesh_io.write(path, m_mixed, format=fmt, compress=comp, header_type=ht)
                    r = vtkXMLUnstructuredGridReader()
                    r.SetFileName(str(path))
                    r.Update()
                    ug = r.GetOutput()
                    ok = (
                        ug.GetNumberOfPoints() == n_large
                        and ug.GetNumberOfCells() == expected_cells
                        and ug.GetPointData().GetNumberOfArrays() == 3
                        and ug.GetCellData().GetNumberOfArrays() == 2
                    )
                    # Spot check quad cell node order in VTK (cell index 6 = first quad)
                    if ok:
                        qcell = ug.GetCell(6)
                        qids = [qcell.GetPointId(k) for k in range(qcell.GetNumberOfPoints())]
                        ok = qids == [0, 1, 2, 3]
                    check(ok, f"mesh_io -> VTK ({fmt} comp={comp} {ht})")

        # VTK writes -> mesh_io reads (all 4 VTK modes including raw appended)
        vtk_type_map = {
            "vertex": VTK_VERTEX,
            "line": VTK_LINE,
            "triangle": VTK_TRIANGLE,
            "quad": VTK_QUAD,
            "tetra": VTK_TETRA,
            "pyramid": VTK_PYRAMID,
            "hexahedron": VTK_HEXAHEDRON,
        }
        ug = vtkUnstructuredGrid()
        vpts = vtkPoints()
        for p in large_pts:
            vpts.InsertNextPoint(p)
        ug.SetPoints(vpts)
        for ctype, conn in mixed_cells:
            vt = vtk_type_map[ctype]
            for row in conn:
                ug.InsertNextCell(vt, len(row), row.tolist())

        for mode in ("Ascii", "Binary", "AppendedBase64", "AppendedRaw"):
            for comp in (False, True):
                if mode == "Ascii" and comp:
                    continue
                path = OUT / f"vtk_to_mi_{mode}_{comp}.vtu"
                w = vtkXMLUnstructuredGridWriter()
                w.SetFileName(str(path))
                w.SetInputData(ug)
                if mode == "Ascii":
                    w.SetDataModeToAscii()
                elif mode == "Binary":
                    w.SetDataModeToBinary()
                elif mode == "AppendedBase64":
                    w.SetDataModeToAppended()
                    w.EncodeAppendedDataOn()
                else:
                    w.SetDataModeToAppended()
                    w.EncodeAppendedDataOff()
                if comp:
                    w.SetCompressorTypeToZLib()
                else:
                    w.SetCompressorTypeToNone()
                w.Write()
                got = mesh_io.read(path)
                pts_ok = np.allclose(got.points, large_pts, rtol=1e-6)
                cells_ok = all(np.array_equal(got.cells_dict[ctype], conn) for ctype, conn in mixed_cells)
                check(pts_ok and cells_ok, f"VTK -> mesh_io ({mode} comp={comp})")

    # ---------------------------------------------------------------------------
    # 5. Exodus II single-mesh & time-series tests (Python API + meshio + VTK)
    # ---------------------------------------------------------------------------
    exo_pts = np.array(
        [
            [0, 0, 0],
            [1, 0, 0],
            [1, 1, 0],
            [0, 1, 0],
            [0, 0, 1],
            [1, 0, 1],
            [1, 1, 1],
            [0, 1, 1],
        ],
        dtype=np.float64,
    )
    exo_cells = [
        ("hexahedron", np.array([[0, 1, 2, 3, 4, 5, 6, 7]], dtype=np.int64)),
        ("quad", np.array([[4, 5, 6, 7]], dtype=np.int64)),
    ]
    exo_ts_path = OUT / "py_timeseries.exo"
    ts_times = [0.0, 0.5, 1.0, 2.0]

    # Streaming writer (meshio.TimeSeriesWriter-compatible pattern)
    with mesh_io.TimeSeriesWriter(exo_ts_path, compression_level=1) as writer:
        writer.write_points_cells(exo_pts, exo_cells)
        for t in ts_times:
            writer.write_data(
                t,
                point_data={
                    "temp": np.arange(8, dtype=np.float64) + 10.0 * t,
                    "vel": np.column_stack([np.full(8, t), np.full(8, -t), np.arange(8, dtype=np.float64)]),
                },
                cell_data={
                    "mat": [np.array([1.0 + t]), np.array([2.0 + t])],
                },
                field_data={"energy": np.array([3.5 * t + 1.0])},
            )

    # Streaming random-access reader (meshio.TimeSeriesReader-compatible pattern)
    with mesh_io.TimeSeriesReader(exo_ts_path) as reader:
        r_pts, r_cells = reader.read_points_cells()
        check(np.allclose(r_pts, exo_pts), "Exodus TimeSeriesReader: points")
        check(
            len(r_cells) == 2
            and r_cells[0].type == "hexahedron"
            and r_cells[0].data.tolist() == [[0, 1, 2, 3, 4, 5, 6, 7]]
            and r_cells[1].type == "quad"
            and r_cells[1].data.tolist() == [[4, 5, 6, 7]],
            "Exodus TimeSeriesReader: cells & cyclic node order",
        )
        check(reader.num_steps == 4 and np.allclose(reader.times, ts_times), "Exodus TimeSeriesReader: times")
        # Read steps out of order
        for idx in (3, 1, 0, 2):
            t, pd, cd = reader.read_data(idx)
            want_t = ts_times[idx]
            ok = (
                abs(t - want_t) < 1e-12
                and np.allclose(pd["temp"], np.arange(8, dtype=np.float64) + 10.0 * want_t)
                and pd["vel"].shape == (8, 3)
                and np.allclose(pd["vel"][:, 0], want_t)
                and np.allclose(cd["mat"][0], [1.0 + want_t])
                and np.allclose(cd["mat"][1], [2.0 + want_t])
            )
            check(ok, f"Exodus TimeSeriesReader: random-access step {idx}")

    # Full in-memory TimeSeries round-trip
    ts_mem = mesh_io.read_time_series(exo_ts_path)
    check(len(ts_mem) == 4 and np.allclose(ts_mem.times, ts_times), "read_time_series: in-memory TimeSeries")
    ts_mem.apply_step(2)
    check(np.allclose(ts_mem.mesh.point_data["temp"], np.arange(8) + 10.0 * ts_times[2]), "TimeSeries.apply_step(2)")

    # Single-mesh read with step selector
    m_step2 = mesh_io.read(exo_ts_path, step=2)
    check(np.allclose(m_step2.point_data["temp"], np.arange(8) + 10.0 * ts_times[2]), "mesh_io.read(exo, step=2)")

    # Cross-check Exodus II against nschloe/meshio (both directions!)
    if ref_meshio is not None:
        rm_exo = ref_meshio.read(exo_ts_path)
        check(
            np.allclose(rm_exo.points, exo_pts)
            and np.array_equal(rm_exo.cells_dict["hexahedron"], exo_cells[0][1])
            and np.array_equal(rm_exo.cells_dict["quad"], exo_cells[1][1])
            and np.allclose(rm_exo.point_data["temp"], np.arange(8, dtype=np.float64))
            and rm_exo.point_data["vel"].shape == (8, 3),
            "mesh_io -> nschloe/meshio (Exodus II geometry, blocks, nodal scalar + 3D vector)",
        )

        ref_exo_path = OUT / "ref_written.exo"
        ref_exo_mesh = ref_meshio.Mesh(
            exo_pts,
            exo_cells,
            point_data={
                "u": np.linspace(0.0, 7.0, 8),
                "vX": np.full(8, 1.0),
                "vY": np.full(8, 2.0),
                "vZ": np.full(8, 3.0),
            },
        )
        ref_meshio.write(ref_exo_path, ref_exo_mesh)
        got_exo = mesh_io.read(ref_exo_path)
        check(
            np.allclose(got_exo.points, exo_pts)
            and np.array_equal(got_exo.cells_dict["hexahedron"], exo_cells[0][1])
            and np.array_equal(got_exo.cells_dict["quad"], exo_cells[1][1])
            and np.allclose(got_exo.point_data["u"], np.linspace(0.0, 7.0, 8))
            and got_exo.point_data["v"].shape == (8, 3)
            and np.allclose(got_exo.point_data["v"], np.tile([1.0, 2.0, 3.0], (8, 1))),
            "nschloe/meshio -> mesh_io (Exodus II)",
        )

    # Cross-check Exodus II time series against VTK vtkExodusIIReader!
    if HAS_VTK:
        er = vtkExodusIIReader()
        er.SetFileName(str(exo_ts_path))
        er.UpdateInformation()
        er.SetAllArrayStatus(vtkExodusIIReader.NODAL, 1)
        er.SetAllArrayStatus(vtkExodusIIReader.ELEM_BLOCK, 1)
        er.SetAllArrayStatus(vtkExodusIIReader.GLOBAL, 1)
        vtk_pnames = {er.GetPointResultArrayName(i) for i in range(er.GetNumberOfPointResultArrays())}
        vtk_enames = {er.GetElementResultArrayName(i) for i in range(er.GetNumberOfElementResultArrays())}
        vtk_gnames = {er.GetGlobalResultArrayName(i) for i in range(er.GetNumberOfGlobalResultArrays())}
        er.SetTimeStep(2)
        er.Update()
        check(
            er.GetNumberOfTimeSteps() == 4
            and {"temp", "vel"} <= vtk_pnames
            and "mat" in vtk_enames
            and "energy" in vtk_gnames,
            "mesh_io -> VTK vtkExodusIIReader (4 timesteps, nodal vector grouping, elem + global vars)",
        )

    # ---------------------------------------------------------------------------
    # 6. Gmsh (.msh v2.2 & v4.1, ASCII & binary), Legacy VTK (.vtk), STL, OBJ, PVD
    # ---------------------------------------------------------------------------
    gmsh_pts = np.array(
        [
            [0, 0, 0],
            [1, 0, 0],
            [1, 1, 0],
            [0, 1, 0],
            [0, 0, 1],
            [1, 0, 1],
            [1, 1, 1],
            [0, 1, 1],
        ],
        dtype=np.float64,
    )
    gmsh_cells = [
        ("vertex", np.array([[0], [1]], dtype=np.int64)),
        ("line", np.array([[0, 1], [1, 2]], dtype=np.int64)),
        ("triangle", np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int64)),
        ("quad", np.array([[0, 1, 2, 3], [4, 5, 6, 7]], dtype=np.int64)),
        ("tetra", np.array([[0, 1, 2, 4], [1, 2, 3, 5]], dtype=np.int64)),
        ("pyramid", np.array([[0, 1, 2, 3, 4], [0, 1, 2, 3, 5]], dtype=np.int64)),
        ("wedge", np.array([[0, 1, 2, 4, 5, 6], [0, 2, 3, 4, 6, 7]], dtype=np.int64)),
        ("hexahedron", np.array([[0, 1, 2, 3, 4, 5, 6, 7], [0, 1, 2, 3, 4, 5, 6, 7]], dtype=np.int64)),
    ]
    gmsh_pd = {
        "temp": np.arange(8, dtype=np.float64),
        "vel": np.arange(24, dtype=np.float64).reshape(8, 3),
    }
    gmsh_cd = {
        "gmsh:physical": [np.full(len(c), i + 10, dtype=np.int32) for i, (_, c) in enumerate(gmsh_cells)],
        "stress": [np.full(len(c), float(i) * 1.5) for i, (_, c) in enumerate(gmsh_cells)],
    }
    gmsh_fd = {"vol_hex": np.array([17, 3], dtype=np.int32), "surf_quad": np.array([13, 2], dtype=np.int32)}
    m_gmsh = mesh_io.Mesh(gmsh_pts, gmsh_cells, point_data=gmsh_pd, cell_data=gmsh_cd, field_data=gmsh_fd)

    for ver, ff in [("2.2", "gmsh22"), ("4.1", "gmsh")]:
        for binary in (False, True):
            gp = OUT / f"gmsh_mi_{ver}_{binary}.msh"
            mesh_io.write(gp, m_gmsh, file_format=ff, binary=binary)
            back = mesh_io.read(gp)
            ok_self = (
                np.allclose(back.points, gmsh_pts)
                and all(np.array_equal(back.cells_dict[ct], conn) for ct, conn in gmsh_cells)
                and np.allclose(back.point_data["temp"], gmsh_pd["temp"])
                and np.allclose(back.point_data["vel"], gmsh_pd["vel"])
                and "vol_hex" in back.field_data
            )
            check(ok_self, f"Gmsh round-trip ({ver} bin={binary})")
            if ref_meshio is not None:
                rm = ref_meshio.read(gp)
                ok_ref = (
                    np.allclose(rm.points, gmsh_pts)
                    and all(np.array_equal(rm.cells_dict[ct], conn) for ct, conn in gmsh_cells)
                    and np.allclose(rm.point_data["temp"].ravel(), gmsh_pd["temp"])
                    and np.allclose(rm.point_data["vel"], gmsh_pd["vel"])
                    and "vol_hex" in rm.field_data
                )
                check(ok_ref, f"mesh_io -> nschloe/meshio Gmsh ({ver} bin={binary})")

    # Legacy VTK (.vtk ASCII & binary) against nschloe/meshio
    vtk_cells = [c for c in gmsh_cells if c[0] != "wedge"]  # wedge differs between VTK and meshio by convention
    m_vtk = mesh_io.Mesh(
        gmsh_pts,
        vtk_cells,
        point_data=gmsh_pd,
        cell_data={"mat": [np.full(len(c), i + 1, dtype=np.int32) for i, (_, c) in enumerate(vtk_cells)]},
    )
    for binary in (False, True):
        vp = OUT / f"legacy_mi_{binary}.vtk"
        mesh_io.write(vp, m_vtk, binary=binary)
        back = mesh_io.read(vp)
        ok = (
            np.allclose(back.points, gmsh_pts)
            and all(np.array_equal(back.cells_dict[ct], conn) for ct, conn in vtk_cells)
            and np.allclose(back.point_data["temp"], gmsh_pd["temp"])
            and np.allclose(back.point_data["vel"], gmsh_pd["vel"])
        )
        check(ok, f"Legacy VTK round-trip (bin={binary})")
        if ref_meshio is not None:
            rm = ref_meshio.read(vp)
            ok_ref = (
                np.allclose(rm.points, gmsh_pts)
                and all(np.array_equal(rm.cells_dict[ct], conn) for ct, conn in vtk_cells)
                and np.allclose(rm.point_data["temp"].ravel(), gmsh_pd["temp"])
                and np.allclose(rm.point_data["vel"], gmsh_pd["vel"])
            )
            check(ok_ref, f"mesh_io -> nschloe/meshio Legacy VTK (bin={binary})")

            rvp = OUT / f"legacy_ref_{binary}.vtk"
            ref_meshio.write(
                rvp,
                ref_meshio.Mesh(
                    gmsh_pts,
                    vtk_cells,
                    point_data=gmsh_pd,
                    cell_data={"mat": [np.full(len(c), i + 1, dtype=np.int32) for i, (_, c) in enumerate(vtk_cells)]},
                ),
                binary=binary,
            )
            gm_vtk = mesh_io.read(rvp)
            ok_back = (
                np.allclose(gm_vtk.points, gmsh_pts)
                and all(np.array_equal(gm_vtk.cells_dict[ct], conn) for ct, conn in vtk_cells)
                and np.allclose(gm_vtk.point_data["temp"], gmsh_pd["temp"])
            )
            check(ok_back, f"nschloe/meshio -> mesh_io Legacy VTK (bin={binary})")

    # STL (ASCII & binary) and OBJ against nschloe/meshio
    surf_pts = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]], dtype=np.float64)
    surf_tris = [("triangle", np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int64))]
    m_surf = mesh_io.Mesh(surf_pts, surf_tris)
    for binary in (False, True):
        sp = OUT / f"surf_{binary}.stl"
        mesh_io.write(sp, m_surf, binary=binary)
        back_s = mesh_io.read(sp)
        check(
            back_s.points.shape == (4, 3) and back_s.cells_dict["triangle"].shape == (2, 3),
            f"STL round-trip (bin={binary})",
        )
        if ref_meshio is not None:
            rm_s = ref_meshio.read(sp)
            check(
                rm_s.points.shape == (4, 3) and rm_s.cells_dict["triangle"].shape == (2, 3),
                f"mesh_io -> nschloe/meshio STL (bin={binary})",
            )

    op = OUT / "surf.obj"
    m_obj = mesh_io.Mesh(surf_pts, [("quad", np.array([[0, 1, 2, 3]], dtype=np.int64))])
    mesh_io.write(op, m_obj)
    back_o = mesh_io.read(op)
    check(
        np.allclose(back_o.points, surf_pts) and back_o.cells_dict["quad"].tolist() == [[0, 1, 2, 3]],
        "OBJ quad round-trip",
    )
    if ref_meshio is not None:
        rm_o = ref_meshio.read(op)
        check(
            np.allclose(rm_o.points, surf_pts) and rm_o.cells_dict["quad"].tolist() == [[0, 1, 2, 3]],
            "mesh_io -> nschloe/meshio OBJ",
        )

    # ParaView PVD time-series round-trip
    pvd_path = OUT / "py_series.pvd"
    with mesh_io.TimeSeriesWriter(pvd_path, format="binary", compress=True) as w:
        w.write_points_cells(exo_pts, exo_cells)
        for t in (0.0, 0.25, 0.5):
            w.write_data(t, point_data={"u": np.full(8, t)})
    with mesh_io.TimeSeriesReader(pvd_path) as r:
        p_pts, p_cells = r.read_points_cells()
        t2, pd2, _ = r.read_data(2)
        check(
            np.allclose(p_pts, exo_pts)
            and r.num_steps == 3
            and abs(t2 - 0.5) < 1e-12
            and np.allclose(pd2["u"], 0.5),
            "PVD TimeSeriesWriter / TimeSeriesReader round-trip",
        )


    print(f"\nTotal failures: {fails}")
    return fails


def test_meshio_compat() -> None:
    assert run_checks() == 0


if __name__ == "__main__":
    sys.exit(run_checks())
