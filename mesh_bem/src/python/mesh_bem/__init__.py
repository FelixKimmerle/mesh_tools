"""mesh_bem: boundary element methods in mesh_tools, Python interface.

The compiled core is the extension module ``mesh_bem._core``; this package re-exports it and
adds a few helpers. Meshes can be mesh_io.Mesh objects everywhere, results come back as
mesh_io.Mesh objects (``to_mesh()``, ``evaluate_on()``):

    import mesh_io, mesh_bem
    mesh = mesh_io.read("ring.vtu")           # dom_minus / dom_plus (or region) as cell data
    sol = mesh_bem.solve_eddy3d(mesh, frequency=50, conductors=[dict(domain=1, sigma=3.5e7)],
                                uniform_H=(0, 0, 1))
    print(sol["conductors"][0]["loss_W"])
    mesh_io.write("ring_result.vtu", sol.to_mesh())
"""

import json

from ._core import *  # noqa: F401,F403
from . import _core as core  # noqa: F401


def run(command, **options):
    """Run a command of the command line tool and return its JSON summary as a dict.

    Options are given as keyword arguments with '_' for '-', lists for repeated options:
        mesh_bem.run("eddy2d", mesh="tube.vtu", frequency=50,
                     conductor=["domain=1,sigma=5.8e7,current=1"], out="tube_out.vtu")
    """
    opts = {}
    for k, v in options.items():
        key = k.replace("_", "-")
        if isinstance(v, bool):
            opts[key] = ["true" if v else "false"]
        elif isinstance(v, (list, tuple)) and not (key in ("center", "size") and all(isinstance(x, (int, float)) for x in v)):
            opts[key] = [",".join(map(str, x)) if isinstance(x, (list, tuple)) else str(x) for x in v]
        elif isinstance(v, (list, tuple)):
            opts[key] = [",".join(map(str, v))]
        else:
            opts[key] = [str(v)]
    return json.loads(core.run_command(command, opts))


# --------------------------------------------------------------------------------------------
# Operator-level API: build a formulation from the pieces (see mesh_bem/api/operators.hpp).
#
#     surf = mesh_bem.Surface(mesh)
#     P0, P1, RWG = surf.P0(), surf.P1(), surf.RWG()
#     V = mesh_bem.assemble("V", P0, P0)                        # dense NumPy
#     Vh = mesh_bem.assemble_hmatrix("V", P0, P0).as_linear_operator()   # scipy LinearOperator
#     D = mesh_bem.divergence_matrix(RWG, P0)                   # scipy.sparse (csr)
# --------------------------------------------------------------------------------------------

def _to_scipy(t):
    import scipy.sparse as sp
    data, rows, cols, shape = t
    return sp.coo_matrix((data, (rows, cols)), shape=shape).tocsr()


def mass(test, trial, twisted=False):
    """<phi_i, psi_j> as scipy.sparse (test x trial); RWG x RWG `twisted`: <phi_i, psi_j x n>."""
    return _to_scipy(core._mass(test, trial, twisted))


def gradient_matrix(p1, rwg):
    """Surface gradient P1 -> edge circulations (RWG dofs x P1 dofs): psi(n1) - psi(n0)."""
    return _to_scipy(core._gradient_matrix(p1, rwg))


def divergence_matrix(rwg, p0):
    """Surface divergence RWG -> P0 (P0 dofs x RWG dofs)."""
    return _to_scipy(core._divergence_matrix(rwg, p0))


def surface_curl_matrices(p1, p0):
    """(C_0, C_1, C_2): components of the surface curls of the P1 functions per cell (triangles);
    the Laplace hypersingular operator is sum_d C_d.T @ V_P0 @ C_d."""
    return tuple(_to_scipy(t) for t in core._surface_curl_matrices(p1, p0))


def _hmatrix_as_linear_operator(self):
    """This H-matrix as a scipy.sparse.linalg.LinearOperator (matvec only)."""
    import numpy as np
    from scipy.sparse.linalg import LinearOperator
    return LinearOperator(self.shape, matvec=lambda x: self.matvec(np.ascontiguousarray(x, dtype=complex).ravel()),
                          dtype=complex)


core.HMatrix.as_linear_operator = _hmatrix_as_linear_operator


def wire_loops(mesh, cell_type="line"):
    """The closed loops of a line mesh (mesh_io.Mesh / meshio-like, e.g. a gmsh curve) as a list of
    (n, 3) point arrays, for solve_eddy3d(wires=[dict(points=loop, current=...)]).

    Every node must have exactly two line cells (closed loops, no branches). The direction of a
    loop is that of its first line cell."""
    import numpy as np
    pts = np.asarray(mesh.points, dtype=float)
    lines = np.asarray(mesh.get_cells_type(cell_type), dtype=np.int64).reshape(-1, 2)
    neighbours = {}
    for a, b in lines:
        neighbours.setdefault(int(a), []).append(int(b))
        neighbours.setdefault(int(b), []).append(int(a))
    bad = [n for n, nb in neighbours.items() if len(nb) != 2]
    if bad:
        raise ValueError(f"wire_loops: {len(bad)} nodes are not on exactly two line cells "
                         f"(open ends or branches), e.g. node {bad[0]}")
    loops, seen = [], set()
    for a, b in lines:
        a, b = int(a), int(b)
        if a in seen:
            continue
        loop, prev, cur = [a], a, b
        seen.add(a)
        while cur != a:
            loop.append(cur)
            seen.add(cur)
            n0, n1 = neighbours[cur]
            prev, cur = cur, (n1 if n0 == prev else n0)
        loops.append(pts[loop])
    return loops
