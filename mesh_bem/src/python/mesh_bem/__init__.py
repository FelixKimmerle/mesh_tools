"""mesh_bem: boundary element methods in mesh_tools, Python interface.

The compiled core is the extension module ``mesh_bem._core``; this package re-exports it and
adds a few helpers. Meshes can be mesh_io.Mesh objects everywhere, results come back as
mesh_io.Mesh objects (``to_mesh()``, ``evaluate_on()``):

    import mesh_io, mesh_bem
    from mesh_bem.drivers import eddy3d_hpsi
    mesh = mesh_io.read("ring.vtu")           # domain tags, or bodies from the geometry
    scene = mesh_bem.EddyScene(50, [dict(domain=1, sigma=3.5e7)], uniform_H=(0, 0, 1))
    sol = eddy3d_hpsi.run(mesh, scene)        # the driver: every step written out in Python
    print(sol["conductors"][0]["loss_W"])
    mesh_io.write("ring_result.vtu", sol.to_mesh())
"""

import json

from ._core import *  # noqa: F401,F403
from . import _core as core  # noqa: F401
from ._core import reference  # noqa: F401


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
# Building blocks: operators are handles to C++ objects (dense matrices, H-matrices, sparse
# maps and their sums / products / blocks). The arithmetic below only builds C++ combinators;
# applying an operator to a NumPy vector runs in C++ without copying the operator.
#
#     surf = mesh_bem.Surface(mesh)
#     P0, P1, RWG = surf.P0(), surf.P1(), surf.RWG()
#     V = mesh_bem.assemble("single_layer", P0, P0, compression=mesh_bem.HMatrix(eps=1e-6))
#     T = mesh_bem.gradient_matrix(P1, RWG)           # sparse Operator
#     A = T.T @ mesh_bem.assemble("vector_single_layer", RWG, RWG) @ T
#     y = A @ x                                       # NumPy in, NumPy out
#     x, info = mesh_bem.gmres(A, b, M=mesh_bem.preconditioner(A, "ilu"))
# --------------------------------------------------------------------------------------------

import numbers as _numbers

import numpy as _np

Operator = core.Operator


def _is_scalar(x):
    return isinstance(x, (_numbers.Number, _np.number)) or (isinstance(x, _np.ndarray) and x.ndim == 0)


def _is_sparse(x):
    try:
        import scipy.sparse as sp
    except ImportError:  # pragma: no cover
        return False
    return sp.issparse(x)


def as_operator(x, near_field=False):
    """An Operator from an Operator, a scipy.sparse matrix (kept sparse) or a 2D array (dense; with
    near_field=True its nonzero entries count as near field, e.g. small dense coupling blocks that a
    near-field preconditioner must see)."""
    if isinstance(x, Operator):
        return x
    if _is_sparse(x):
        c = x.tocoo()
        return core._op_sparse(c.shape[0], c.shape[1], c.row.astype(_np.int64), c.col.astype(_np.int64),
                               _np.ascontiguousarray(c.data, dtype=complex))
    a = _np.asarray(x)
    if a.ndim == 2:
        return core._op_dense(_np.asarray(a, dtype=complex), near_field)
    raise TypeError(f"cannot make an Operator from {type(x).__name__} with ndim {a.ndim}")


def _apply(op, x, transpose=False):
    x = _np.asarray(x)
    f = op._apply_transpose if transpose else op._apply
    if x.ndim == 1:
        return f(_np.ascontiguousarray(x, dtype=complex))
    if x.ndim == 2:
        return _np.column_stack([f(_np.ascontiguousarray(x[:, j], dtype=complex)) for j in range(x.shape[1])])
    raise ValueError("Operator @ x: x must be a vector or a matrix (columns)")


def _matmul(self, other):
    if isinstance(other, Operator) or _is_sparse(other):
        return core._op_product(self, as_operator(other))
    return _apply(self, other)


def _rmatmul(self, other):
    if _is_sparse(other):
        return core._op_product(as_operator(other), self)
    x = _np.asarray(other)
    if x.ndim == 1:  # x @ A = A^T x
        return _apply(self, x, transpose=True)
    if x.ndim == 2:  # X @ A = (A^T X^T)^T
        return _apply(self, x.T, transpose=True).T
    return NotImplemented


def _add(self, other, sign=1.0):
    if _is_scalar(other) and other == 0:  # sum() starts from 0
        return self
    return core._op_sum([(1.0, self), (complex(sign), as_operator(other))])


def _mul(self, s):
    if not _is_scalar(s):
        return NotImplemented
    return core._op_sum([(complex(s), self)])


Operator.__array_ufunc__ = None  # NumPy defers x @ A, x + A, ... to the Operator
Operator.__matmul__ = _matmul
Operator.__rmatmul__ = _rmatmul
Operator.__add__ = lambda self, o: _add(self, o)
Operator.__radd__ = lambda self, o: _add(self, o)
Operator.__sub__ = lambda self, o: _add(self, o, -1.0)
Operator.__rsub__ = lambda self, o: core._op_sum([(-1.0, self), (1.0, as_operator(o))])
Operator.__neg__ = lambda self: core._op_sum([(-1.0, self)])
Operator.__mul__ = _mul
Operator.__rmul__ = _mul
Operator.__truediv__ = lambda self, s: _mul(self, 1.0 / s)
Operator.T = property(lambda self: core._op_transpose(self), doc="the transpose (no conjugation)")
Operator.__repr__ = lambda self: (f"Operator(shape={self.shape}"
                                  + (f", hmatrix={self.hmatrix_stats}" if self.hmatrix_stats else "") + ")")


def _to_scipy(self):
    """The near field as scipy.sparse (exactly the matrix for sparse operators; the dense blocks of an
    H-matrix)."""
    import scipy.sparse as sp
    data, rows, cols, shape = self._near_field()
    return sp.coo_matrix((data, (rows, cols)), shape=shape).tocsr()


def _as_linear_operator(self):
    """This operator as a scipy.sparse.linalg.LinearOperator (matvec and rmatvec in C++)."""
    from scipy.sparse.linalg import LinearOperator
    return LinearOperator(self.shape, matvec=lambda x: _apply(self, _np.ravel(x)),
                          rmatvec=lambda x: _np.conj(_apply(self, _np.conj(_np.ravel(x)), transpose=True)),
                          dtype=complex)


Operator.to_scipy = _to_scipy
Operator.as_linear_operator = _as_linear_operator


def block(blocks, near_field=False):
    """Block operator from a nested list; entries are Operators, scipy.sparse or 2D arrays, None = zero
    (near_field: dense array blocks count as near field, see as_operator)."""
    return core._op_block([[None if b is None else as_operator(b, near_field) for b in row] for row in blocks])


def hstack(ops):
    """[A, B, ...] side by side (same number of rows)."""
    return block([list(ops)])


def vstack(ops):
    """[A; B; ...] on top of each other (same number of columns)."""
    return block([[o] for o in ops])


def _solution_from_traces(scene, rwg, p0, p1, e, h, hs, qs, psi=None, loop_currents=None, loop_axes=(),
                          loop_conductor=(), unknowns=0, iterations=0, wires=()):
    c = lambda x: _np.ascontiguousarray([] if x is None else x, dtype=complex)  # noqa: E731
    return core._solution_from_traces(scene, list(rwg), p0, p1, c(e), c(h), c(hs), c(qs), c(psi), c(loop_currents),
                                      [tuple(map(float, a)) for a in loop_axes], [int(i) for i in loop_conductor],
                                      int(unknowns), int(iterations), [dict(w) for w in wires])


EddySolution = core.EddySolution
EddySolution.from_traces = staticmethod(_solution_from_traces)
EddySolution.from_traces.__doc__ = """A solution from the surface traces a driver computed: one RWG space per
conductor (on one surface) with p0 / p1 of that surface, e = n x E and h = tangential H (edge circulations,
including the source) per RWG dof of all conductors, the source data hs (edge circulations) and qs (H_s . n per
cell); optionally psi, the handle currents and their axes / conductors, and the terminal quantities of the wires (dicts
name, current, flux, voltage). Losses, normal trace and output fields
are computed (formulation-neutral); fields(), coil(), save(), evaluate_on() then work as for any solution."""


def surface_curl_matrices(p1, p0):
    """(C_0, C_1, C_2): components of the surface curls of the P1 functions per cell (triangles), sparse
    Operators; the Laplace hypersingular operator is sum_d C_d.T @ V_P0 @ C_d."""
    out = []
    for data, rows, cols, shape in core._surface_curl_matrices(p1, p0):
        out.append(core._op_sparse(shape[0], shape[1], _np.asarray(rows, dtype=_np.int64),
                                   _np.asarray(cols, dtype=_np.int64), _np.asarray(data, dtype=complex)))
    return tuple(out)


def wire_loops(mesh, cell_type="line"):
    """The closed loops of a line mesh (mesh_io.Mesh / meshio-like, e.g. a gmsh curve) as a list of
    (n, 3) point arrays, for mesh_bem.EddyScene(wires=[dict(points=loop, current=...)]).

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
