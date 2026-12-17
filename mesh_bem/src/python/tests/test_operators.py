"""The operator-level API: spaces, Galerkin matrices, sparse couplings, field data.

The main check rebuilds the library's E-psi eddy current formulation (solver/eddy3d_solve.cpp)
from the pieces in Python and compares it with the C++ H-psi driver: the pieces are enough to
write such a formulation outside the library.
"""
import numpy as np
import pytest

import mesh_bem
import mesh_proc

MU0 = 4e-7 * np.pi


def sphere(radius=0.05, level=2):
    return mesh_proc.generate.icosphere(radius, level)


def test_spaces_and_sparse_identities():
    surf = mesh_bem.Surface(sphere())
    P0, P1, RWG = surf.P0(), surf.P1(), surf.RWG()
    assert surf.closed
    assert (P0.ndofs, P1.ndofs, RWG.ndofs) == (surf.num_cells, surf.num_nodes, surf.num_edges)
    T = mesh_bem.gradient_matrix(P1, RWG)
    D = mesh_bem.divergence_matrix(RWG, P0)
    # discrete div curl = 0: the rotated gradients have no divergence
    assert abs((D @ T).dense()).max() < 1e-12 * abs(D.dense()).max()
    # the integrals of the P1 hat functions add up to the area
    area = mesh_bem.basis_integrals(P0).sum()
    assert abs(mesh_bem.basis_integrals(P1).sum() - area) < 1e-12 * area
    assert abs(mesh_bem.mass(P0, P1).dense().sum() - area) < 1e-12 * area


def test_hypersingular_from_surface_curls():
    surf = mesh_bem.Surface(sphere(1.0, 2))
    P0, P1 = surf.P0(), surf.P1()
    dense = mesh_bem.Dense()
    W = mesh_bem.assemble("W", P1, P1, compression=dense).dense().real
    V0 = mesh_bem.assemble("V", P0, P0, compression=dense)
    W2 = sum(C.T @ V0 @ C for C in mesh_bem.surface_curl_matrices(P1, P0)).dense().real
    assert np.abs(W - W2).max() < 1e-6 * np.abs(W).max()


def test_hmatrix_linear_operator():
    surf = mesh_bem.Surface(sphere(1.0, 3))
    P0 = surf.P0()
    V = mesh_bem.assemble("V", P0, P0, compression=mesh_bem.Dense()).dense()
    Vh = mesh_bem.assemble("V", P0, P0, compression=mesh_bem.HMatrix(eps=1e-8)).as_linear_operator()
    x = np.random.default_rng(1).standard_normal(P0.ndofs)
    assert np.linalg.norm(Vh @ x - V @ x) < 1e-6 * np.linalg.norm(V @ x)


def test_field_data():
    mesh = sphere(1.0, 3)
    surf = mesh_bem.Surface(mesh)
    P0, RWG = surf.P0(), surf.RWG()
    uniform = lambda x: np.tile([0.0, 0.0, 1.0], (len(x), 1))  # noqa: E731
    # flux of a uniform field through the closed surface: 0; through the upper half: pi r^2
    q = mesh_bem.normal_components(P0, uniform)
    a = mesh_bem.basis_integrals(P0)
    assert abs(q @ a) < 1e-10
    assert abs(q[q > 0] @ a[q > 0] - np.pi) < 0.02 * np.pi
    # a gradient field has circulations equal to the potential differences
    h = mesh_bem.edge_circulations(RWG, lambda x: np.column_stack([np.ones(len(x)), 2 * x[:, 1], 0 * x[:, 0]]))
    nodes = mesh_bem.Mesh(mesh).nodes
    phi = nodes[:, 0] + nodes[:, 1] ** 2
    P1 = surf.P1()
    T = mesh_bem.gradient_matrix(P1, RWG)
    assert np.abs(h - T @ phi[P1.parent_id]).max() < 1e-12  # P1 dof i sits on node parent_id[i]


def test_handle_fields_torus():
    surf = mesh_bem.Surface(mesh_proc.generate.torus(1.0, 0.3, 24, 8))
    RWG = surf.RWG()
    c = mesh_bem.handle_fields(RWG)
    assert c["genus"] == 1 and c["fields"].shape == (1, RWG.ndofs)
    # closed: no circulation around any cell (curl of the field = 0): D applied to the rotated field
    D = mesh_bem.divergence_matrix(RWG, surf.P0())
    assert abs(D @ c["fields"][0]).max() < 1e-10 * abs(D.dense()).max()
    # period 1 on the inside-bounding loop (the loops are edge chains: RWG dof = edge here)
    z = np.zeros(surf.num_edges)
    z[RWG.parent_id] = c["fields"][0]
    assert abs(c["inside_loops"][0] @ z - 1.0) < 1e-12


@pytest.mark.parametrize("sigma", [1e6])
def test_rebuild_e_psi_formulation(sigma):
    """The H-psi system (one conductor, genus 0), assembled here:

        [ E                    -i w mu (1/2 T + M) G ] [e  ]   [ -i w mu (1/2 T + M) h_s ]
        [ i/(w mu0) B D         W + a m m^T          ] [psi] = [ -B q_s                  ]

    E: Maxwell single layer (k^2 = -i w mu sigma), M: Maxwell double layer, T: twisted mass,
    G: gradient P1 -> edges, D: divergence RWG -> P0, B = (1/2 M01 + K)^T (Laplace),
    W: Laplace hypersingular, m: integrals of the P1 functions, h_s / q_s: source data.
    """
    mesh = sphere(0.05, 2)
    f = 2000.0
    w = 2 * np.pi * f
    mu = MU0
    sol = mesh_bem.cpp_drivers.eddy3d_hpsi(mesh, mesh_bem.EddyScene(f, [dict(domain=1, sigma=sigma)], uniform_H=(0, 0, 1)))
    ref = sol.coefficients

    surf = mesh_bem.Surface(mesh)
    P0, P1, RWG = surf.P0(), surf.P1(), surf.RWG()
    k = mesh_bem.wavenumber_from_k2(-1j * w * mu * sigma)
    dense = mesh_bem.Dense()
    E = mesh_bem.assemble("maxwell_efie", RWG, RWG, k=k, compression=dense).dense()
    Mf = mesh_bem.assemble("maxwell_mfie", RWG, RWG, k=k, compression=dense).dense()
    Tw = mesh_bem.mass(RWG, RWG, twisted=True).to_scipy()
    Ac = 0.5 * Tw.toarray() + Mf
    G = mesh_bem.gradient_matrix(P1, RWG).to_scipy()
    D = mesh_bem.divergence_matrix(RWG, P0).to_scipy()
    K = mesh_bem.assemble("K", P0, P1, compression=dense).dense()
    B = (0.5 * mesh_bem.mass(P0, P1).dense() + K).T
    W = mesh_bem.assemble("W", P1, P1, compression=dense).dense()
    m = mesh_bem.basis_integrals(P1)
    alpha = np.abs(np.diag(W)).max() / (m @ m) * len(m)
    uniform = lambda x: np.tile([0.0, 0.0, 1.0], (len(x), 1)).astype(complex)  # noqa: E731
    hs = mesh_bem.edge_circulations(RWG, uniform)
    qs = mesh_bem.normal_components(P0, uniform)

    iwmu = 1j * w * mu
    A = np.block([[E, -iwmu * (Ac @ G.toarray())],
                  [1j / (w * MU0) * (B @ D.toarray()), W + alpha * np.outer(m, m)]])
    rhs = np.concatenate([-iwmu * (Ac @ hs), -B @ qs])
    x = np.linalg.solve(A, rhs)
    e, psi = x[:RWG.ndofs], x[RWG.ndofs:]
    assert np.allclose(hs, ref["hs"], rtol=1e-10, atol=1e-14)
    assert np.linalg.norm(e - ref["e"]) < 1e-6 * np.linalg.norm(ref["e"])
    assert np.linalg.norm(psi - ref["psi"]) < 1e-6 * np.linalg.norm(ref["psi"])

    # the H-matrix of a block applies like the dense one
    Eh = mesh_bem.assemble("maxwell_efie", RWG, RWG, k=k, compression=mesh_bem.HMatrix(eps=1e-8))
    assert np.linalg.norm(Eh @ e - E @ e) < 1e-5 * np.linalg.norm(E @ e)
