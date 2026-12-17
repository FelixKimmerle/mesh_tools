"""The building blocks from Python: Operator handles (composition in C++), compression choice,
sparse couplings, the cohomology matrix, solvers, coil potentials and analytic references."""
import numpy as np
import pytest

import mesh_bem as bem
import mesh_proc


@pytest.fixture(scope="module")
def torus():
    m = mesh_proc.generate.torus(1.0, 0.3, 24, 8)
    s = bem.Surface(m)
    return m, s, s.P0(), s.P1(), s.RWG()


@pytest.mark.parametrize("compression", [bem.Dense(), bem.HMatrix(eps=1e-9)], ids=["dense", "hmatrix"])
def test_composition_matches_dense(torus, compression):
    _, _, _, p1, rwg = torus
    T = bem.gradient_matrix(p1, rwg)
    A = bem.assemble("vector_single_layer", rwg, rwg, k=0, compression=compression)
    C = bem.assemble("maxwell_mfie", rwg, rwg, k=0, compression=compression)
    S = T.T @ (A + 2.0 * (C - C.T) / 3) @ T
    Td, Ad, Cd = T.dense(), A.dense(), C.dense()
    ref = Td.T @ (Ad + 2.0 * (Cd - Cd.T) / 3) @ Td
    assert np.abs(S.dense() - ref).max() < 1e-12 * np.abs(ref).max()
    x = np.random.default_rng(0).standard_normal(S.shape[1]) + 0j
    assert np.abs(S @ x - ref @ x).max() < 1e-12 * np.abs(ref @ x).max()
    assert np.abs(x @ S - x @ ref).max() < 1e-12 * np.abs(x @ ref).max()  # transpose apply
    if compression.kind == "hmatrix":
        assert A.hmatrix_stats["memory_mb"] > 0
    else:
        assert A.hmatrix_stats is None


def test_block_rank_one_and_conversions(torus):
    _, _, p0, p1, rwg = torus
    T = bem.gradient_matrix(p1, rwg)
    a = bem.basis_integrals(p1)
    B = bem.block([[None, T], [T.T, bem.rank_one(a + 0j, a + 0j)]])
    Bd = B.dense()
    assert B.shape == (rwg.ndofs + p1.ndofs,) * 2
    assert np.array_equal(Bd, Bd.T)
    # NumPy and scipy operands become Operators
    Ts = T.to_scipy()
    assert np.abs((bem.as_operator(Ts) - T).dense()).max() == 0
    assert np.abs((T.T @ Ts).dense() - (Ts.T @ Ts).toarray()).max() < 1e-14
    assert bem.hstack([T, T]).shape == (rwg.ndofs, 2 * p1.ndofs)
    assert bem.vstack([T.T, T.T]).shape == (2 * p1.ndofs, rwg.ndofs)
    # sum() starts from 0
    assert np.abs(sum([T, T]).dense() - 2 * T.dense()).max() == 0


def test_helmholtz_vector_single_layer(torus):
    _, _, p0, _, rwg = torus
    k = 0.7 + 0.4j
    d = bem.Dense()
    E = bem.assemble("maxwell_efie", rwg, rwg, k=k, compression=d).dense()
    A = bem.assemble("vector_single_layer", rwg, rwg, k=k, compression=d).dense()
    V = bem.assemble("single_layer", p0, p0, k=k, compression=d)
    D = bem.divergence_matrix(rwg, p0)
    assert np.abs(E - (k**2 * A - (D.T @ V @ D).dense())).max() < 1e-12 * np.abs(E).max()


def test_cochain_matrix(torus):
    m, s, p0, _, rwg = torus
    # the bem surface numbers its edges like mesh_proc's topology
    assert np.array_equal(np.asarray(s.edges), np.asarray(mesh_proc.surface_topology(m).edges))
    coh = mesh_proc.surface_cohomology(m)
    Z = bem.cochain_matrix(coh, rwg)
    assert Z.shape == (rwg.ndofs, 2)
    assert np.abs((bem.divergence_matrix(rwg, p0) @ Z).dense()).max() < 1e-12  # current sheets
    with pytest.raises(RuntimeError):
        bem.cochain_matrix(coh, bem.Surface(mesh_proc.generate.torus(1.0, 0.3, 12, 6)).RWG())


def test_solvers():
    s = bem.Surface(mesh_proc.generate.icosphere(1.0, 3))
    p0 = s.P0()
    V = bem.assemble("single_layer", p0, p0, compression=bem.HMatrix())
    b = bem.basis_integrals(p0) + 0j
    x, info = bem.gmres(V, b, M=bem.preconditioner(V, "ilu"), tol=1e-10)
    assert info.converged and info.iterations < 50
    x2 = bem.lu_factor(V).solve(b)
    assert np.abs(x - x2).max() < 1e-6 * np.abs(x2).max()
    # capacitance of the unit sphere: total charge 4 pi
    assert abs((x @ b).real / (4 * np.pi) - 1) < 0.01
    assert bem.preconditioner(V, "none") is None


def test_coil_potential_curl_is_field():
    coil = mesh_proc.generate.circle(0.5, 128)
    A = bem.line_mesh_coil_potential(coil, current=2.0)
    H = bem.line_mesh_coil_field(coil, current=2.0)
    x = np.array([0.1, 0.05, 0.2])
    h = 1e-5
    J = np.zeros((3, 3), dtype=complex)  # J[i, j] = d A_i / d x_j
    for j in range(3):
        e = np.zeros(3)
        e[j] = h
        J[:, j] = (A((x + e)[None]) - A((x - e)[None]))[0] / (2 * h)
    curl = np.array([J[2, 1] - J[1, 2], J[0, 2] - J[2, 0], J[1, 0] - J[0, 1]])
    assert np.abs(curl - H(x[None])[0]).max() < 1e-6 * np.abs(H(x[None])[0]).max()


def test_references():
    r = bem.reference
    w = 2 * np.pi * 2000
    u = r.sphere_in_uniform_field(0.05, 1e6, 1.0, w, 1.0)
    ka = u.k * 0.05
    D = -0.5 * 0.05**3 * (1 - 3 / ka**2 + 3 / (ka * np.tan(ka)))
    assert abs(u.B[1] - D) < 1e-14 * abs(D)
    k = r.sphere_in_loop_coil(0.05, 2e6, 10.0, 2 * np.pi * 1e4, 0.065, 0.0, 1e3)
    assert 620 < k.losses < 630
    ring = r.ring_in_axial_field(0.1, 0.01, 5.8e7, 2 * np.pi * 10, 1.0)
    assert ring.losses == pytest.approx(0.5 * ring.R_dc * abs(ring.current) ** 2)
