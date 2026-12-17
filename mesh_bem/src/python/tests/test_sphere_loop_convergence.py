"""Conducting permeable sphere in a circular current loop: analytical solution and BEM convergence.

Physical benchmark:
  Sphere: radius a = 0.05 m (centered at origin), sigma = 2e6 S/m, mu_r = 10
  Coil:   circular loop in z = 0, radius R = 0.065 m, current I = 1e3 A
  Freq:   omega = 2 * pi * 1e4 rad/s (f = 1e4 Hz), mu_0 = 4 * pi * 1e-7 N/A^2
  Meshes: octasphere levels 2, 3, 4, 5 -> 128, 512, 2048, 8192 triangles

Tests the H-psi drivers (Python and C++) and the low-level operator API
(`Surface`, `assemble`, `mass`, `gradient_matrix`, `divergence_matrix`),
with both analytical circular-loop Biot-Savart (`loop_coil_field`) and discrete line-mesh
Biot-Savart (`line_mesh_coil_field` / `wire_loops`).
"""
import numpy as np
import pytest

import mesh_bem
from mesh_bem.drivers import eddy3d_hpsi
import mesh_proc

MU0 = 4.0 * np.pi * 1e-7
A_SPHERE = 0.05
R_COIL = 0.065
I_COIL = 1e3
SIGMA = 2e6
MU_R = 10.0
FREQ = 1e4
OMEGA = 2.0 * np.pi * FREQ

EVAL_POINTS = np.array([
    [0.0, 0.0, 0.10],
    [0.0, 0.0, -0.10],
    [0.08, 0.0, 0.06],
    [0.0, 0.09, -0.04],
    [0.05, 0.05, 0.08],
])


def complex_kappa(omega=OMEGA, sigma=SIGMA, mu_r=MU_R):
    """Complex eddy-current decay constant kappa = sqrt(i * omega * sigma * mu_0 * mu_r), Re(kappa) > 0."""
    return complex(np.sqrt(1j * omega * sigma * MU0 * mu_r))


def analytical_multipole(a=A_SPHERE, R=R_COIL, z0=0.0, I=I_COIL,
                         sigma=SIGMA, mu_r=MU_R, omega=OMEGA, L=60):
    """Exact axisymmetric multipole expansion for a conducting permeable sphere in a coaxial loop.

    Outside the sphere (r > a):
      psi_s(r, theta) = sum_{l>=1} A_l r^l P_l(cos theta)        (for r < sqrt(R^2 + z0^2))
      psi_r(r, theta) = sum_{l>=1} B_l r^(-l-1) P_l(cos theta)
    with B_l = -A_l a^(2l+1) l (mu_r (l+1) - g_l) / ((l+1) (mu_r l + g_l)),
    g_l = 1 + ka j_l'(ka) / j_l(ka), k = i * kappa.

    Exact time-averaged Ohmic losses from the inward Poynting flux on r = a:
      P = 2 * pi * omega * mu_0 * sum_{l>=1} Im(A_l^* B_l).
    """
    kappa = complex_kappa(omega, sigma, mu_r)
    k = 1j * kappa  # k^2 = -i * omega * mu * sigma, Im(k) > 0
    ka = k * a

    # Taylor coefficients of on-axis H_z(z) = -d psi_s / dz via Cauchy integral
    d0 = np.hypot(R, z0)
    rho = 0.5 * d0
    M = 512
    t = 2.0 * np.pi * np.arange(M) / M
    zz = rho * np.exp(1j * t)
    hz = I * R**2 / (2.0 * (R**2 + (zz - z0) ** 2) ** 1.5)
    coef = np.array([np.mean(hz * np.exp(-1j * n * t)) / (rho**n) for n in range(L + 1)])

    A = np.zeros(L + 1, dtype=complex)
    B = np.zeros(L + 1, dtype=complex)
    for l in range(1, L + 1):
        A[l] = -coef[l - 1] / l
        # Continued fraction r_l = j_l(ka) / j_{l-1}(ka)
        rl = 0.0j
        for n in range(l + 80, l - 1, -1):
            rl = ka / (2.0 * n + 1.0 - ka * rl)
        g = ka / rl - l
        B[l] = -A[l] * (a ** (2 * l + 1)) * (l * (mu_r * (l + 1) - g)) / ((l + 1) * (mu_r * l + g))

    P_exact = float(2.0 * np.pi * omega * MU0 * np.sum(np.imag(np.conj(A[1:]) * B[1:])))
    return A, B, P_exact, kappa


def eval_reaction_H(pts, B):
    """Analytical reaction magnetic field H_r = -grad psi_r at exterior points (N, 3)."""
    pts = np.asarray(pts, dtype=float)
    r = np.linalg.norm(pts, axis=1)
    cos_t = np.clip(pts[:, 2] / r, -1.0, 1.0)
    sin_t = np.sqrt(np.maximum(0.0, 1.0 - cos_t**2))
    phi = np.arctan2(pts[:, 1], pts[:, 0])

    L = len(B) - 1
    P = np.zeros((L + 1, len(r)))
    dP = np.zeros((L + 1, len(r)))
    P[0] = 1.0
    if L >= 1:
        P[1] = cos_t
        dP[1] = 1.0
    for l in range(2, L + 1):
        P[l] = ((2 * l - 1) * cos_t * P[l - 1] - (l - 1) * P[l - 2]) / l
        dP[l] = ((2 * l - 1) * (P[l - 1] + cos_t * dP[l - 1]) - (l - 1) * dP[l - 2]) / l

    Hr = np.zeros(len(r), dtype=complex)
    Ht = np.zeros(len(r), dtype=complex)
    for l in range(1, L + 1):
        rl2 = r ** (-l - 2)
        Hr += (l + 1) * B[l] * rl2 * P[l]
        Ht += B[l] * rl2 * sin_t * dP[l]

    er = pts / r[:, None]
    et = np.column_stack([cos_t * np.cos(phi), cos_t * np.sin(phi), -sin_t])
    return Hr[:, None] * er + Ht[:, None] * et


def eval_reaction_psi(pts, B):
    """Analytical reaction scalar potential psi_r at points (N, 3) on or outside the sphere."""
    pts = np.asarray(pts, dtype=float)
    r = np.linalg.norm(pts, axis=1)
    cos_t = np.clip(pts[:, 2] / r, -1.0, 1.0)
    L = len(B) - 1
    P = np.zeros((L + 1, len(r)))
    P[0] = 1.0
    if L >= 1:
        P[1] = cos_t
    for l in range(2, L + 1):
        P[l] = ((2 * l - 1) * cos_t * P[l - 1] - (l - 1) * P[l - 2]) / l
    psi = np.zeros(len(r), dtype=complex)
    for l in range(1, L + 1):
        psi += B[l] * (r ** (-l - 1)) * P[l]
    return psi


def eval_surface_EH(pts, A, B, a=A_SPHERE, omega=OMEGA):
    """Analytical surface tangential E_phi and H_theta at points (N, 3) on r = a."""
    pts = np.asarray(pts, dtype=float)
    r = np.linalg.norm(pts, axis=1)
    cos_t = np.clip(pts[:, 2] / r, -1.0, 1.0)
    sin_t = np.sqrt(np.maximum(0.0, 1.0 - cos_t**2))
    phi = np.arctan2(pts[:, 1], pts[:, 0])

    L = len(B) - 1
    P = np.zeros((L + 1, len(r)))
    dP = np.zeros((L + 1, len(r)))
    P[0] = 1.0
    if L >= 1:
        P[1] = cos_t
        dP[1] = 1.0
    for l in range(2, L + 1):
        P[l] = ((2 * l - 1) * cos_t * P[l - 1] - (l - 1) * P[l - 2]) / l
        dP[l] = ((2 * l - 1) * (P[l - 1] + cos_t * dP[l - 1]) - (l - 1) * dP[l - 2]) / l

    Ephi = np.zeros(len(r), dtype=complex)
    Htheta = np.zeros(len(r), dtype=complex)
    for l in range(1, L + 1):
        # d P_l(cos t) / d theta = -sin(theta) * dP_l/d(cos t)
        dP_dtheta = -sin_t * dP[l]
        Htheta += -(A[l] * (a ** (l - 1)) + B[l] * (a ** (-l - 2))) * dP_dtheta
        c_j = -1j * omega * MU0 * a / (l * (l + 1)) * (l * A[l] * (a ** (l - 1)) - (l + 1) * B[l] * (a ** (-l - 2)))
        Ephi += c_j * dP_dtheta

    ephi = np.column_stack([-np.sin(phi), np.cos(phi), np.zeros(len(r))])
    et = np.column_stack([cos_t * np.cos(phi), cos_t * np.sin(phi), -sin_t])
    return Ephi[:, None] * ephi, Htheta[:, None] * et


def solve_e_psi_low_level(mesh, H_fn, sigma=SIGMA, mu_r=MU_R, omega=OMEGA):
    """Assemble and solve the E-psi system via the low-level operator API (dense LU)."""
    mu = MU0 * mu_r
    k = mesh_bem.wavenumber_from_k2(-1j * omega * mu * sigma)
    surf = mesh_bem.Surface(mesh)
    P0, P1, RWG = surf.P0(), surf.P1(), surf.RWG()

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

    hs = mesh_bem.edge_circulations(RWG, H_fn)
    qs = mesh_bem.normal_components(P0, H_fn)

    iwmu = 1j * omega * mu
    A = np.block([
        [E, -iwmu * (Ac @ G.toarray())],
        [1j / (omega * MU0) * (B @ D.toarray()), W + alpha * np.outer(m, m)],
    ])
    rhs = np.concatenate([-iwmu * (Ac @ hs), -B @ qs])
    x = np.linalg.solve(A, rhs)
    e, psi = x[:RWG.ndofs], x[RWG.ndofs:]
    h = hs - G @ psi
    # Time-averaged Ohmic losses P = -1/2 Re(e^T Tw conj(-h))
    power = float(-0.5 * np.real(e @ (Tw @ np.conj(-h))))
    return dict(e=e, psi=psi, h=h, hs=hs, qs=qs, power=power, P1=P1)


def test_octasphere_element_counts():
    counts = [len(mesh_proc.generate.octasphere(A_SPHERE, lv).get_cells_type("triangle")) for lv in (2, 3, 4, 5)]
    assert counts == [128, 512, 2048, 8192]


def test_biot_savart_analytical_vs_line_mesh():
    H_loop = mesh_bem.loop_coil_field((0, 0, 0), (0, 0, 1), R_COIL, I_COIL)
    # On-axis center field: H_z(0) = I / (2 R)
    h0 = H_loop(np.array([[0.0, 0.0, 0.0]]))[0]
    assert np.allclose(h0, [0.0, 0.0, I_COIL / (2.0 * R_COIL)], rtol=1e-12, atol=1e-12)

    # Discrete line mesh (mesh_proc.generate.circle) converges at O(1/n^2) to analytical loop
    errs = []
    for n in (64, 256):
        coil_mesh = mesh_proc.generate.circle(R_COIL, n)
        H_line = mesh_bem.line_mesh_coil_field(coil_mesh, I_COIL)
        H_poly = mesh_bem.polygon_coil_field(mesh_bem.wire_loops(coil_mesh)[0], I_COIL)
        val_loop = H_loop(EVAL_POINTS)
        val_line = H_line(EVAL_POINTS)
        val_poly = H_poly(EVAL_POINTS)
        assert np.allclose(val_line, val_poly, rtol=1e-12, atol=1e-12)
        errs.append(np.linalg.norm(val_line - val_loop) / np.linalg.norm(val_loop))
    assert errs[1] < 1e-3 and errs[1] < errs[0] / 10.0


def test_sphere_loop_low_level_vs_eddy3d():
    """Fast check (128 elements): low-level operator API matches the H-psi drivers for both coil models."""
    mesh = mesh_proc.generate.octasphere(A_SPHERE, 2)
    H_loop = mesh_bem.loop_coil_field((0, 0, 0), (0, 0, 1), R_COIL, I_COIL)
    coil_mesh = mesh_proc.generate.circle(R_COIL, 256)
    H_line = mesh_bem.line_mesh_coil_field(coil_mesh, I_COIL)
    wire_pts = mesh_bem.wire_loops(coil_mesh)[0]

    sol_loop = eddy3d_hpsi.run(mesh, mesh_bem.EddyScene(
        FREQ, [dict(domain=1, sigma=SIGMA, mu_r=MU_R)], coils=[(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, R_COIL, I_COIL)]),
        compression=mesh_bem.Dense())
    sol_wire = mesh_bem.cpp_drivers.eddy3d_hpsi(mesh, mesh_bem.EddyScene(
        FREQ, [dict(domain=1, sigma=SIGMA, mu_r=MU_R)], wires=[dict(points=wire_pts, current=I_COIL)]),
        solver=dict(hmatrix=False))
    low_loop = solve_e_psi_low_level(mesh, H_loop)
    low_line = solve_e_psi_low_level(mesh, H_line)

    # Low-level API reproduces solve_eddy3d to machine/quadrature precision
    assert np.linalg.norm(low_loop["e"] - sol_loop.coefficients["e"]) < 1e-6 * np.linalg.norm(sol_loop.coefficients["e"])
    assert np.linalg.norm(low_loop["psi"] - sol_loop.coefficients["psi"]) < 1e-6 * np.linalg.norm(sol_loop.coefficients["psi"])
    assert abs(low_loop["power"] - sol_loop["conductors"][0]["loss_W"]) < 1e-6 * low_loop["power"]

    assert np.linalg.norm(low_line["e"] - sol_wire.coefficients["e"]) < 1e-6 * np.linalg.norm(sol_wire.coefficients["e"])
    assert abs(low_line["power"] - sol_wire["conductors"][0]["loss_W"]) < 1e-6 * low_line["power"]
    # 256-segment line mesh matches analytical circular loop within 0.05%
    assert abs(low_line["power"] - low_loop["power"]) < 5e-4 * low_loop["power"]


@pytest.mark.slow
def test_sphere_loop_convergence_study():
    """Full convergence study on 128, 512, 2048, 8192 triangles (octasphere levels 2..5)."""
    _, B_coef, P_exact, kappa = analytical_multipole()
    assert np.isclose(kappa.real, np.sqrt(OMEGA * SIGMA * MU0 * MU_R / 2.0), rtol=1e-12)
    assert np.isclose(kappa.imag, kappa.real, rtol=1e-12)

    H_r_exact = eval_reaction_H(EVAL_POINTS, B_coef)
    H_loop = mesh_bem.loop_coil_field((0, 0, 0), (0, 0, 1), R_COIL, I_COIL)

    err_P_list, err_Hr_list, err_psi_list = [], [], []
    for level in (2, 3, 4, 5):
        mesh = mesh_proc.generate.octasphere(A_SPHERE, level)
        use_hm = level >= 4
        solver_opts = dict(hmatrix=use_hm, aca_eps=1e-6, tol=1e-6) if use_hm else dict(hmatrix=False)
        sol = mesh_bem.cpp_drivers.eddy3d_hpsi(mesh, mesh_bem.EddyScene(
            FREQ, [dict(domain=1, sigma=SIGMA, mu_r=MU_R)], coils=[(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, R_COIL, I_COIL)]),
            solver=solver_opts)
        P_bem = sol["conductors"][0]["loss_W"]
        err_P = abs(P_bem - P_exact) / P_exact
        H_r_bem = sol.fields(EVAL_POINTS, part="reaction")["H"]
        err_Hr = float(np.linalg.norm(H_r_bem - H_r_exact) / np.linalg.norm(H_r_exact))

        P1 = mesh_bem.Surface(mesh).P1()
        psi_exact = eval_reaction_psi(P1.dof_points, B_coef)
        err_psi = float(np.linalg.norm(sol.coefficients["psi"] - psi_exact) / np.linalg.norm(psi_exact))

        err_P_list.append(err_P)
        err_Hr_list.append(err_Hr)
        err_psi_list.append(err_psi)

        # Cross-check low-level operator API at 128 and 512 elements
        if level <= 3:
            low = solve_e_psi_low_level(mesh, H_loop)
            assert abs(low["power"] - P_bem) < 1e-6 * P_bem
            assert np.linalg.norm(low["psi"] - sol.coefficients["psi"]) < 1e-6 * np.linalg.norm(sol.coefficients["psi"])

    # Monotonic convergence at every refinement step (~O(h^2) => factor ~3-4 per level)
    for i in range(1, len(err_P_list)):
        assert err_P_list[i] < 0.4 * err_P_list[i - 1]
        assert err_Hr_list[i] < 0.4 * err_Hr_list[i - 1]
        assert err_psi_list[i] < 0.4 * err_psi_list[i - 1]

    # Final 8192-triangle accuracy
    assert err_P_list[-1] < 5e-3
    assert err_Hr_list[-1] < 5e-3
    assert err_psi_list[-1] < 1e-2
