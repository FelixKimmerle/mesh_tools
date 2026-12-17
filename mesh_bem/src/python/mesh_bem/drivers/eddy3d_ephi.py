"""E-phi driver for 3D eddy currents: the E-based BEM-BEM coupling written out from the building blocks.

Hiptmair, "Boundary element methods for eddy current computation" (2007), eq. (38) / (46)-(47); its
Galerkin discretisation as in Mylonas, "Shape Optimization with Boundary Elements" (MSc thesis, ETH
Zurich, 2015), eq. (2.26)-(2.28), (2.39)-(2.44). Frequency domain, exp(+i w t), conductors in air, kappa^2 = i w mu_c sigma (k = i kappa).

Unknowns on the conductor surfaces (normals into the air):

    u        = gamma_t^- E, the tangential E (Whitney edge functions w_j = n x f_j: RWG dofs read
               as circulations)
    lambda'  = mu0 / mu_c gamma_N^- E = i w mu0 n x H as RWG coefficients
             = T phi + Z alpha:  phi (P1) a surface stream function, alpha one weight per cohomology
               loop of the surfaces (all 2g dual cochains Z: no classification of the loops needed)

System (Mylonas (2.44), with N^kappa = -EFIE_k, A^kappa = EFIE_k / k^2, C = MFIE, Tt = [T | Z]):

    [ N0 + N^kappa / mu_r      -MFIE^T Tt                   ] [ u ]   [  i w mu0 <H_s, f_i> ]
    [ Tt^T MFIE                 Tt^T (A0 + mu_r A^kappa) Tt  ] [ y ] = [ -i w mu0 Tt^T <A_s, f_m> ]
                                + alpha m m^T (constants of phi)

(C, the Maxwell double layer <{gamma_t} curl psi_A(R u), mu>, is the "maxwell_mfie" operator with the
test / trial orientation of mesh_bem; B = -C^T.)

Surface impedance condition (optional per conductor, impedance_bc=True; for skin depths small against the
conductor): the conductor's own terms are its interior Calderon identities, which reduce to the identity
terms 1/2 Mx lambda' (first row) and -1/2 Mx u (second row; Mx the twisted mass <f_i, f_j x n>). With the
Leontovich condition E_t = Z_s n x H, Z_s = sqrt(i w mu_c / sigma), i.e. M e = Z_s Mx h, the first becomes
local in u:

    [ N0 + i w mu0 / (2 Z_s) M     -MFIE_0^T Tt              ] [ u ]
    [ Tt^T (MFIE_0 - Mx / 2)        Tt^T A0 Tt + alpha m m^T  ] [ y ]   (no conductor operators k_c)

N0 = D^T V0 D, A0 = vector single layer and the k = 0 MFIE couple all conductors (the air); the
k_c operators act within each conductor. The right-hand side uses the interior Calderon identities of
the source field (smooth and curl curl E_s = 0 in the conductors): <gamma_N E_s, v> / mu0 and
<gamma_t E_s, mu>. Theorem 12 of Hiptmair (2007): the problem is elliptic on the whole space of
divergence-free surface currents, including all 2g cohomology fields, so the Galerkin method with every
dual cochain is stable and needs to know nothing about inside / outside. Manual: chapter "Eddy
currents in 3D: E-phi".

Traces for the formulation-neutral solution: e = n x E = -u (RWG), h = tangential H as edge circulations
= i / (w mu0) Tt y.

    python -m mesh_bem.drivers.eddy3d_ephi --mesh ring.vtu --frequency 50 \\
        --conductor domain=1,sigma=5.8e7 --coil 0,0,-0.01,0,0,1,0.08,100 --out ring_result.vtu
"""
import argparse
import time

import numpy as np

import mesh_io
import mesh_proc
import mesh_bem as bem
from mesh_bem.drivers.eddy3d_hpsi import conductor_surfaces, scene_from_args


def run(mesh, scene, compression=None, solver="auto", tol=1e-8, preconditioner="ilu", verbose=False):
    """Solve the scene on `mesh` (mesh_io.Mesh) with the E-phi formulation; returns a mesh_bem.EddySolution.

    compression: bem.Dense() or bem.HMatrix(...) (default: dense below 3000 cells);
    solver: "lu", "gmres" or "auto" (LU for dense operators, GMRES for H-matrices)."""
    t0 = time.perf_counter()
    if any(w["voltage_driven"] for w in scene.wires):
        raise NotImplementedError("voltage-driven wires: not in the E-phi driver yet")
    if any(c["driven"] for c in scene.conductors):
        raise NotImplementedError("driven rings (prescribed handle current): not in the E-phi driver yet")
    if not scene.has_source:
        raise ValueError("the E-phi driver needs a source field")
    w, mu0 = scene.omega, scene.mu0
    log = print if verbose else (lambda *a, **k: None)

    # 1. surfaces and spaces ------------------------------------------------------------------
    mesh, cells_of = conductor_surfaces(mesh, scene)
    surf = bem.Surface(mesh)
    if not surf.closed:
        raise ValueError("the conductor surfaces must be closed")
    p0, p1 = surf.P0(), surf.P1()
    rwg = [surf.RWG(cells=list(map(int, c))) for c in cells_of]
    ncond, nv = len(rwg), p1.ndofs
    if compression is None:
        compression = bem.Dense() if surf.num_cells < 3000 else bem.HMatrix()
    if solver == "auto":
        solver = "lu" if compression.kind == "dense" else "gmres"
    T = [bem.gradient_matrix(p1, r) for r in rwg]    # P1 -> RWG: curl_Gamma phi = T phi (as RWG)
    D = [bem.divergence_matrix(r, p0) for r in rwg]  # RWG -> P0
    log(f"surfaces: {surf.num_cells} cells, {nv} P1, {sum(r.ndofs for r in rwg)} RWG dofs, {compression}")

    # 2. source data: loads of the source field, and h_s / q_s for the traces --------------------
    load_H = [1j * w * mu0 * bem.tangential_load(r, scene.H_source) for r in rwg]   # <gamma_N E_s, w_i> / mu0 * mu0
    load_A = [-1j * w * mu0 * bem.tangential_load(r, scene.A_source) for r in rwg]  # <gamma_t E_s, f_m>
    hs = np.concatenate([bem.edge_circulations(r, scene.H_source) for r in rwg])
    qs = bem.normal_components(p0, scene.H_source)

    # 3. topology: the cohomology basis from the connectivity alone (no classification) ----------
    coh = mesh_proc.surface_cohomology(mesh)
    g2 = len(coh["generators"])
    Tt = [bem.hstack([T[c], bem.cochain_matrix(coh, rwg[c])]) if g2 else T[c] for c in range(ncond)]
    log(f"genus {coh['genus']}: {g2} cochain unknowns")

    # 4. operators: the air (k = 0, all conductors together) and each conductor (k_c) -------------
    V0 = bem.assemble("single_layer", p0, p0, compression=compression)
    A0 = [[bem.assemble("vector_single_layer", rwg[c], rwg[d], compression=compression) for d in range(ncond)]
          for c in range(ncond)]
    M0 = [[bem.assemble("maxwell_mfie", rwg[c], rwg[d], compression=compression) for d in range(ncond)]
          for c in range(ncond)]
    # the conductor's own terms: interior Calderon (k_c operators) or the impedance condition
    N_own, M1_own, M2_own, A_own = [], [], [], []  # N, -MFIE^T (first row), MFIE (second row), A
    for c, cd in enumerate(scene.conductors):
        mu = mu0 * cd["mu_r"]
        if cd["impedance_bc"]:
            Zs = np.sqrt(1j * w * mu / cd["sigma"])
            N_own.append((1j * w * mu0 / (2 * Zs)) * bem.mass(rwg[c], rwg[c]))  # 1/2 Mx lambda' by M e = Zs Mx h
            M1_own.append(0)
            M2_own.append(-0.5 * bem.mass(rwg[c], rwg[c], twisted=True))       # -1/2 Mx u
            A_own.append(0)
        else:
            k = bem.wavenumber_from_k2(-1j * w * mu * cd["sigma"])
            E = bem.assemble("maxwell_efie", rwg[c], rwg[c], k=k, compression=compression)
            Mk = bem.assemble("maxwell_mfie", rwg[c], rwg[c], k=k, compression=compression)
            N_own.append(-1.0 / cd["mu_r"] * E)  # N^kappa / mu_r, N^kappa = kappa^2 A^kappa = -EFIE_k
            M1_own.append(Mk)
            M2_own.append(Mk)
            A_own.append(cd["mu_r"] / k**2 * E)  # mu_r A^kappa, A^kappa = VSL_k + kappa^-2 D^T V_k D = EFIE_k / k^2
        log(f"conductor {cd['domain']}: {rwg[c].ndofs} RWG dofs{', impedance condition' if cd['impedance_bc'] else ''}, "
            f"{time.perf_counter() - t0:.2f}s")
    # block operators on the concatenated RWG dofs of all conductors
    N = bem.block([[D[c].T @ V0 @ D[d] + (N_own[c] if c == d else 0) for d in range(ncond)] for c in range(ncond)])
    M1 = bem.block([[M0[c][d] + (M1_own[c] if c == d else 0) for d in range(ncond)] for c in range(ncond)])
    M2 = bem.block([[M0[c][d] + (M2_own[c] if c == d else 0) for d in range(ncond)] for c in range(ncond)])
    A = bem.block([[A0[c][d] + (A_own[c] if c == d else 0) for d in range(ncond)] for c in range(ncond)])
    Ttall = bem.vstack(Tt)

    # 5. the system: Mylonas (2.44) with the cohomology columns; constants of phi stabilised --------
    S = Ttall.T @ A @ Ttall
    m = bem.basis_integrals(p1)
    comp = _p1_components(mesh, p1)
    unit = np.zeros(S.shape[1], dtype=complex)
    scale = 0.0
    for i in range(min(nv, 8)):
        unit[i] = 1.0
        scale = max(scale, abs((S @ unit)[i]))
        unit[i] = 0.0
    alpha = scale / (m @ m) * nv
    pad = np.zeros(g2)
    stab = sum(bem.rank_one(alpha * np.r_[np.where(comp == j, m, 0), pad] + 0j, np.r_[np.where(comp == j, m, 0), pad] + 0j,
                            diagonal_near_field=True) for j in np.unique(comp))
    system = bem.block([[N, -1.0 * (M1.T @ Ttall)], [Ttall.T @ M2, S + stab]])
    b = np.concatenate([np.concatenate(load_H), Ttall.T @ np.concatenate(load_A)])
    t_assembly = time.perf_counter() - t0

    # 6. solve ------------------------------------------------------------------------------------
    t1 = time.perf_counter()
    iterations = 0
    if solver == "lu":
        x = bem.lu_factor(system).solve(b)
    else:
        x, info = bem.gmres(system, b, M=bem.preconditioner(system, preconditioner), tol=tol)
        iterations = info.iterations
        log(info)
    log(f"assembly {t_assembly:.2f}s, solve {time.perf_counter() - t1:.2f}s")
    ne = N.shape[0]
    u, y = x[:ne], x[ne:]

    # 7. the traces: e = n x E = -u, h = tangential H = i / (w mu0) lambda' --------------------------
    h = (1j / (w * mu0)) * (Ttall @ y)
    return bem.EddySolution.from_traces(scene, rwg, p0, p1, -u, h, hs, qs, unknowns=len(b), iterations=iterations)


def cohomology_weights(solution_y, nv):
    """The weights alpha of the cohomology loops in a solution vector y = [phi; alpha]."""
    return solution_y[nv:]


def _p1_components(mesh, p1):
    """The connected surface of every P1 dof (one constant of phi per surface)."""
    node_comp = np.empty(mesh.num_points, dtype=np.int64)
    cell_comp = np.asarray(mesh_proc.surface_topology(mesh).component)
    start = 0
    for blk in mesh.cells:
        n = len(blk.data)
        node_comp[np.asarray(blk.data).ravel()] = np.repeat(cell_comp[start:start + n], blk.data.shape[1])
        start += n
    return node_comp[np.asarray(p1.parent_id)]


def main(argv=None):
    p = argparse.ArgumentParser(prog="python -m mesh_bem.drivers.eddy3d_ephi",
                                description=__doc__.split("\n\n")[0])
    p.add_argument("--mesh", required=True, help="surface mesh (any mesh_io format)")
    p.add_argument("--frequency", type=float, required=True)
    p.add_argument("--conductor", action="append", default=[], required=True,
                   help="domain=1,sigma=5.8e7[,mu_r=1][,name=...] (repeatable)")
    p.add_argument("--coil", action="append", default=[], help="cx,cy,cz,ax,ay,az,radius,current (repeatable)")
    p.add_argument("--uniform-H", help="Hx,Hy,Hz [A/m]")
    p.add_argument("--mu0", type=float, default=4e-7 * np.pi)
    p.add_argument("--compression", choices=["dense", "hmatrix"], default=None)
    p.add_argument("--eps", type=float, default=1e-6, help="H-matrix accuracy")
    p.add_argument("--solver", choices=["auto", "lu", "gmres"], default="auto")
    p.add_argument("--out", help="write the solution (surface + fields + state) to this VTU")
    p.add_argument("-v", "--verbose", action="store_true")
    args = p.parse_args(argv)
    compression = None if args.compression is None else (
        bem.Dense() if args.compression == "dense" else bem.HMatrix(eps=args.eps))
    sol = run(mesh_io.read(args.mesh), scene_from_args(args), compression=compression, solver=args.solver,
              verbose=args.verbose)
    for c in sol["conductors"]:
        print(f"conductor {c['domain']}: losses {c['loss_W']:.6g} W")
    if args.out:
        sol.save(args.out)
        print("written", args.out)


if __name__ == "__main__":
    main()
