"""H-psi driver for 3D eddy currents: the formulation written out from the building blocks.

Frequency domain, exp(+i w t), conductors in air. Unknowns on the conductor surfaces (normals into
the air):

    e    = n x E per conductor (RWG coefficients)
    psi  the reaction magnetic scalar potential of the air (P1)
    I_a  one net current per handle a of the conductors (genus g)

Equations:

    conductor c (Maxwell-Calderon):  E_c e_c + (1/2 T + M_c) j_c = 0,   j_c = i w mu_c h_c
        or the surface impedance condition  M e_c = Z_s T h_c,  Z_s = sqrt(i w mu / sigma)
    air (exterior Laplace, hypersingular form):  W psi + B q = 0,  B = (1/2 M01 + K)^T,
        q = H_s.n + i/(w mu0) div e          (W stabilised: one mean value per surface)
    handle a: Faraday's law along its outside-bounding loop pushed into the air
        (or a prescribed current for a driven ring)
    voltage-driven wire v (circuit equation):  V_v = R_v I_v + i w Phi_v,  Phi_v = the flux through
        the wire (external sources, all wires through their inductances, reaction of the conductors);
        by superposition: one solve for the prescribed sources and one per wire with unit current

with the tangential H as edge circulations  h = h_s - T psi + sum_a I_a Z_a  (T: surface gradient of
P1, Z_a: the current fields of the handles, period 1 around the tube of handle a and 0 around the
holes). The current fields need to know which loops bound inside / outside the conductor: that is
mesh_proc.classify_loops, from the geometry. Manual: chapter "Eddy currents in 3D: H-psi".

    python -m mesh_bem.drivers.eddy3d_hpsi --mesh ring.vtu --frequency 50 \\
        --conductor domain=1,sigma=5.8e7 --coil 0,0,-0.01,0,0,1,0.08,100 --out ring_result.vtu

The C++ driver with the same steps: mesh_bem.cpp_drivers.eddy3d_hpsi (drivers/eddy3d_hpsi.cpp).
"""
import argparse
import time

import numpy as np

import mesh_io
import mesh_proc
import mesh_bem as bem


def conductor_surfaces(mesh, scene):
    """The surface cells of every conductor of the scene, normals into the air.

    Meshes with domain tags (dom_minus / dom_plus cell data, e.g. from gmsh or the mesh_proc
    generators) are used as they are; untagged meshes (STL, OBJ) get their bodies from the geometry
    (mesh_proc.solid_bodies: dom_minus = body + 1)."""
    tagged = all("dom_minus" in b.cell_data and "dom_plus" in b.cell_data for b in mesh.cells)
    if not tagged:
        mesh = mesh_proc.orient_solids(mesh)
    bm = bem.Mesh(mesh)
    dom_minus, dom_plus = np.asarray(bm.dom_minus), np.asarray(bm.dom_plus)
    cells = []
    for c in scene.conductors:
        d = c["domain"]
        if np.any(dom_plus == d):
            raise ValueError(f"conductor {d}: some cells point into it (flip them, or use mesh_proc.orient_solids)")
        mine = np.flatnonzero(dom_minus == d)
        if len(mine) == 0:
            raise ValueError(f"conductor {d}: no surface cells with dom_minus = {d}")
        if np.any(dom_plus[mine] != 0):
            raise ValueError(f"conductor {d}: every conductor must be surrounded by air (dom_plus = 0)")
        cells.append(mine)
    return mesh, cells


def faraday_loop_quadrature(mesh, generators, combination, offset):
    """Quadrature points x_p and weights dl_p of the loop sum_j combination[j] * generator_j, pushed
    `offset` (x local mesh size) into the air; points graded towards the corners (where the
    potentials of the surface vary on the scale of the offset)."""
    gx, gw = bem.graded_gauss(5, 6, 0.2)
    pts, dls = [], []
    for coeff, gen in zip(combination, generators):
        if coeff == 0:
            continue
        poly = mesh_proc.pushed_loop(mesh, np.asarray(gen["nodes"], dtype=np.int64), offset)
        a, b = poly, np.roll(poly, -1, axis=0)
        for t, w in [(0.5 * gx, 0.5 * gw), (1.0 - 0.5 * gx, 0.5 * gw)]:
            pts.append((a[:, None, :] + t[None, :, None] * (b - a)[:, None, :]).reshape(-1, 3))
            dls.append((coeff * w[None, :, None] * (b - a)[:, None, :]).reshape(-1, 3))
    return np.concatenate(pts), np.concatenate(dls)


def run(mesh, scene, compression=None, solver="auto", tol=1e-8, preconditioner="ilu", loop_offset=0.01,
        verbose=False):
    """Solve the scene on `mesh` (mesh_io.Mesh) with the H-psi formulation; returns a mesh_bem.EddySolution.

    compression: bem.Dense() or bem.HMatrix(...) (default: dense below 3000 cells);
    solver: "lu", "gmres" or "auto" (LU for dense operators, GMRES for H-matrices)."""
    t0 = time.perf_counter()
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
    sizes = [r.ndofs for r in rwg]
    offsets = np.concatenate([[0], np.cumsum(sizes)])
    ne = int(offsets[-1])
    if compression is None:
        compression = bem.Dense() if surf.num_cells < 3000 else bem.HMatrix()
    if solver == "auto":
        solver = "lu" if compression.kind == "dense" else "gmres"
    T = [bem.gradient_matrix(p1, r) for r in rwg]          # P1 -> edge circulations
    D = [bem.divergence_matrix(r, p0) for r in rwg]        # RWG -> P0
    Tw = [bem.mass(r, r, twisted=True) for r in rwg]       # <f_i, f_j x n>
    log(f"surfaces: {surf.num_cells} cells, {nv} P1, {ne} RWG dofs, {compression}")

    # 2. sources: the prescribed part, and a unit current in each voltage-driven wire (superposition)
    wires = scene.wires
    vdriven = [i for i, wr in enumerate(wires) if wr["voltage_driven"]]
    if vdriven:
        fixed = scene.with_wire_currents([0 if wr["voltage_driven"] else wr["current"] for wr in wires])
        parts = [(fixed.H_source, fixed.A_source)]
        parts += [(bem.polygon_coil_field(wires[v]["points"], 1.0), bem.polygon_coil_potential(wires[v]["points"], 1.0))
                  for v in vdriven]
    else:
        parts = [(scene.H_source, scene.A_source) if scene.has_source else (None, None)]

    def source_data(H):  # edge circulations h_s and normal components q_s of H_s
        if H is None:
            return np.zeros(ne, dtype=complex), np.zeros(p0.ndofs, dtype=complex)
        return np.concatenate([bem.edge_circulations(r, H) for r in rwg]), bem.normal_components(p0, H)

    # 3. topology: cohomology (connectivity) and the inside / outside classification (geometry) --
    coh = mesh_proc.surface_cohomology(mesh)
    G = coh["genus"]
    edge_of = [np.asarray(r.parent_id) for r in rwg]
    if G:
        loops = mesh_proc.classify_loops(mesh, coh)
        Z = [loops["current_fields"][:, e].T for e in edge_of]  # (ndofs_c, G) per conductor
    else:
        loops, Z = None, [np.zeros((n, 0)) for n in sizes]
    log(f"genus {G}")

    # 4a. the air: W psi + B q with the stabilisation of the constants --------------------------
    triangles = all(b.type == "triangle" for b in mesh.cells)
    if compression.kind == "hmatrix" and triangles:
        V0 = bem.assemble("single_layer", p0, p0, compression=compression)
        W = sum(C.T @ V0 @ C for C in bem.surface_curl_matrices(p1, p0))  # W = sum_d C_d^T V0 C_d
    else:
        W = bem.assemble("hypersingular", p1, p1, compression=compression)
    K = bem.assemble("double_layer", p0, p1, compression=compression)
    B = (0.5 * bem.mass(p0, p1) + K).T
    m = bem.basis_integrals(p1)
    node_comp = np.empty(mesh.num_points, dtype=np.int64)
    cell_comp = np.asarray(mesh_proc.surface_topology(mesh).component)
    start = 0
    for blk in mesh.cells:
        n = len(blk.data)
        node_comp[np.asarray(blk.data).ravel()] = np.repeat(cell_comp[start:start + n], blk.data.shape[1])
        start += n
    comp = node_comp[np.asarray(p1.parent_id)]
    e_unit = np.zeros(nv, dtype=complex)
    scale = 0.0
    for i in range(min(nv, 8)):
        e_unit[i] = 1.0
        scale = max(scale, abs((W @ e_unit)[i]))
        e_unit[i] = 0.0
    alpha = scale / (m @ m) * nv
    stab = sum(bem.rank_one(alpha * np.where(comp == k, m, 0) + 0j, np.where(comp == k, m, 0) + 0j,
                            diagonal_near_field=True) for k in np.unique(comp))
    blocks = [[None] * (ncond + 1) for _ in range(ncond + 1)]
    blocks[ncond][ncond] = W + stab
    rhs_ops = [None] * ncond  # conductor rows: rhs_c = rhs_ops[c] @ h_s,c

    # 4b. the conductors: Calderon identity (or the impedance condition) -------------------------
    Icols = np.zeros((ne + nv, G), dtype=complex)  # handle currents in the conductor / psi rows
    for c, cd in enumerate(scene.conductors):
        mu = mu0 * cd["mu_r"]
        sl = slice(offsets[c], offsets[c + 1])
        if cd["impedance_bc"]:
            Zs = np.sqrt(1j * w * mu / cd["sigma"])
            blocks[c][c] = bem.mass(rwg[c], rwg[c])
            blocks[c][ncond] = Zs * (Tw[c] @ T[c])
            rhs_ops[c] = Zs * Tw[c]
            Icols[sl] = -Zs * (Tw[c] @ Z[c].astype(complex)) if G else Icols[sl]
        else:
            k = bem.wavenumber_from_k2(-1j * w * mu * cd["sigma"])
            E = bem.assemble("maxwell_efie", rwg[c], rwg[c], k=k, compression=compression)
            Mf = bem.assemble("maxwell_mfie", rwg[c], rwg[c], k=k, compression=compression)
            Ac = 0.5 * Tw[c] + Mf
            blocks[c][c] = E
            blocks[c][ncond] = -1j * w * mu * (Ac @ T[c])
            rhs_ops[c] = -1j * w * mu * Ac
            Icols[sl] = 1j * w * mu * (Ac @ Z[c].astype(complex)) if G else Icols[sl]
        blocks[ncond][c] = (1j / (w * mu0)) * (B @ D[c])
        log(f"conductor {cd['domain']}: {sizes[c]} RWG dofs, {time.perf_counter() - t0:.2f}s")

    # 4c. the handles: columns through the vector single layer, rows from Faraday's law ----------
    Irows = np.zeros((G, ne + nv + G), dtype=complex)
    faraday = []  # per handle: (quadrature points, dl, [F_sl per conductor]) for the right-hand sides
    drive = np.full(G, np.nan, dtype=complex)  # prescribed handle currents (driven rings)
    loop_axes, loop_conductor = [], []
    if G:
        V = [[bem.assemble("vector_single_layer", rwg[a], rwg[b], compression=compression) for b in range(ncond)]
             for a in range(ncond)]
        for a in range(G):  # psi rows: W psi = T^T V (T psi - sum_a I_a Z_a)
            VZ = [sum(V[i][j] @ Z[j][:, a].astype(complex) for j in range(ncond)) for i in range(ncond)]
            Icols[ne:, a] -= sum(T[i].T @ VZ[i] for i in range(ncond))
        conductor_of_edge = np.full(surf.num_edges, -1)
        for c, e in enumerate(edge_of):
            conductor_of_edge[e] = c
        nodes = np.asarray(mesh.points, dtype=float)
        edges = np.asarray(surf.edges)
        for a in range(G):
            chain = loops["outside_chains"][a]  # Faraday loop a as edge coefficients
            pts, dls = faraday_loop_quadrature(mesh, coh["generators"], loops["outside_bounding"][a], loop_offset)
            F = []
            for c in range(ncond):
                sl = slice(offsets[c], offsets[c + 1])
                F_sl, F_curl = bem.rwg_line_functionals(rwg[c], pts, dls)
                Irows[a, sl] += -chain[edge_of[c]] - F_curl           # -oint E.dl (n x E part, curl part)
                Irows[a, ne:ne + nv] += 1j * w * mu0 * (T[c].T @ F_sl)  # i w mu0 oint A_r.dl, g = -h
                Irows[a, ne + nv:] -= 1j * w * mu0 * (F_sl @ Z[c])
                F.append(F_sl)
            faraday.append((pts, dls, F))
            # orientation: a positive I_a circulates counter-clockwise about this axis
            on = np.flatnonzero(chain)
            area = 0.5 * (chain[on, None] * np.cross(nodes[edges[on, 0]], nodes[edges[on, 1]])).sum(axis=0)
            loop_axes.append(area / np.linalg.norm(area))
            loop_conductor.append(int(conductor_of_edge[on[0]]))
        for c, cd in enumerate(scene.conductors):  # driven rings: I_a = s * current
            if not cd["driven"]:
                continue
            handles = [a for a in range(G) if loop_conductor[a] == c]
            if len(handles) != 1:
                raise ValueError(f"a driven conductor needs exactly one hole, domain {cd['domain']} has {len(handles)}")
            a = handles[0]
            Irows[a] = 0
            Irows[a, ne + nv + a] = 1
            drive[a] = np.sign(np.dot(loop_axes[a], cd["axis"]) or 1.0) * cd["current"]

    # 4d. the whole system and the right-hand side of a source part -------------------------------
    main = bem.block(blocks)
    if G:
        system = bem.block([[main, Icols], [Irows[:, :ne + nv], Irows[:, ne + nv:]]], near_field=True)
    else:
        system = main

    def rhs_for(hs, qs, A, prescribed):
        b = [rhs_ops[c] @ hs[offsets[c]:offsets[c + 1]] for c in range(ncond)] + [-(B @ qs)]
        bI = np.zeros(G, dtype=complex)
        for a, (pts, dls, F) in enumerate(faraday):
            bI[a] = 1j * w * mu0 * sum(F[c] @ hs[offsets[c]:offsets[c + 1]] for c in range(ncond))
            if A is not None:
                bI[a] -= 1j * w * mu0 * np.sum(A(pts) * dls)
            if not np.isnan(drive[a]):  # driven ring: the prescribed current (in the first part only)
                bI[a] = drive[a] if prescribed else 0
        return np.concatenate(b + [bI])

    data = [source_data(H) for H, _ in parts]
    rhs = [rhs_for(hs, qs, A, k == 0) for k, ((hs, qs), (_, A)) in enumerate(zip(data, parts))]
    t_assembly = time.perf_counter() - t0

    # 5. solve (one right-hand side per source part) -----------------------------------------------
    t1 = time.perf_counter()
    iterations = 0
    if solver == "lu":
        lu = bem.lu_factor(system)
        xs = [lu.solve(b) for b in rhs]
    else:
        M = bem.preconditioner(system, preconditioner)
        xs = []
        for b in rhs:
            x, info = bem.gmres(system, b, M=M, tol=tol)
            iterations = max(iterations, info.iterations)
            xs.append(x)
            log(info)
    log(f"assembly {t_assembly:.2f}s, solve {time.perf_counter() - t1:.2f}s")

    def traces(x, hs):  # tangential H as edge circulations: h = h_s - T psi + Z I
        psi, I = x[ne:ne + nv], x[ne + nv:]
        return np.concatenate([hs[offsets[c]:offsets[c + 1]] - T[c] @ psi + (Z[c] @ I if G else 0)
                               for c in range(ncond)])

    def solution(x, hs, qs, sc, wire_results=()):
        return bem.EddySolution.from_traces(sc, rwg, p0, p1, x[:ne], traces(x, hs), hs, qs, psi=x[ne:ne + nv],
                                            loop_currents=x[ne + nv:], loop_axes=loop_axes,
                                            loop_conductor=loop_conductor, unknowns=len(rhs[0]),
                                            iterations=iterations, wires=wire_results)

    # 6. wires: the circuit equations of the voltage-driven ones,
    #    V_v = R_v I_v + i w (Phi_ext,v + sum_u L_vu I_u + Phi_reaction,v)
    if not wires:
        (hs, qs), x = data[0], xs[0]
        return solution(x, hs, qs, scene)
    L = scene.wire_inductance()
    A_ext = scene.with_wire_currents([0] * len(wires)).A_source  # uniform field and circular coils
    reaction = lambda sol, v: sol.coil(wires[v]["points"])["flux_reaction"]  # noqa: E731
    current = np.array([wr["current"] for wr in wires], dtype=complex)
    x, (hs, qs) = xs[0].copy(), (data[0][0].copy(), data[0][1].copy())
    if vdriven:
        comp = [solution(xk, hk, qk, scene) for xk, (hk, qk) in zip(xs, data)]
        Zc = np.zeros((len(vdriven), len(vdriven)), dtype=complex)
        bc = np.zeros(len(vdriven), dtype=complex)
        for i, v in enumerate(vdriven):
            F0 = loop_flux(A_ext, wires[v]["points"], mu0) + reaction(comp[0], v)
            F0 += sum(L[v, u] * wires[u]["current"] for u in range(len(wires)) if not wires[u]["voltage_driven"])
            bc[i] = wires[v]["voltage"] - 1j * w * F0
            for j, u in enumerate(vdriven):
                Zc[i, j] = 1j * w * (L[v, u] + reaction(comp[j + 1], v)) + (wires[v]["resistance"] if i == j else 0)
        I = np.linalg.solve(Zc, bc)
        for j, u in enumerate(vdriven):
            current[u] = I[j]
            x += I[j] * xs[j + 1]
            hs += I[j] * data[j + 1][0]
            qs += I[j] * data[j + 1][1]
    solved = scene.with_wire_currents(list(current))  # the scene with the solved currents
    sol = solution(x, hs, qs, solved)
    results = []
    for v, wr in enumerate(wires):  # terminal quantities of all wires
        flux = loop_flux(A_ext, wr["points"], mu0) + reaction(sol, v) + L[v] @ current
        results.append(dict(name=wr["name"], current=current[v], flux=flux,
                            voltage=wr["resistance"] * current[v] + 1j * w * flux))
    return solution(x, hs, qs, solved, results)


def loop_flux(A, points, mu0, order=4):
    """mu0 times the circulation of A (curl A = H, no mu0) around the closed polygon `points`: the flux
    through it (Gauss-Legendre per segment)."""
    pts = np.asarray(points, dtype=float)
    a, b = pts, np.roll(pts, -1, axis=0)
    x, wq = np.polynomial.legendre.leggauss(order)
    t, wq = 0.5 * (x + 1), 0.5 * wq
    q = (a[:, None, :] + t[None, :, None] * (b - a)[:, None, :]).reshape(-1, 3)
    dl = (wq[None, :, None] * (b - a)[:, None, :]).reshape(-1, 3)
    return mu0 * np.sum(A(np.ascontiguousarray(q)) * dl)


def scene_from_args(args):
    """An EddyScene from the command line options."""
    conductors = []
    for spec in args.conductor:
        d = {}
        for item in spec.split(","):
            key, value = item.split("=")
            d[key] = {"domain": int, "name": str, "impedance_bc": lambda v: v in ("1", "true")}.get(key, float)(value)
        conductors.append(d)
    coils = [list(map(float, c.split(","))) for c in args.coil]
    H = tuple(map(float, args.uniform_H.split(","))) if args.uniform_H else (0.0, 0.0, 0.0)
    return bem.EddyScene(args.frequency, conductors, uniform_H=H, coils=coils, mu0=args.mu0)


def main(argv=None):
    p = argparse.ArgumentParser(prog="python -m mesh_bem.drivers.eddy3d_hpsi",
                                description=__doc__.split("\n\n")[0])
    p.add_argument("--mesh", required=True, help="surface mesh (any mesh_io format)")
    p.add_argument("--frequency", type=float, required=True)
    p.add_argument("--conductor", action="append", default=[], required=True,
                   help="domain=1,sigma=5.8e7[,mu_r=1][,impedance_bc=true][,name=...] (repeatable)")
    p.add_argument("--coil", action="append", default=[], help="cx,cy,cz,ax,ay,az,radius,current (repeatable)")
    p.add_argument("--uniform-H", help="Hx,Hy,Hz [A/m]")
    p.add_argument("--mu0", type=float, default=4e-7 * np.pi)
    p.add_argument("--compression", choices=["dense", "hmatrix"], default=None)
    p.add_argument("--eps", type=float, default=1e-6, help="H-matrix accuracy")
    p.add_argument("--solver", choices=["auto", "lu", "gmres"], default="auto")
    p.add_argument("--out", help="write the solution (surface + fields + state) to this VTU")
    p.add_argument("-v", "--verbose", action="store_true")
    args = p.parse_args(argv)
    scene = scene_from_args(args)
    compression = None if args.compression is None else (
        bem.Dense() if args.compression == "dense" else bem.HMatrix(eps=args.eps))
    sol = run(mesh_io.read(args.mesh), scene, compression=compression, solver=args.solver, verbose=args.verbose)
    for c in sol["conductors"]:
        print(f"conductor {c['domain']}: losses {c['loss_W']:.6g} W")
    if sol["genus"]:
        print("handle currents:", np.round(sol["handle_currents"], 6))
    if args.out:
        sol.save(args.out)
        print("written", args.out)


if __name__ == "__main__":
    main()
