"""Single-trace driver for scalar transmission problems (2D and 3D), written out from the building blocks.

von Petersdorff (1989); Claeys, Hiptmair, Jerez-Hanckes (2013). In every domain D_k

    -div(alpha_k grad u) - alpha_k k_k^2 u = 0,   u and alpha dn u continuous across interfaces,
    u = u_inc + u_scat in the domain(s) holding the sources.

Unknowns are the traces on the skeleton (all cells): u in P1 and lambda = alpha dn u in P0 (n the mesh
normal of each cell). Each domain contributes its Calderon identity on its own boundary (normals out of
the domain), embedded into the skeleton by E_k = diag(P1_k, P0_k) (bem.domain_traces; P0_k carries the
cell signs S_k):

    system = sum_k E_k [  a_k W_k   K_k^T     ] E_k^T     rhs = sum_k E_k [ -a_k <dn u_inc, v> ]
                       [ -K_k       V_k / a_k ]                          [ -<u_inc, mu>      ]

Testing "Dirichlet rows with Neumann functions" makes the identity terms of the two domains at an
interface cancel. A floating constant c_k adds the column E_k [-a_k W_k 1; K_k 1 + 1/2 M 1] and the
constraint row -sum_cells S_k |cell| lambda = flux (a prescribed constant moves to the right-hand side).
Manual: chapter "Transmission problems". C++: mesh_bem.cpp_drivers.transmission_stf
(drivers/transmission_stf.cpp).

Domains are dicts (id, alpha = 1, k = 0, floating_constant = False, constant = None, flux = 0),
excitations dicts (domain, u, grad) with u(points (n, 3)) -> (n,), grad(points) -> (n, 3).

    python -m mesh_bem.drivers.transmission_stf --mesh sphere.vtu --domain id=1,alpha=1000 \\
        --uniform 0,0,1 --out sphere_traces.vtu
"""
import argparse
import time

import numpy as np

import mesh_io
import mesh_bem as bem


def run(mesh, domains, excitations, compression=None, solver="auto", tol=1e-8, preconditioner="ilu",
        verbose=False):
    """Solve the transmission problem on `mesh` (mesh_io.Mesh or mesh_bem.Mesh); returns a
    mesh_bem.TransmissionSolution. Domains of the mesh that are not listed get alpha = 1, k = 0.

    compression: bem.Dense() or bem.HMatrix(...) (default: dense below 3000 cells);
    solver: "lu", "gmres" or "auto" (LU for dense operators, GMRES for H-matrices)."""
    t0 = time.perf_counter()
    log = print if verbose else (lambda *a, **k: None)
    domains = [dict(alpha=1.0, k=0.0, floating_constant=False, constant=None, flux=0.0) | dict(d) for d in domains]

    # 1. the skeleton spaces: u in P1, lambda in P0 ----------------------------------------------------
    bm = bem.Mesh(mesh) if not isinstance(mesh, bem.Mesh) else mesh
    listed = {d["id"] for d in domains}
    for d in sorted(set(np.asarray(bm.dom_minus)) | set(np.asarray(bm.dom_plus))):
        if int(d) not in listed:
            domains.append(dict(id=int(d), alpha=1.0, k=0.0, floating_constant=False, constant=None, flux=0.0))
    surf = bem.Surface(bm)
    p1, p0 = surf.P1(), surf.P0()
    n1, n0 = p1.ndofs, p0.ndofs
    n = n1 + n0
    if compression is None:
        compression = bem.Dense() if surf.num_cells < 3000 else bem.HMatrix()
    if solver == "auto":
        solver = "lu" if compression.kind == "dense" else "gmres"

    terms, rhs, columns, rows, rhs_c = [], np.zeros(n, dtype=complex), [], [], []
    const_index = {}
    for di, dom in enumerate(domains):
        # 2. the domain's traces and their place in the skeleton ---------------------------------------
        dt = bem.domain_traces(p1, p0, dom["id"])
        if len(dt["cell_ids"]) == 0:
            continue
        q1, q0 = dt["q1"], dt["q0"]
        E = bem.block([[dt["P1"], None], [None, dt["P0"]]])

        # 3. its Calderon operators (kernel of k_k, normals out of the domain) ---------------------------
        a, k = dom["alpha"], dom["k"]
        V = bem.assemble("single_layer", q0, q0, k=k, compression=compression)
        K = bem.assemble("double_layer", q0, q1, k=k, compression=compression)
        W = bem.assemble("hypersingular", q1, q1, k=k, compression=compression)
        B = bem.block([[a * W, K.T], [-1.0 * K, V / a]])
        terms.append(E @ B @ E.T)
        log(f"domain {dom['id']}: {len(dt['cell_ids'])} cells, {time.perf_counter() - t0:.2f}s")

        # 4. the incident fields of the domain: [-a <dn u_inc, v>; -<u_inc, mu>] ------------------------
        for ex in excitations:
            if ex["domain"] == dom["id"]:
                rhs += E @ np.concatenate([-a * bem.normal_load(q1, ex["grad"]), -bem.scalar_load(q0, ex["u"])])

        # 5. a floating constant: column E [-a W 1; K 1 + 1/2 M 1], row -P0 |cells| ---------------------
        if dom["floating_constant"]:
            ones = np.ones(q1.ndofs, dtype=complex)
            col = E @ np.concatenate([-a * (W @ ones), K @ ones + 0.5 * (bem.mass(q0, q1) @ ones)])
            if dom["constant"] is not None:
                rhs -= col * dom["constant"]
                continue
            row = np.concatenate([np.zeros(n1), dt["P0"] @ (-np.asarray(bem.basis_integrals(q0)) + 0j)])
            const_index[di] = len(columns)
            columns.append(col)
            rows.append(row)
            rhs_c.append(dom["flux"])

    # 6. the system, bordered by the constants ---------------------------------------------------------
    system = sum(terms)
    if columns:
        C, R = np.column_stack(columns), np.vstack(rows)
        system = bem.block([[system, C], [R, np.zeros((len(rows), len(rows)))]], near_field=True)
        rhs = np.concatenate([rhs, rhs_c])
    t_assembly = time.perf_counter() - t0

    # 7. solve ---------------------------------------------------------------------------------------
    t1 = time.perf_counter()
    iterations = 0
    if solver == "lu":
        x = bem.lu_factor(system).solve(rhs)
    else:
        x, info = bem.gmres(system, rhs, M=bem.preconditioner(system, preconditioner), tol=tol)
        iterations = info.iterations
        log(info)
    log(f"assembly {t_assembly:.2f}s, solve {time.perf_counter() - t1:.2f}s")

    # 8. the traces and the constants of the domains --------------------------------------------------
    constants = [d["constant"] if d["constant"] is not None
                 else (x[n + const_index[i]] if i in const_index else 0.0) for i, d in enumerate(domains)]
    return bem.TransmissionSolution.from_traces(bm, p1, p0, domains, list(excitations), x[:n1], x[n1:n],
                                                [complex(c) for c in constants], unknowns=len(rhs),
                                                iterations=iterations)


def uniform_excitation(g, domain=0):
    """u_inc = g . x in `domain` (a uniform gradient g, e.g. a uniform field for a scalar potential)."""
    g = np.asarray(g, dtype=float)
    return dict(domain=domain, u=lambda x: np.asarray(x) @ g + 0j,
                grad=lambda x: np.tile(g + 0j, (len(x), 1)))


def main(argv=None):
    p = argparse.ArgumentParser(prog="python -m mesh_bem.drivers.transmission_stf",
                                description=__doc__.split("\n\n")[0])
    p.add_argument("--mesh", required=True, help="boundary mesh with dom_minus / dom_plus (any mesh_io format)")
    p.add_argument("--domain", action="append", default=[], help="id=1,alpha=1,k=0,k_im=0 (repeatable)")
    p.add_argument("--uniform", required=True, help="gx,gy,gz: u_inc = g . x")
    p.add_argument("--source-domain", type=int, default=0)
    p.add_argument("--compression", choices=["dense", "hmatrix"], default=None)
    p.add_argument("--eps", type=float, default=1e-6, help="H-matrix accuracy")
    p.add_argument("--solver", choices=["auto", "lu", "gmres"], default="auto")
    p.add_argument("--out", help="write the traces to this file")
    p.add_argument("-v", "--verbose", action="store_true")
    args = p.parse_args(argv)
    domains = []
    for spec in args.domain:
        kv = dict(item.split("=") for item in spec.split(","))
        domains.append(dict(id=int(kv["id"]), alpha=float(kv.get("alpha", 1)),
                            k=complex(float(kv.get("k", 0)), float(kv.get("k_im", 0)))))
    compression = None if args.compression is None else (
        bem.Dense() if args.compression == "dense" else bem.HMatrix(eps=args.eps))
    ex = uniform_excitation(list(map(float, args.uniform.split(","))), args.source_domain)
    sol = run(mesh_io.read(args.mesh), domains, [ex], compression=compression, solver=args.solver,
              verbose=args.verbose)
    print(f"{sol.unknowns} unknowns, constants {np.round(sol.constants, 6)}")
    if args.out:
        mesh_io.write(args.out, sol.to_mesh())
        print("written", args.out)


if __name__ == "__main__":
    main()
