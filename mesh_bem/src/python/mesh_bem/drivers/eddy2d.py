"""2D eddy current driver: the physics of the scene as a transmission problem for A_z, solved with the
single-trace driver (mesh_bem.drivers.transmission_stf).

Frequency domain, exp(+i w t), currents along z, A = A_z(x, y):

    conductor k:  -1/mu_k Laplace A + i w sigma_k A = sigma_k V_k   (V_k the voltage per metre)
    air:          Laplace A = 0 (plus the sources: uniform field, line currents)
    interfaces:   A and 1/mu dA/dn continuous

With u = A - V_k / (i w) in conductor k this is the homogeneous Helmholtz equation, k^2 = -i w mu_k sigma_k:
a transmission problem with

    conductor k:  alpha = 1 / (mu0 mu_r), k = wavenumber_from_k2(-i w mu0 mu_r sigma), a floating
                  constant V_k / (i w): fixed by the current I_k = -oint 1/mu dA/dn (the flux constraint)
                  or prescribed by the voltage
    air domain:   alpha = 1 / (mu0 mu_r,air), k = 0 (Laplace)
    sources:      scene.excitations(): A_inc of the uniform field and of the line currents

Then the conductor quantities (current, voltage, impedance, losses per metre) and the output fields
(Eddy2DSolution.from_traces). Manual: chapter "Eddy currents in 2D". C++: mesh_bem.cpp_drivers.eddy2d
(drivers/eddy2d.cpp).

    python -m mesh_bem.drivers.eddy2d --mesh wire.vtu --frequency 1000 \\
        --conductor domain=1,sigma=5.8e7,current=1 --out wire_result.vtu
"""
import argparse

import numpy as np

import mesh_io
import mesh_bem as bem
from mesh_bem.drivers import transmission_stf


def domains_of(mesh, scene):
    """The transmission domains of the scene: one dict per domain of the mesh."""
    bm = bem.Mesh(mesh) if not isinstance(mesh, bem.Mesh) else mesh
    w, mu0 = scene.omega, scene.mu0
    conductors = {c["domain"]: c for c in scene.conductors}
    ids = sorted(set(map(int, np.asarray(bm.dom_minus))) | set(map(int, np.asarray(bm.dom_plus))))
    for d in conductors:
        if d not in ids:
            raise ValueError(f"eddy2d: conductor domain {d} is not in the mesh")
    domains, air = [], 0
    for d in ids:
        c = conductors.get(d)
        if c is None:  # air: Laplace, optional mu_r per air domain (in order)
            mu_r = scene.air_mu_r[air] if air < len(scene.air_mu_r) else 1.0
            air += 1
            domains.append(dict(id=d, alpha=1.0 / (mu0 * mu_r), k=0.0))
            continue
        mu = mu0 * c["mu_r"]
        dom = dict(id=d, alpha=1.0 / mu, k=bem.wavenumber_from_k2(-1j * w * mu * c["sigma"]), floating_constant=True)
        if c["voltage_driven"]:
            dom["constant"] = c["value"] / (1j * w)  # u = A - V / (i w)
        else:
            dom["flux"] = c["value"]                 # the current: -oint 1/mu dA/dn
        domains.append(dom)
    return domains


def run(mesh, scene, compression=None, solver="auto", tol=1e-8, verbose=False):
    """Solve the 2D scene on `mesh` (line cells in the z = 0 plane with dom_minus / dom_plus);
    returns a mesh_bem.Eddy2DSolution. compression / solver: as transmission_stf.run."""
    # 1. the physics as a transmission problem: domains (alpha, k, constants) and sources
    domains = domains_of(mesh, scene)
    excitations = scene.excitations()
    # 2. the single-trace formulation
    traces = transmission_stf.run(mesh, domains, excitations, compression=compression, solver=solver, tol=tol,
                                  verbose=verbose)
    # 3. currents, voltages, losses and the output fields
    return bem.Eddy2DSolution.from_traces(scene, traces)


def scene_from_args(args):
    conductors = []
    for spec in args.conductor:
        d = {}
        for item in spec.split(","):
            key, value = item.split("=")
            d[key] = int(value) if key == "domain" else value if key == "name" else complex(value)
        for key in ("sigma", "mu_r"):
            if key in d:
                d[key] = d[key].real
        conductors.append(d)
    B = tuple(map(float, args.uniform_B.split(","))) if args.uniform_B else (0.0, 0.0)
    lines = [list(map(float, s.split(","))) for s in args.line_current]
    return bem.Eddy2DScene(args.frequency, conductors, uniform_B=B, line_currents=lines, mu0=args.mu0)


def main(argv=None):
    p = argparse.ArgumentParser(prog="python -m mesh_bem.drivers.eddy2d", description=__doc__.split("\n\n")[0])
    p.add_argument("--mesh", required=True, help="2D boundary mesh (any mesh_io format)")
    p.add_argument("--frequency", type=float, required=True)
    p.add_argument("--conductor", action="append", default=[], required=True,
                   help="domain=1,sigma=5.8e7[,mu_r=1][,current=1 | voltage=0.01][,name=...] (repeatable)")
    p.add_argument("--uniform-B", help="Bx,By [T]")
    p.add_argument("--line-current", action="append", default=[], help="x,y,I[,domain] (repeatable)")
    p.add_argument("--mu0", type=float, default=4e-7 * np.pi)
    p.add_argument("--compression", choices=["dense", "hmatrix"], default=None)
    p.add_argument("--eps", type=float, default=1e-6, help="H-matrix accuracy")
    p.add_argument("--solver", choices=["auto", "lu", "gmres"], default="auto")
    p.add_argument("--out", help="write the boundary fields to this file")
    p.add_argument("-v", "--verbose", action="store_true")
    args = p.parse_args(argv)
    compression = None if args.compression is None else (
        bem.Dense() if args.compression == "dense" else bem.HMatrix(eps=args.eps))
    sol = run(mesh_io.read(args.mesh), scene_from_args(args), compression=compression, solver=args.solver,
              verbose=args.verbose)
    for c in sol["conductors"]:
        print(f"conductor {c['domain']}: I {c['current']:.6g} A, Z {c['impedance_per_m']:.6g} Ohm/m, "
              f"losses {c['loss_W_per_m']:.6g} W/m")
    if args.out:
        mesh_io.write(args.out, sol.to_mesh())
        print("written", args.out)


if __name__ == "__main__":
    main()
