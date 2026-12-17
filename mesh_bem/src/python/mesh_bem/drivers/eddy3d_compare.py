"""Cross-check of the two eddy current formulations: H-psi and E-phi on the same scene.

The formulations share no unknowns and almost no operators: H-psi works with a scalar potential in
the air and needs the inside / outside classification of the cohomology loops, E-phi works with the
vector potential (E) on both sides and takes all loops as unknowns. If both converge to the same
fields, that is good evidence (not a proof) that both are right. Compared are only quantities both
define uniquely (gauge invariant; E in the air is not, in the eddy current model):

    surface    n x E and the tangential H on the conductor surfaces (L2 norms on the surface);
               B . n = -i/w div_Gamma(n x E) per cell, a weak check: the L2 norm of a cell-wise
               divergence is not controlled by either formulation's energy norm, so it converges
               slowly and is left out of the convergence rates
    losses     time-averaged Ohmic losses per conductor (Poynting flux through the surface)
    air        B at points around the conductors
    inside     E and J at points just below the conductor surfaces
    coils      flux / EMF of receiver loops
    handles    the net current through each hole of a conductor: the circulation of H around the
               tube (Ampere), measured the same way in both solutions (needs classify_loops)

and, with refine > 0, how the differences shrink under uniform refinement: both formulations are
O(h^2), so their difference should shrink at least like that.

    python -m mesh_bem.drivers.eddy3d_compare --mesh ring.vtu --frequency 50 \\
        --conductor domain=1,sigma=5.8e7 --uniform-H 0,0,1 --refine 2
"""
import argparse

import numpy as np

import mesh_io
import mesh_proc
import mesh_bem as bem
from mesh_bem.drivers import eddy3d_ephi, eddy3d_hpsi
from mesh_bem.drivers.eddy3d_hpsi import scene_from_args


def _rel(a, b):
    a, b = np.asarray(a), np.asarray(b)
    nb = np.linalg.norm(b)
    return float(np.linalg.norm(a - b) / nb) if nb > 0 else float(np.linalg.norm(a - b))


def _surface_l2(sol_a, sol_b, key):
    """Relative L2 difference of a surface trace (RWG / Whitney coefficients, per conductor)."""
    ca, cb = sol_a.coefficients[key], sol_b.coefficients[key]
    rwg = sol_a.spaces["rwg"]
    num = den = 0.0
    off = 0
    for r in rwg:
        n = r.ndofs
        M = bem.mass(r, r)
        d, x = ca[off:off + n] - cb[off:off + n], cb[off:off + n]
        num += abs(np.vdot(d, M @ d))
        den += abs(np.vdot(x, M @ x))
        off += n
    return float(np.sqrt(num / den))


def probe_points(mesh, n=24):
    """Air points on a sphere around the conductors (1.5 x their radius), and points just below the
    surfaces (a quarter of the local cell size inside, at every k-th cell centre)."""
    lo, hi = (np.asarray(x) for x in mesh_proc.bounds(mesh))
    c, R = 0.5 * (lo + hi), 0.5 * np.linalg.norm(hi - lo)
    i = np.arange(n) + 0.5
    phi, z = np.pi * (1 + 5 ** 0.5) * i, 1 - 2 * i / n
    air = c + 1.5 * R * np.c_[np.sqrt(1 - z**2) * np.cos(phi), np.sqrt(1 - z**2) * np.sin(phi), z]
    centres = np.concatenate([np.asarray(x) for x in mesh_proc.cell_centers(mesh)])
    pts = np.asarray(mesh.points, dtype=float)
    normals, sizes = [], []
    for blk in mesh.cells:
        q = pts[np.asarray(blk.data)]
        nrm = np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0])
        normals.append(nrm / np.linalg.norm(nrm, axis=1)[:, None])
        sizes.append(np.linalg.norm(q[:, 1] - q[:, 0], axis=1))
    normals, sizes = np.concatenate(normals), np.concatenate(sizes)
    step = max(1, len(centres) // n)
    inside = (centres - 0.25 * sizes[:, None] * normals)[::step]
    return air, inside


def handle_currents(sol, mesh):
    """Net current through each hole: sum over the inside-bounding loops of the circulation of the
    tangential H (Ampere), from the classified cohomology loops (None if classification fails)."""
    coh = mesh_proc.surface_cohomology(mesh)
    if coh["genus"] == 0:
        return np.zeros(0, dtype=complex)
    try:
        loops = mesh_proc.classify_loops(mesh, coh)
    except RuntimeError:
        return None
    h_edges = np.zeros(bem.Surface(mesh).num_edges, dtype=complex)
    off = 0
    for r in sol.spaces["rwg"]:
        h_edges[np.asarray(r.parent_id)] = sol.coefficients["h"][off:off + r.ndofs]
        off += r.ndofs
    return loops["inside_chains"] @ h_edges


def compare(mesh, scene, compression=None, receivers=(), verbose=False):
    """Solve `scene` on `mesh` with both formulations; returns (metrics, hpsi solution, ephi solution).

    metrics: relative differences (keys below) and the values of both; receivers: closed loops
    ((n, 3) arrays) whose EMF is compared."""
    hp = eddy3d_hpsi.run(mesh, scene, compression=compression)
    ep = eddy3d_ephi.run(mesh, scene, compression=compression)
    surf_mesh = hp.spaces["mesh"]
    air, inside = probe_points(surf_mesh)
    fa_h, fa_e = hp.fields(air), ep.fields(air)
    fi_h, fi_e = hp.fields(inside), ep.fields(inside)
    ok = fi_h["domain"] > 0  # points that really are inside a conductor
    loss_h = np.array([c["loss_W"] for c in hp["conductors"]])
    loss_e = np.array([c["loss_W"] for c in ep["conductors"]])
    m = {
        "unknowns": (hp["unknowns"], ep["unknowns"]),
        "n_x_E (surface L2)": _surface_l2(hp, ep, "e"),
        "H_t (surface L2)": _surface_l2(hp, ep, "h"),
        "B.n (surface)": _rel(ep["cell_data"]["B_normal"], hp["cell_data"]["B_normal"]),
        "losses": _rel(loss_e, loss_h),
        "B (air points)": _rel(fa_e["B"], fa_h["B"]),
        "E (inside points)": _rel(fi_e["E"][ok], fi_h["E"][ok]),
        "J (inside points)": _rel(fi_e["J"][ok], fi_h["J"][ok]),
        "losses_W": (loss_h, loss_e),
    }
    if receivers:
        emf_h = np.array([hp.coil(np.asarray(r))["emf"] for r in receivers])
        emf_e = np.array([ep.coil(np.asarray(r))["emf"] for r in receivers])
        m["receiver EMF"] = _rel(emf_e, emf_h)
        m["emf_V"] = (emf_h, emf_e)
    Ih, Ie = handle_currents(hp, surf_mesh), handle_currents(ep, surf_mesh)
    if Ih is not None and len(Ih):
        m["handle currents"] = _rel(Ie, Ih)
        m["handle_currents_A"] = (Ih, Ie)
        # H-psi's own unknowns are these currents: the measurement must reproduce them
        m["H-psi currents vs its unknowns"] = _rel(Ih, hp["handle_currents"])
    return m, hp, ep


DIFFERENCES = ["n_x_E (surface L2)", "H_t (surface L2)", "losses", "B (air points)",
               "E (inside points)", "J (inside points)", "receiver EMF", "handle currents"]


def convergence(mesh, scene, refine=2, compression=None, receivers=(), verbose=False):
    """compare() on mesh and `refine` uniform refinements; returns the list of metrics and the
    observed rates log2(difference_k / difference_{k+1}) (h halves per refinement)."""
    rows = []
    for k in range(refine + 1):
        m, _, _ = compare(mesh, scene, compression=compression, receivers=receivers, verbose=verbose)
        rows.append(m)
        if verbose:
            print(f"level {k}: " + ", ".join(f"{key} {m[key]:.2e}" for key in DIFFERENCES if key in m))
        if k < refine:
            mesh = mesh_proc.refine_uniform(mesh)
    rates = {key: [float(np.log2(a[key] / b[key])) for a, b in zip(rows, rows[1:])]
             for key in DIFFERENCES if key in rows[0] and all(r[key] > 0 for r in rows)}
    return rows, rates


def main(argv=None):
    p = argparse.ArgumentParser(prog="python -m mesh_bem.drivers.eddy3d_compare", description=__doc__.split("\n\n")[0])
    p.add_argument("--mesh", required=True)
    p.add_argument("--frequency", type=float, required=True)
    p.add_argument("--conductor", action="append", default=[], required=True, help="domain=1,sigma=5.8e7[,mu_r=1]")
    p.add_argument("--coil", action="append", default=[], help="cx,cy,cz,ax,ay,az,radius,current (repeatable)")
    p.add_argument("--uniform-H", help="Hx,Hy,Hz [A/m]")
    p.add_argument("--mu0", type=float, default=4e-7 * np.pi)
    p.add_argument("--refine", type=int, default=0, help="uniform refinements for the convergence of the differences")
    p.add_argument("-v", "--verbose", action="store_true")
    args = p.parse_args(argv)
    scene = scene_from_args(args)
    rows, rates = convergence(mesh_io.read(args.mesh), scene, refine=args.refine)
    keys = [k for k in DIFFERENCES if k in rows[0]]
    print(f"{'relative difference':<24}" + "".join(f"{'level ' + str(i):>12}" for i in range(len(rows))) + "   rate")
    for k in keys:
        r = rates.get(k)
        print(f"{k:<24}" + "".join(f"{row[k]:>12.2e}" for row in rows) + (f"   {np.mean(r):.2f}" if r else ""))
    lh, le = rows[-1]["losses_W"]
    print("losses H-psi [W]:", np.array2string(lh, precision=6), " E-phi [W]:", np.array2string(le, precision=6))


if __name__ == "__main__":
    main()
