"""Per-mesh checks of the Thingi10K harness (run.py starts one process per mesh).

    python checks.py <mesh file> <metadata json> <checks> <cohomology max faces> <cohomology max genus> <classification max genus>

Prints one JSON object: {"checks": {name: {"status", "reason", ...}}, "times": {...}}.
status is "pass", "fail" or "skip"; run.py turns failures it expects into "xfail".
"""
import json
import sys
import time

import numpy as np

import mesh_io
import mesh_proc

SUPPORTED = (".stl", ".obj")


def _result(status, reason="", **extra):
    return {"status": status, "reason": reason, **extra}


def _compare(pairs):
    """pairs: name -> (ours, theirs). Pass if all equal, else list the differences."""
    bad = [f"{k} {a} != {b}" for k, (a, b) in pairs.items() if a != b]
    values = {k: a for k, (a, _) in pairs.items()}
    return _result("fail" if bad else "pass", "; ".join(bad), values=values)


def check_read(m, meta):
    # Thingi10K keeps the polygons of files with one face size (e.g. all quads) and triangulates
    # mixed ones (quads -> 2 triangles), presumably because its OBJ loader needs a fixed arity;
    # mesh_io keeps quads and triangulates larger polygons. Either count is accepted.
    polygons = sum(len(b.data) for b in m.cells)
    triangles = sum(len(b.data) * (b.data.shape[1] - 2) for b in m.cells)
    expected = int(meta["num_faces"])
    return _compare({
        "num_vertices": (len(m.points), int(meta["num_vertices"])),
        "num_faces": (triangles if triangles == expected else polygons, expected),
    })


def vertex_components(m):
    """Components of faces sharing a vertex (Thingi10K's definition; mesh_proc's share an edge)."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    a = np.concatenate([b.data.ravel() for b in m.cells])
    b = np.concatenate([np.roll(b.data, 1, axis=1).ravel() for b in m.cells])
    n = len(m.points)
    _, label = connected_components(coo_matrix((np.ones(len(a)), (a, b)), shape=(n, n)), directed=False)
    return len(np.unique(label[a]))


def check_topology(m, t, meta):
    v, e, f = t.num_nodes, t.num_edges, t.num_cells
    r = _compare({
        "num_connected_components": (vertex_components(m), int(meta["num_connected_components"])),
        "num_boundary_edges": (len(t.boundary_edges), int(meta["num_boundary_edges"])),
        "euler_characteristic": (v - e + f, int(meta["euler_characteristic"])),
        "edge_manifold": (int(len(t.nonmanifold_edges) == 0), int(meta["edge_manifold"])),
    })
    r["values"]["edge_connected_components"] = t.num_components
    return r


def _curl(t):
    """Circulation of edge cochains z (k, edges) around every face: (k, faces)."""
    rows, cols, vals, shape = t.cell_edge_incidence()

    def curl(z):
        out = np.zeros((z.shape[0], shape[0]))
        np.add.at(out.T, rows, (vals[:, None] * z[:, cols].T))
        return out
    return curl


def _report(errors, **extra):
    bad = [f"|{k}| = {v:.3g}" for k, v in errors.items() if not v < 1e-8]
    return _result("fail" if bad else "pass", "; ".join(bad), **extra)


def check_cohomology(m, t, max_faces, max_genus):
    """Generators and dual cochains (combinatorial). Returns (result, cohomology or None)."""
    if len(t.boundary_edges) or len(t.nonmanifold_edges) or not t.consistently_oriented:
        return _result("skip", "not a closed, edge-manifold, oriented surface"), None
    if t.num_cells > max_faces:
        return _result("skip", f"more than {max_faces} faces"), None
    genus = sum(c["genus"] for c in t.components())
    if genus > max_genus:  # the dual cochains are dense (2g, edges)
        return _result("skip", f"genus {genus} > {max_genus}", genus=genus), None
    try:
        c = mesh_proc.surface_cohomology(m)
    except Exception as ex:  # noqa: BLE001 - every library error is a finding
        return _result("fail", f"{type(ex).__name__}: {ex}", genus=genus), None
    g = c["genus"]
    if g != genus:
        return _result("fail", f"genus {g} != {genus} from the Euler characteristics", genus=g), None
    if len(c["generators"]) != 2 * g:
        return _result("fail", f"{len(c['generators'])} generators for genus {g}", genus=g), None
    if g == 0:
        return _result("pass", genus=0), c
    chains = np.zeros((2 * g, t.num_edges))
    for i, gen in enumerate(c["generators"]):
        np.add.at(chains[i], gen["edges"], gen["orient"])
    c["_chains"] = chains
    r = _report({
        "dual(generators) - I": np.abs(c["dual"] @ chains.T - np.eye(2 * g)).max(),
        "curl(dual)": np.abs(_curl(t)(c["dual"])).max(),
    }, genus=g)
    return r, (c if r["status"] == "pass" else None)


def check_classification(m, t, c, max_genus):
    """Inside / outside-bounding loops and current fields (geometric), of a valid cohomology c."""
    g = c["genus"]
    if g == 0:
        return _result("pass", genus=0)
    if g > max_genus:  # the linking matrix costs O(genus^2) loop pairs
        return _result("skip", f"genus {g} > {max_genus}", genus=g)
    try:
        k = mesh_proc.classify_loops(m, {key: v for key, v in c.items() if not key.startswith("_")})
    except Exception as ex:  # noqa: BLE001 - every library error is a finding
        return _result("fail", f"{type(ex).__name__}: {ex}", genus=g)
    Z = k["current_fields"]
    return _report({
        "current_fields(inside) - I": np.abs(Z @ k["inside_chains"].T - np.eye(g)).max(),
        "current_fields(outside)": np.abs(Z @ k["outside_chains"].T).max(),
        "curl(current_fields)": np.abs(_curl(t)(Z)).max(),
    }, genus=g)


def main():
    path, meta, checks = sys.argv[1], json.loads(sys.argv[2]), sys.argv[3].split(",")
    coh_max_faces, coh_max_genus, cls_max_genus = int(sys.argv[4]), int(sys.argv[5]), int(sys.argv[6])
    out = {"checks": {}, "times": {}}
    if not path.lower().endswith(SUPPORTED):
        out["checks"] = {c: _result("skip", "unsupported format") for c in checks}
        print(json.dumps(out))
        return
    def stage(name, fn):
        # an exception fails this stage and every check that needs it, not the whole mesh
        t0 = time.perf_counter()
        try:
            return fn()
        except Exception as ex:  # noqa: BLE001 - every library error is a finding
            for c in checks:
                out["checks"].setdefault(c, _result("fail", f"{name}: {type(ex).__name__}: {ex}"))
            return None
        finally:
            out["times"][name] = time.perf_counter() - t0

    m = stage("read", lambda: mesh_io.read(path))
    if m is not None and "read" in checks:
        out["checks"]["read"] = check_read(m, meta)
    if m is not None and {"topology", "cohomology", "classification"} & set(checks):
        t = stage("surface_topology", lambda: mesh_proc.surface_topology(m))
        if t is not None and "topology" in checks:
            out["checks"]["topology"] = check_topology(m, t, meta)
        if t is not None and {"cohomology", "classification"} & set(checks):
            res = stage("cohomology", lambda: check_cohomology(m, t, coh_max_faces, coh_max_genus))
            res, c = res if res is not None else (None, None)
            if res is not None and "cohomology" in checks:
                out["checks"]["cohomology"] = res
            if "classification" in checks:
                if c is None:
                    why = res["reason"] if res is not None and res["status"] == "skip" else "no valid cohomology"
                    out["checks"].setdefault("classification", _result("skip", why))
                else:
                    out["checks"]["classification"] = stage(
                        "classification", lambda: check_classification(m, t, c, cls_max_genus))
    print(json.dumps(out))


if __name__ == "__main__":
    main()
