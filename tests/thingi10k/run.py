"""Thingi10K test harness: mesh_io and mesh_proc against the dataset's metadata.

    PYTHONPATH=build/nob/release/python python tests/thingi10k/run.py --root <thingi10k dir> [--tier small]

<thingi10k dir> holds Thingi10K/raw_meshes and Thingi10K/metadata (or set THINGI10K_ROOT).
Each mesh runs in its own process with a timeout, so a crash or hang fails only that mesh.
Results go to build/thingi10k/<tier>.jsonl; the exit code is 1 if a check failed unexpectedly.
See README.md for the tiers, the checks and known_failures.json.
"""
import argparse
import concurrent.futures as cf
import csv
import json
import os
import random
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
CHECKS = ("read", "topology", "cohomology", "classification")

# name -> (number of meshes, max faces); None: no limit
TIERS = {
    "smoke": (50, 20_000),
    "small": (300, 50_000),
    "medium": (2_000, 500_000),
    "full": (None, None),
}


def load_metadata(root):
    meta_dir = root / "Thingi10K" / "metadata"
    geo = {r["file_id"]: r for r in csv.DictReader(open(meta_dir / "geometry_data.csv"))}
    for r in csv.DictReader(open(meta_dir / "input_summary.csv")):
        if r["ID"] in geo:
            geo[r["ID"]]["pwn"] = r["PWN"]
    return geo


def select(ids, geo, n, max_faces, seed):
    ids = sorted(ids, key=int)
    if max_faces is not None:
        ids = [i for i in ids if int(geo[i]["num_faces"]) <= max_faces]
    if n is not None and n < len(ids):
        ids = sorted(random.Random(seed).sample(ids, n), key=int)
    return ids


# failures of the process itself: never expected unless known_failures.json lists them
CRASH = ("timeout after", "killed by signal", "exit code")


def classify(check, i, res, meta, known):
    """Turns a failure we expect into "xfail", a fixed known failure into "xpass".

    A known failure is expected only with the recorded error (a prefix of the reason);
    a mesh that cannot support the check may fail in any way except crashing."""
    status, reason = res["status"], res["reason"]
    expected = known.get(check, {}).get(i)
    if expected is not None:
        if status == "pass":
            res["status"] = "xpass"  # fixed: remove it from known_failures.json
        elif status == "fail" and reason.startswith(expected):
            res["status"], res["expected"] = "xfail", "known"
        elif status == "fail":
            res["expected_error"] = expected  # fails differently: unexpected
        return
    if status != "fail" or reason.startswith(CRASH):
        return
    # pinched vertices break the genus count from the Euler characteristic
    if check in ("cohomology", "classification") and meta["vertex_manifold"] != "1":
        res["status"], res["expected"] = "xfail", "not vertex-manifold"
    # linking numbers need an embedded surface
    elif check == "classification" and int(meta["num_self_intersections"]) > 0:
        res["status"], res["expected"] = "xfail", "self-intersecting"


def run_one(i, path, meta, checks, coh_max_faces, coh_max_genus, cls_max_genus, timeout):
    cmd = [sys.executable, str(HERE / "checks.py"), str(path), json.dumps(meta), ",".join(checks),
           str(coh_max_faces), str(coh_max_genus), str(cls_max_genus)]
    t0 = time.perf_counter()
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        wall = time.perf_counter() - t0
        if p.returncode == 0:
            out = json.loads(p.stdout.strip().splitlines()[-1])
        else:
            tail = (p.stderr.strip().splitlines() or [""])[-1][:300]
            why = f"exit code {p.returncode}: {tail}" if p.returncode > 0 else f"killed by signal {-p.returncode}"
            out = {"checks": {c: {"status": "fail", "reason": why} for c in checks}, "times": {}}
    except subprocess.TimeoutExpired:
        wall = timeout
        out = {"checks": {c: {"status": "fail", "reason": f"timeout after {timeout}s"} for c in checks}, "times": {}}
    out.update(id=i, file=path.name, faces=int(meta["num_faces"]), wall=wall)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=os.environ.get("THINGI10K_ROOT"), help="dataset directory")
    ap.add_argument("--tier", choices=[*TIERS, "known"], default="small",
                    help="sample size and face limit; 'known': only the meshes in known_failures.json")
    ap.add_argument("-n", type=int, help="number of meshes (overrides the tier)")
    ap.add_argument("--max-faces", type=int, help="skip larger meshes (overrides the tier)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--ids", nargs="+", help="run exactly these file ids")
    ap.add_argument("--checks", default=",".join(CHECKS), help=f"comma separated subset of {','.join(CHECKS)}")
    ap.add_argument("--cohomology-max-faces", type=int, default=100_000)
    ap.add_argument("--cohomology-max-genus", type=int, default=300, help="(2g, edges) dense dual cochains")
    ap.add_argument("--classification-max-genus", type=int, default=100, help="O(g^2) linking numbers")
    ap.add_argument("-j", "--jobs", type=int, default=min(8, os.cpu_count() or 1))
    ap.add_argument("--timeout", type=float, default=120, help="seconds per mesh")
    ap.add_argument("--out", type=Path, help="JSONL results (default build/thingi10k/<tier>.jsonl)")
    ap.add_argument("--update-known", action="store_true",
                    help="record this run's unexpected failures in known_failures.json and drop the fixed ones")
    ap.add_argument("-v", "--verbose", action="store_true", help="print every mesh")
    a = ap.parse_args()
    if a.root is None:
        ap.error("pass --root or set THINGI10K_ROOT")
    checks = a.checks.split(",")
    if unknown := set(checks) - set(CHECKS):
        ap.error(f"unknown checks {sorted(unknown)}")

    geo = load_metadata(a.root)
    known = json.load(open(HERE / "known_failures.json"))
    raw = a.root / "Thingi10K" / "raw_meshes"
    files = {f.split(".")[0]: raw / f for f in os.listdir(raw)}
    have = [i for i in geo if i in files]
    if a.ids:
        ids = [i for i in a.ids if i in files and i in geo]
        if missing := sorted(set(a.ids) - set(ids)):
            print(f"no file or metadata for {missing}")
    elif a.tier == "known":
        ids = sorted({i for c in known.values() for i in c if i in files}, key=int)
    else:
        n, max_faces = TIERS[a.tier]
        ids = select(have, geo, a.n if a.n is not None else n,
                     a.max_faces if a.max_faces is not None else max_faces, a.seed)

    tier = "ids" if a.ids else a.tier
    out_path = a.out or REPO / "build" / "thingi10k" / f"{tier}.jsonl"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    print(f"{len(ids)} meshes, checks {','.join(checks)}, {a.jobs} jobs -> {out_path}")

    t0 = time.perf_counter()
    counts = {c: Counter() for c in checks}
    problems = []  # (status, check, id, reason)
    results = []
    with cf.ThreadPoolExecutor(a.jobs) as pool, open(out_path, "w") as log:
        futures = [pool.submit(run_one, i, files[i], geo[i], checks, a.cohomology_max_faces,
                               a.cohomology_max_genus, a.classification_max_genus, a.timeout) for i in ids]
        for done, fut in enumerate(cf.as_completed(futures), 1):
            r = fut.result()
            for c, res in r["checks"].items():
                classify(c, r["id"], res, geo[r["id"]], known)
                counts[c][res["status"]] += 1
                if res["status"] in ("fail", "xpass"):
                    reason = res["reason"]
                    if "expected_error" in res:
                        reason += f"  (known failure, expected: {res['expected_error']})"
                    problems.append((res["status"], c, r["id"], reason))
            results.append(r)
            log.write(json.dumps(r) + "\n")
            if a.verbose:
                s = " ".join(f"{c}={res['status']}" for c, res in r["checks"].items())
                print(f"[{done}/{len(ids)}] {r['id']:>8} {r['faces']:>8} faces {r['wall']:6.2f}s {s}")
            elif done % 50 == 0:
                print(f"[{done}/{len(ids)}]", flush=True)

    print(f"\n{"check":<15}" + "".join(f"{s:>7}" for s in ("pass", "fail", "xfail", "xpass", "skip")))
    for c in checks:
        print(f"{c:<15}" + "".join(f"{counts[c][s]:>7}" for s in ("pass", "fail", "xfail", "xpass", "skip")))
    if problems:
        print("\nunexpected:")
        for status, c, i, reason in sorted(problems, key=lambda p: (p[1], int(p[2]))):
            print(f"  {status:<5} {c:<10} {i:>8}  {reason}")
    slow = sorted(results, key=lambda r: -r["wall"])[:5]
    print(f"\n{time.perf_counter() - t0:.1f}s total; slowest: "
          + ", ".join(f"{r['id']} ({r['faces']} faces) {r['wall']:.1f}s" for r in slow))
    if a.update_known:
        for status, c, i, reason in problems:
            if status == "fail":
                known.setdefault(c, {})[i] = reason.split("  (known failure")[0]
            else:
                known[c].pop(i)
        known = {c: dict(sorted(v.items(), key=lambda kv: int(kv[0]))) for c, v in sorted(known.items()) if v}
        with open(HERE / "known_failures.json", "w") as f:
            json.dump(known, f, indent=2)
            f.write("\n")
        print(f"updated {HERE / 'known_failures.json'}")
        sys.exit(0)
    sys.exit(1 if any(p[0] == "fail" for p in problems) else 0)


if __name__ == "__main__":
    main()
