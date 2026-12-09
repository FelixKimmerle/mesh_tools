"""Scaling study driver: runs scaling_study for every case in its own process (clean peak
memory, thread count via OMP_NUM_THREADS), appends to a CSV and draws the plots.

    python3 mesh_bem/src/scaling_study/run_study.py run    [--phase sizes|threads|large|hmatrix]
    python3 mesh_bem/src/scaling_study/run_study.py plot

Results: mesh_bem/doc/benchmarks/scaling.csv and mesh_bem/doc/benchmarks/*.png
"""
import csv
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
EXE = os.path.join(ROOT, "build", "nob", "release", "mesh_bem_scaling_study")
OUT = os.path.join(ROOT, "mesh_bem", "doc", "benchmarks")
# MESH_BEM_STUDY_TAG=3950x -> scaling_3950x.csv and scaling_3950x_*.png (separate machine, separate data)
TAG = os.environ.get("MESH_BEM_STUDY_TAG", "")
PREFIX = "scaling_" + TAG + "_" if TAG else "scaling_"
CSV = os.path.join(OUT, PREFIX.rstrip("_") + ".csv")
REF_THREADS = int(os.environ.get("MESH_BEM_STUDY_THREADS", "4"))  # thread count of the size sweep
FIELDS = ["model", "solver", "level", "threads", "cells", "unknowns", "assembly_s", "solve_s", "total_s",
          "peak_rss_mb", "error_dipole", "error_losses", "gmres_iterations"]


def run(model, solver, level, threads, timeout=7200):
    env = dict(os.environ, OMP_NUM_THREADS=str(threads))
    p = subprocess.run([EXE, model, solver, str(level)], env=env, capture_output=True, text=True, timeout=timeout)
    if p.returncode != 0:
        print("FAILED", model, solver, level, threads, p.stderr[-500:], flush=True)
        return None
    line = p.stdout.strip().splitlines()[-1]
    os.makedirs(OUT, exist_ok=True)
    new = not os.path.exists(CSV)
    with open(CSV, "a") as f:
        if new:
            f.write(",".join(FIELDS) + "\n")
        f.write(line + "\n")
    print(line, flush=True)
    return line


def phase_sizes():
    for level in [1, 2, 3, 4]:
        for model in ["full", "sibc"]:
            for solver in ["dense", "hmatrix"]:
                run(model, solver, level, 4)


def phase_threads():
    for threads in [1, 2, 3]:  # 4 threads come from phase_sizes
        for model in ["full", "sibc"]:
            for solver in ["dense", "hmatrix"]:
                run(model, solver, 3, threads)
        for model in ["full", "sibc"]:
            run(model, "hmatrix", 4, threads)


def phase_large():
    run("sibc", "hmatrix", 5, 4)
    run("full", "hmatrix", 5, 4)


def phase_hmatrix():
    # re-run of the H-matrix cases only (the dense path is unaffected by H-matrix changes)
    for level in [1, 2, 3, 4]:
        for model in ["full", "sibc"]:
            run(model, "hmatrix", level, 4)
    for threads in [1, 2, 3]:
        for model in ["full", "sibc"]:
            for level in [3, 4]:
                run(model, "hmatrix", level, threads)


def phase_desktop():
    # many-core machine: size sweep at REF_THREADS, thread sweep 1..32 at levels 3 and 4
    for level in [1, 2, 3, 4]:
        for model in ["full", "sibc"]:
            for solver in ["dense", "hmatrix"]:
                run(model, solver, level, REF_THREADS)
    for model in ["sibc", "full"]:
        run(model, "hmatrix", 5, REF_THREADS)
    for threads in [1, 2, 4, 8, 32]:
        for model in ["full", "sibc"]:
            for solver in ["dense", "hmatrix"]:
                run(model, solver, 3, threads)
            run(model, "hmatrix", 4, threads)


def load():
    with open(CSV) as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        for k in FIELDS[2:]:
            r[k] = float(r[k])
    return rows


def plot():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = load()
    configs = [("full", "dense"), ("full", "hmatrix"), ("sibc", "dense"), ("sibc", "hmatrix")]
    style = {("full", "dense"): ("#1f5fa8", "o", "-"), ("full", "hmatrix"): ("#1f5fa8", "s", "--"),
             ("sibc", "dense"): ("#c0582a", "o", "-"), ("sibc", "hmatrix"): ("#c0582a", "s", "--")}
    label = {("full", "dense"): "full BEM, dense LU", ("full", "hmatrix"): "full BEM, H-matrix + GMRES",
             ("sibc", "dense"): "impedance BC, dense", ("sibc", "hmatrix"): "impedance BC, H-matrix + GMRES"}

    def series(cfg, threads=REF_THREADS):
        pts = {}
        for r in rows:
            if (r["model"], r["solver"]) == cfg and r["threads"] == threads:
                pts[r["level"]] = r  # last run wins
        return [pts[k] for k in sorted(pts)]

    def finish(ax, xlabel, ylabel, title):
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.set_title(title, fontsize=11)
        ax.grid(True, which="both", alpha=0.3)
        ax.legend(fontsize=8)

    # 1. time and memory over unknowns
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    for cfg in configs:
        s = series(cfg)
        if not s:
            continue
        c, m, ls = style[cfg]
        n = [r["unknowns"] for r in s]
        axes[0].loglog(n, [r["total_s"] for r in s], ls, marker=m, color=c, label=label[cfg])
        axes[1].loglog(n, [r["peak_rss_mb"] for r in s], ls, marker=m, color=c, label=label[cfg])
    n_ref = [600, 40000]
    axes[0].loglog(n_ref, [0.3 * (x / 600) ** 1.5 for x in n_ref], ":", color="gray", label="$N^{1.5}$")
    axes[0].loglog(n_ref, [0.3 * (x / 600) ** 2 for x in n_ref], "-.", color="gray", label="$N^{2}$")
    finish(axes[0], "unknowns N", f"wall time [s] ({REF_THREADS} threads)", "time to solution")
    axes[1].loglog(n_ref, [30 * (x / 600) ** 2 for x in n_ref], "-.", color="gray", label="$N^{2}$")
    axes[1].loglog(n_ref, [30 * (x / 600) for x in n_ref], ":", color="gray", label="$N$")
    finish(axes[1], "unknowns N", "peak memory [MB]", "memory (peak RSS)")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, PREFIX + "time_memory.png"), dpi=130)

    # 2. accuracy
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    for cfg in configs:
        s = series(cfg)
        if not s:
            continue
        c, m, ls = style[cfg]
        h = [1.0 / (r["cells"] ** 0.5) for r in s]  # mesh size ~ 1/sqrt(cells)
        axes[0].loglog(h, [r["error_dipole"] for r in s], ls, marker=m, color=c, label=label[cfg])
        axes[1].loglog(h, [r["error_losses"] for r in s], ls, marker=m, color=c, label=label[cfg])
    for ax in axes:
        h_ref = [0.12, 0.007]
        ax.loglog(h_ref, [0.5 * (x / 0.12) ** 2 for x in h_ref], ":", color="gray", label="$h^2$")
        ax.invert_xaxis()
    finish(axes[0], "mesh size h ~ cells$^{-1/2}$", "relative error", "dipole moment vs analytic (a/δ = 10)")
    finish(axes[1], "mesh size h ~ cells$^{-1/2}$", "relative error", "losses vs analytic (a/δ = 10)")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, PREFIX + "accuracy.png"), dpi=130)

    # 3. thread scaling
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    for level, ax in [(3, axes[0]), (4, axes[1])]:
        for cfg in configs:
            pts = {}
            for r in rows:
                if (r["model"], r["solver"]) == cfg and r["level"] == level:
                    pts[int(r["threads"])] = r
            if 1 not in pts or len(pts) < 2:
                continue
            t = sorted(pts)
            c, m, ls = style[cfg]
            ax.plot(t, [pts[1]["total_s"] / pts[k]["total_s"] for k in t], ls, marker=m, color=c, label=label[cfg])
        tmax = max([int(r["threads"]) for r in rows] + [4])
        ax.plot([1, tmax], [1, tmax], ":", color="gray", label="ideal")
        n = [r["unknowns"] for r in rows if r["level"] == level]
        finish(ax, "threads", "speed-up", f"strong scaling, level {level} ({int(n[0]) if n else '?'} unknowns, full)")
        ticks = sorted({int(r["threads"]) for r in rows})
        if tmax > 4:
            ax.set_xscale("log", base=2)
            ax.set_yscale("log", base=2)
        ax.set_xticks(ticks)
        ax.set_xticklabels([str(t) for t in ticks])
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, PREFIX + "threads.png"), dpi=130)
    print("plots written to", OUT)


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "plot"
    if what == "run":
        phase = sys.argv[3] if len(sys.argv) > 3 else "all"
        if phase in ("sizes", "all"):
            phase_sizes()
        if phase in ("threads", "all"):
            phase_threads()
        if phase in ("large", "all"):
            phase_large()
        if phase == "desktop":
            phase_desktop()
        if phase == "hmatrix":
            phase_hmatrix()
            phase_large()
    plot()
