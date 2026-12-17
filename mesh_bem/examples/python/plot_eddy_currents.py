"""Eddy currents in 2D and 3D, solved with mesh_bem and rendered with pyvista.

    pip install pyvista
    python3 mesh_bem/examples/python/plot_eddy_currents.py [output_dir]      (default: build/plots)
    xvfb-run -a python3 mesh_bem/examples/python/plot_eddy_currents.py        (machines without display)

1. 2D proximity effect: two parallel round copper wires carrying +1 A and -1 A at 10 kHz.
   Each wire is a conductor domain with a prescribed current; the PDE inside is
   -Laplace A + i w mu sigma A = i w mu sigma V (A = A_z, J = sigma (V - i w A)), outside
   -Laplace A = 0. The current crowds onto the facing sides of the wires (the magnetic field
   of the other wire pushes it there): the resistance at 10 kHz is higher than the skin
   effect of a single wire alone would give. Writes eddy2d_proximity.png: |J| and |B| with
   field lines.
2. 3D: a copper ring (torus) below a coaxial circular coil at 1 kHz, the setting of
   induction heating, eddy current testing or a shorted secondary of a transformer. The
   ring has a hole, so the induced ring current is a cohomology (handle) unknown. Writes
   ring.vtu (self-contained result, also for mesh_viewer / ParaView) and eddy3d_ring.png:
   surface current density with its direction, and |B| with field lines in the plane y = 0,
   evaluated with the fast field evaluation (Eddy3DSolution.fields).
"""
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(ROOT, "mesh_bem", "src", "python"))

import numpy as np  # noqa: E402
import pyvista as pv  # noqa: E402

import mesh_bem  # noqa: E402
from mesh_bem.drivers import eddy2d  # noqa: E402
import mesh_proc  # noqa: E402

pv.OFF_SCREEN = True
out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "build", "plots")
os.makedirs(out, exist_ok=True)

# ------------------------------------------------------------------ 2D: proximity effect
a, d, f, sigma = 2e-3, 5e-3, 10e3, 5.8e7          # wire radius, centre distance, 10 kHz, copper
delta = 1 / np.sqrt(np.pi * f * 4e-7 * np.pi * sigma)
mesh2 = mesh_proc.merge(mesh_proc.generate.circle(a, 160, (-d / 2, 0, 0), 1, 0),
                        mesh_proc.generate.circle(a, 160, (d / 2, 0, 0), 2, 0))
t = time.time()
scene2 = mesh_bem.Eddy2DScene(f, [dict(domain=1, sigma=sigma, current=1.0), dict(domain=2, sigma=sigma, current=-1.0)])
s2 = eddy2d.run(mesh2, scene2)
print(f"2D solve {time.time() - t:.2f}s, skin depth {delta * 1e3:.2f} mm, a/delta = {a / delta:.1f}")
for c in s2["conductors"]:
    print(f"  wire {c['domain']}: impedance {c['impedance_per_m'] * 1e3:.4f} mOhm/m, losses {c['loss_W_per_m'] * 1e3:.3f} mW/m")

nx, ny = 361, 201
xs, ys = np.linspace(-6e-3, 6e-3, nx), np.linspace(-3.3e-3, 3.3e-3, ny)
X, Y = np.meshgrid(xs, ys)
pts = np.c_[X.ravel(), Y.ravel()]
# keep points off the boundary (representation formula is singular on it)
r1, r2 = np.hypot(pts[:, 0] + d / 2, pts[:, 1]), np.hypot(pts[:, 0] - d / 2, pts[:, 1])
ok = (np.abs(r1 - a) > 1e-5) & (np.abs(r2 - a) > 1e-5)
t = time.time()
F = s2.fields(np.ascontiguousarray(pts[ok]))
print(f"2D field evaluation at {ok.sum()} points: {time.time() - t:.2f}s")
J = np.full(len(pts), np.nan); Bm = np.zeros(len(pts)); Bx = np.zeros(len(pts)); By = np.zeros(len(pts))
inside = F["domain"] != 0
Jv = np.abs(F["J"]); Jv[~inside] = np.nan
J[ok] = Jv
Bx[ok], By[ok] = F["Bx"].real, F["By"].real
Bm[ok] = np.hypot(np.abs(F["Bx"]), np.abs(F["By"]))
grid = pv.ImageData(dimensions=(nx, ny, 1), spacing=(xs[1] - xs[0], ys[1] - ys[0], 1), origin=(xs[0], ys[0], 0))
grid["|J| [A/m²]"] = J
grid["|B| [T]"] = Bm
grid["B"] = np.c_[Bx, By, np.zeros_like(Bx)]

p = pv.Plotter(shape=(1, 2), window_size=(1800, 640))
p.subplot(0, 0)
p.add_text(f"2D: |J| in two wires, ±1 A, 10 kHz copper (a/δ = {a / delta:.1f})", font_size=11)
p.add_mesh(grid.threshold(0.0, scalars="|J| [A/m²]"), scalars="|J| [A/m²]", cmap="inferno",
           scalar_bar_args=dict(title="|J| [A/m²]", vertical=False, position_x=0.2, width=0.6))
for c in (-d / 2, d / 2):
    p.add_mesh(pv.Circle(radius=a, resolution=256).translate((c, 0, 0)).extract_feature_edges(), color="white", line_width=2)
p.view_xy(); p.camera.zoom(1.35)
p.subplot(0, 1)
p.add_text("2D: |B| and field lines of Re B", font_size=11)
p.add_mesh(grid, scalars="|B| [T]", cmap="viridis", log_scale=False,
           scalar_bar_args=dict(title="|B| [T]", vertical=False, position_x=0.2, width=0.6))
seeds = pv.PolyData(np.c_[np.linspace(-5.8e-3, 5.8e-3, 40), np.zeros(40), np.zeros(40)])
lines = grid.streamlines_from_source(seeds, vectors="B", max_length=0.05, integration_direction="both",
                                     surface_streamlines=True, initial_step_length=0.2)
p.add_mesh(lines, color="white", line_width=1.2, opacity=0.8)
for c in (-d / 2, d / 2):
    p.add_mesh(pv.Circle(radius=a, resolution=256).translate((c, 0, 0)).extract_feature_edges(), color="red", line_width=2)
p.view_xy(); p.camera.zoom(1.35)
p.screenshot(f"{out}/eddy2d_proximity.png")

# ------------------------------------------------------------------ 3D: copper ring + coil
R, r, f3 = 0.05, 0.01, 1000.0
coil = (0, 0, 0.02, 0, 0, 1, 0.05, 1.0)
t = time.time()
s3 = eddy3d_hpsi.run(mesh_proc.generate.torus(R, r, 48, 16), mesh_bem.EddyScene(f3, [dict(domain=1, sigma=sigma)], coils=[coil]))
print(f"3D solve {time.time() - t:.2f}s, genus {s3['genus']}, ring current {s3['handle_currents']}, losses {s3['conductors']}")
s3.save(f"{out}/ring.vtu")
ring = pv.read(f"{out}/ring.vtu")
Jr = ring.cell_data["J_surface_density_real"]
Ji = ring.cell_data["J_surface_density_imag"]
ring.cell_data["|J_s| [A/m]"] = np.sqrt((Jr ** 2 + Ji ** 2).sum(1))
ring.cell_data["Re J_s"] = Jr

# |B| on the xz half-plane through the axis
nx3, nz3 = 220, 140
xs3, zs3 = np.linspace(-0.09, 0.09, nx3), np.linspace(-0.05, 0.06, nz3)
X3, Z3 = np.meshgrid(xs3, zs3)
P = np.c_[X3.ravel(), np.zeros(X3.size), Z3.ravel()]
rr = np.hypot(np.hypot(P[:, 0], P[:, 1]) - R, P[:, 2])
keep = np.abs(rr - r) > 4e-4
t = time.time()
F3 = s3.fields(np.ascontiguousarray(P[keep]))
print(f"field evaluation at {keep.sum()} points: {time.time() - t:.2f}s")
B = np.zeros((len(P), 3)); B[keep] = np.abs(F3["B"])
Bre = np.zeros((len(P), 3)); Bre[keep] = F3["B"].real
plane = pv.StructuredGrid(X3, np.zeros_like(X3), Z3)
plane["|B| [µT]"] = np.linalg.norm(B, axis=1).reshape(X3.shape).ravel(order="F") * 1e6
plane["Re B"] = np.stack([Bre[:, k].reshape(X3.shape).ravel(order="F") for k in range(3)], axis=1)

p = pv.Plotter(shape=(1, 2), window_size=(1800, 760))
p.subplot(0, 0)
p.add_text(f"3D: copper ring in coil field, {f3:.0f} Hz — surface current |J_s|", font_size=11)
p.add_mesh(ring, scalars="|J_s| [A/m]", cmap="inferno", smooth_shading=True,
           scalar_bar_args=dict(title="|J_s| [A/m]", vertical=False, position_x=0.2, width=0.6))
cent = ring.cell_centers()
cent["Re J_s"] = Jr
p.add_mesh(cent.glyph(orient="Re J_s", scale="Re J_s", factor=4e-7, tolerance=0.02), color="cyan")
p.add_mesh(pv.Circle(radius=coil[6], resolution=256).translate((0, 0, coil[2])).extract_feature_edges().tube(radius=1.2e-3),
           color="orange")
p.camera_position = [(0.13, -0.16, 0.12), (0, 0, 0), (0, 0, 1)]
p.subplot(0, 1)
p.add_text("|B| (log) and field lines of Re B in the plane y = 0", font_size=11)
p.add_mesh(plane, scalars="|B| [µT]", cmap="viridis", log_scale=True, clim=[0.3, 300],
           scalar_bar_args=dict(title="|B| [µT]", vertical=False, position_x=0.2, width=0.6))
sx = np.r_[np.linspace(-0.085, 0.085, 30), np.linspace(-0.047, -0.03, 6), np.linspace(0.03, 0.047, 6)]
seeds = pv.PolyData(np.c_[sx, np.zeros(len(sx)), np.full(len(sx), 0.02)])
lines = plane.streamlines_from_source(seeds, vectors="Re B", max_length=0.5, integration_direction="both",
                                      initial_step_length=0.2)
p.add_mesh(lines, color="white", line_width=1, opacity=0.7)
for x in (-R, R):
    p.add_mesh(pv.Circle(radius=r, resolution=128).rotate_x(90).translate((x, -1e-4, 0)).extract_feature_edges(), color="red", line_width=3)
for x in (-coil[6], coil[6]):
    p.add_mesh(pv.Sphere(radius=1.5e-3, center=(x, -1e-4, coil[2])), color="orange")
p.view_xz(); p.camera.zoom(1.3)
p.screenshot(f"{out}/eddy3d_ring.png")
print("images written to", out)
