"""The mesh_tools Python pipeline: mesh -> check -> solve -> write -> look at it.

A copper ring under a circular coil at 50 Hz (Thomson's jumping ring, see example 08):

    PYTHONPATH=build/nob/release/python python3 mesh_bem/examples/python/pipeline.py [output_dir]
    mesh_viewer <output_dir>/ring_result.vtu <output_dir>/plane.vtu

(or with the wheel installed: pip install . ; python3 mesh_bem/examples/python/pipeline.py)
"""
import os
import sys

import numpy as np

import mesh_bem
from mesh_bem.drivers import eddy3d_hpsi
import mesh_io
import mesh_proc

out = sys.argv[1] if len(sys.argv) > 1 else "pipeline_out"
os.makedirs(out, exist_ok=True)

# 1. The mesh: any mesh_io.Mesh with triangle / quad cells and the domain on each side as cell
#    data (dom_minus / dom_plus, or a gmsh `region`). Here a torus from mesh_proc's generators,
#    written and read back as a file would come from a mesher.
ring = mesh_proc.generate.torus(R=0.1, r=0.01, nu=48, nv=12)
mesh_io.write(os.path.join(out, "ring.vtu"), ring)
ring = mesh_io.read(os.path.join(out, "ring.vtu"))

# 2. Check it with mesh_proc: bounds, element size, topology (the ring has a hole: genus 1, so
#    the solver needs the cohomology of the surface, which mesh_proc computes too).
lo, hi = mesh_proc.bounds(ring)
print(f"ring: {ring.num_points} points, bounds {lo} .. {hi}, h = {mesh_proc.mean_edge_length(ring):.4f} m")
topo = mesh_proc.surface_topology(ring)
print(f"components {topo.num_components}, genus {topo.components()[0]['genus']}, "
      f"oriented {topo.consistently_oriented}, volume {mesh_proc.enclosed_volume(ring, 1):.3e} m^3")

# 3. Solve: copper (sigma = 5.8e7 S/m), a 100 A coil of radius 8 cm 1 cm below the ring.
scene = mesh_bem.EddyScene(50, [dict(domain=1, sigma=5.8e7)],
                            coils=[(0, 0, -0.01, 0, 0, 1, 0.08, 100.0)])
sol = eddy3d_hpsi.run(ring, scene)  # the H-psi driver (mesh_bem/drivers/eddy3d_hpsi.py)
print(f"losses in the ring: {sol['conductors'][0]['loss_W']:.4g} W")

# 4. Results as mesh_io meshes: the surface with the solution (loadable again with
#    mesh_bem.load_solution), and the fields on a plane through the ring axis.
mesh_io.write(os.path.join(out, "ring_result.vtu"), sol.to_mesh())

n = 121
xs = np.linspace(-0.15, 0.15, n)
X, Z = np.meshgrid(xs, xs)
idx = np.arange(n * n).reshape(n, n)
quads = np.c_[idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel(), idx[1:, 1:].ravel(), idx[1:, :-1].ravel()]
plane = mesh_io.Mesh(np.c_[X.ravel(), np.zeros(n * n), Z.ravel()], [("quad", quads)])
fields = sol.evaluate_on(plane)  # H, B, A, E, J (complex) and the domain at every point
lo_b, hi_b, _ = mesh_proc.field_range(fields, "B")
print(f"|B| on the plane: {lo_b:.3g} .. {hi_b:.3g} T")
mesh_io.write(os.path.join(out, "plane.vtu"), fields)

print(f"written to {out}/: ring.vtu, ring_result.vtu, plane.vtu")
print(f"view:  mesh_viewer {out}/ring_result.vtu {out}/plane.vtu")
