"""mesh_bem: boundary element methods in mesh_tools, Python interface.

The compiled core is the extension module ``mesh_bem._core``; this package re-exports it and
adds a few helpers. Meshes can be mesh_io.Mesh objects everywhere, results come back as
mesh_io.Mesh objects (``to_mesh()``, ``evaluate_on()``):

    import mesh_io, mesh_bem
    mesh = mesh_io.read("ring.vtu")           # dom_minus / dom_plus (or region) as cell data
    sol = mesh_bem.solve_eddy3d(mesh, frequency=50, conductors=[dict(domain=1, sigma=3.5e7)],
                                uniform_H=(0, 0, 1))
    print(sol["conductors"][0]["loss_W"])
    mesh_io.write("ring_result.vtu", sol.to_mesh())
"""

import json

from ._core import *  # noqa: F401,F403
from . import _core as core  # noqa: F401


def run(command, **options):
    """Run a command of the command line tool and return its JSON summary as a dict.

    Options are given as keyword arguments with '_' for '-', lists for repeated options:
        mesh_bem.run("eddy2d", mesh="tube.vtu", frequency=50,
                     conductor=["domain=1,sigma=5.8e7,current=1"], out="tube_out.vtu")
    """
    opts = {}
    for k, v in options.items():
        key = k.replace("_", "-")
        if isinstance(v, bool):
            opts[key] = ["true" if v else "false"]
        elif isinstance(v, (list, tuple)) and not (key in ("center", "size") and all(isinstance(x, (int, float)) for x in v)):
            opts[key] = [",".join(map(str, x)) if isinstance(x, (list, tuple)) else str(x) for x in v]
        elif isinstance(v, (list, tuple)):
            opts[key] = [",".join(map(str, v))]
        else:
            opts[key] = [str(v)]
    return json.loads(core.run_command(command, opts))
