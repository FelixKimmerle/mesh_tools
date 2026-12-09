"""mesh_bem: boundary element template library, Python interface.

The compiled core is the extension module ``mesh_bem_core`` (built by ``./nobcpp release``
into ``build/nob/release``). This package finds it, re-exports it and adds a few helpers.

    import mesh_bem
    mesh = mesh_bem.icosphere(0.05, 3)
    res = mesh_bem.solve_eddy3d(mesh, frequency=2000, conductors=[dict(domain=1, sigma=1e6)],
                             uniform_H=(0, 0, 1))
    print(res["conductors"][0]["loss_W"])
"""

import glob
import json
import os
import sys

_here = os.path.dirname(os.path.abspath(__file__))
_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(_here))))  # mesh_tools/


def _find_core():
    env = os.environ.get("MESH_BEM_CORE_DIR")
    candidates = ([env] if env else []) + [
        os.path.join(_root, "build", "nob", p) for p in ("release", "relwithdebinfo", "debug")
    ]
    for d in candidates:
        if d and glob.glob(os.path.join(d, "mesh_bem_core*.so")) or glob.glob(os.path.join(d, "mesh_bem_core*.pyd")):
            return d
    return None


_core_dir = _find_core()
if _core_dir and _core_dir not in sys.path:
    sys.path.insert(0, _core_dir)

from mesh_bem_core import *  # noqa: E402,F401,F403
import mesh_bem_core as core  # noqa: E402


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
