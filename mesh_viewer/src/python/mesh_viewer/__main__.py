"""The mesh_viewer app: `mesh-viewer file.vtu` (installed command) or `python -m mesh_viewer file.vtu`.

The same program as the mesh_viewer executable; `mesh-viewer --help` lists the options.
"""

from __future__ import annotations

import sys


def main() -> int:
    from . import _core

    return _core._run_cli(["mesh-viewer", *sys.argv[1:]])


if __name__ == "__main__":
    sys.exit(main())
