"""python -m mesh_bem <command> --option value ...  (the command line tool from Python)."""
import json
import sys

import mesh_bem

if len(sys.argv) < 2:
    print(mesh_bem.help())
    sys.exit(1)
opts = {}
args = sys.argv[2:]
i = 0
while i < len(args):
    key = args[i].lstrip("-")
    if i + 1 < len(args) and not args[i + 1].startswith("--"):
        opts.setdefault(key, []).append(args[i + 1])
        i += 2
    else:
        opts.setdefault(key, []).append("true")
        i += 1
print(json.dumps(json.loads(mesh_bem.core.run_command(sys.argv[1], opts)), indent=2))
