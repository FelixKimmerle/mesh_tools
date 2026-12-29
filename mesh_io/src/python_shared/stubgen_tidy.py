"""Runs nanobind's stubgen and makes the NumPy types in the .pyi readable.

nanobind 2.5 writes every nb::ndarray as ``Annotated[ArrayLike, dict(dtype='int64', ...)]``,
which editors show as the long ArrayLike union. Here a returned array becomes
``numpy.typing.NDArray[numpy.int64]`` and a parameter ``numpy.typing.ArrayLike`` (what it
accepts); shapes stay in the docstrings.

    python stubgen_tidy.py <stubgen.py> <stubgen arguments ...>    (with -o <file.pyi>)
"""

from __future__ import annotations

import re
import subprocess
import sys

ANNOTATED = re.compile(r"Annotated\[ArrayLike, dict\((?P<args>[^()]*(?:\([^()]*\)[^()]*)*)\)\]")
DTYPE = re.compile(r"dtype='(\w+)'")


def ndarray(m: re.Match[str]) -> str:
    dtype = DTYPE.search(m.group("args"))
    return f"numpy.typing.NDArray[numpy.{dtype.group(1)}]" if dtype else "numpy.typing.NDArray[typing.Any]"


def tidy_line(line: str) -> str:
    if "Annotated[ArrayLike" not in line:
        return line
    # parameters accept anything array-like; return values are arrays of a known dtype
    head, arrow, ret = line.partition(") ->")
    if not arrow:
        return ANNOTATED.sub(ndarray, line)  # e.g. a variable annotation
    return ANNOTATED.sub("numpy.typing.ArrayLike", head) + arrow + ANNOTATED.sub(ndarray, ret)


def tidy(text: str) -> str:
    out = "\n".join(tidy_line(line) for line in text.split("\n"))
    if out == text:
        return text
    # at the top: always valid, whatever stubgen's own imports look like (multi-line ones too)
    lines = out.split("\n")
    add = [imp for imp in ("import numpy", "import numpy.typing", "import typing") if imp not in lines]
    out = "\n".join(add + lines)
    if "Annotated[" not in out:
        out = re.sub(r"^from typing import (.*)$", lambda m: _drop_name(m, "Annotated"), out, flags=re.M)
    return out


def _drop_name(m: re.Match[str], name: str) -> str:
    names = [n.strip() for n in m.group(1).split(",") if n.strip() != name]
    return f"from typing import {', '.join(names)}" if names else ""


# How stubgen is started, in an interpreter of its own:
#
# NumPy is not needed to build. stubgen imports each module, and the packages mesh_bem and mesh_viewer
# import numpy at their top; they only use it in functions, which stubgen does not call. So where the
# interpreter has no NumPy, an empty module takes its place (any use of it would still fail loudly).
#
# Windows: Python (3.8+) does not search PATH for the DLLs an extension module links, so a module
# that links a runtime DLL of the toolchain (mesh_bem: LLVM's libomp.dll next to clang-cl) does not
# import in a plain build. PATH's directories are added (os.add_dll_directory); the wheels bundle
# those DLLs (delvewheel).
_RUN_STUBGEN = """
import importlib.util, os, runpy, sys, types
if importlib.util.find_spec("numpy") is None:
    sys.modules["numpy"] = types.ModuleType("numpy")
if sys.platform == "win32":
    for d in os.environ.get("PATH", "").split(os.pathsep):
        if d and os.path.isdir(d):
            try:
                os.add_dll_directory(d)
            except OSError:
                pass
sys.argv = sys.argv[1:]
sys.path[:] = [os.path.dirname(os.path.abspath(sys.argv[0])), *(p for p in sys.path if p)]
runpy.run_path(sys.argv[0], run_name="__main__")
"""


def main() -> int:
    stubgen, args = sys.argv[1], sys.argv[2:]
    cmd = [sys.executable, "-c", _RUN_STUBGEN, stubgen, *args]
    code = subprocess.run(cmd).returncode
    if code != 0:
        return code
    out = args[args.index("-o") + 1]
    with open(out, encoding="utf-8") as f:
        text = f.read()
    tidied = tidy(text)
    if tidied != text:
        with open(out, "w", encoding="utf-8") as f:
            f.write(tidied)
    return 0


if __name__ == "__main__":
    sys.exit(main())
