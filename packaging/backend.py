"""Minimal PEP 517 / PEP 660 build backend for mesh_tools' Python modules (mesh_io, mesh_proc,
mesh_bem) backed by nobcpp (packaging/nobcpp.cpp).

Settings (pip --config-settings / uv --config-setting, or environment variables):
    build-dir   MESH_TOOLS_BUILD_DIR   default build/nob
    profile     MESH_TOOLS_PROFILE     default release
    gpu         MESH_TOOLS_GPU         mesh_bem GPU offload: auto (default), hip, cuda, off


Uses only the Python standard library (plus tomli on Python < 3.11) so `pip` and
`uv` can build wheels, sdists, and editable installs directly via nobcpp without
requiring CMake-based Python build backends or setuptools.
"""

from __future__ import annotations

import base64
import hashlib
import io
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import sysconfig
import tarfile
import zipfile

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib


def _load_pyproject(root: Path) -> dict:
    with (root / "pyproject.toml").open("rb") as f:
        return tomllib.load(f)


def _normalize_dist_name(name: str) -> str:
    return re.sub(r"[-_.]+", "_", name).lower()


def _wheel_tags() -> tuple[str, str, str]:
    impl = sys.implementation.name
    ver = f"{sys.version_info.major}{sys.version_info.minor}"
    if impl == "cpython":
        py_tag = f"cp{ver}"
        abi_tag = f"cp{ver}"
        if sysconfig.get_config_var("Py_GIL_DISABLED"):
            abi_tag += "t"
    else:
        py_tag = f"py{ver}"
        soabi = sysconfig.get_config_var("SOABI") or ""
        abi_tag = soabi.replace("-", "_").replace(".", "_") if soabi else "none"

    plat = sysconfig.get_platform().replace("-", "_").replace(".", "_")
    return py_tag, abi_tag, plat


def _format_metadata(root: Path, pyproject: dict) -> str:
    proj = pyproject["project"]
    lines = [
        "Metadata-Version: 2.1",
        f"Name: {proj['name']}",
        f"Version: {proj['version']}",
    ]
    if "description" in proj:
        lines.append(f"Summary: {proj['description']}")
    if "requires-python" in proj:
        lines.append(f"Requires-Python: {proj['requires-python']}")
    if "keywords" in proj:
        kw = proj["keywords"]
        lines.append(f"Keywords: {','.join(kw) if isinstance(kw, list) else kw}")
    for c in proj.get("classifiers", []):
        lines.append(f"Classifier: {c}")
    for dep in proj.get("dependencies", []):
        lines.append(f"Requires-Dist: {dep}")
    for extra, deps in proj.get("optional-dependencies", {}).items():
        lines.append(f"Provides-Extra: {extra}")
        for dep in deps:
            if ";" in dep:
                req, marker = dep.split(";", 1)
                lines.append(f"Requires-Dist: {req.strip()} ; ({marker.strip()}) and extra == '{extra}'")
            else:
                lines.append(f"Requires-Dist: {dep} ; extra == '{extra}'")

    readme_text = ""
    readme = proj.get("readme")
    if isinstance(readme, str):
        readme_path = root / readme
        if readme_path.is_file():
            content_type = "text/markdown" if readme_path.suffix.lower() == ".md" else "text/plain"
            lines.append(f"Description-Content-Type: {content_type}")
            readme_text = readme_path.read_text(encoding="utf-8")

    return "\n".join(lines) + "\n\n" + readme_text


def _format_wheel_file(tag: str) -> str:
    return (
        "Wheel-Version: 1.0\n"
        "Generator: nobcpp-pep517\n"
        "Root-Is-Purelib: false\n"
        f"Tag: {tag}\n"
    )


def _find_cxx_compiler() -> tuple[str, bool]:
    """Return (compiler_executable, is_msvc)."""
    env_cxx = os.environ.get("CXX")
    if env_cxx:
        is_msvc = Path(env_cxx).stem.lower() in {"cl", "clang-cl"}
        return env_cxx, is_msvc

    if sys.platform == "win32":
        for cand in ("cl", "clang-cl", "clang++", "g++", "c++"):
            found = shutil.which(cand)
            if found:
                return found, cand in {"cl", "clang-cl"}
    else:
        for cand in ("c++", "g++", "clang++"):
            found = shutil.which(cand)
            if found:
                return found, False

    raise RuntimeError("No C++ compiler found. Set CXX or install g++ / clang++ / MSVC.")


def _config_str(config_settings: dict | None, key: str) -> str | None:
    if not config_settings or key not in config_settings:
        return None
    val = config_settings[key]
    if isinstance(val, list):
        return str(val[-1]) if val else None
    return str(val)


def _resolve_build_dir(root: Path, config_settings: dict | None) -> Path:
    cfg = _config_str(config_settings, "build-dir")
    if cfg:
        return Path(cfg).resolve()
    env_dir = os.environ.get("MESH_TOOLS_BUILD_DIR")
    if env_dir:
        return Path(env_dir).resolve()
    return (root / "build" / "nob").resolve()


def _resolve_profile(config_settings: dict | None) -> str:
    cfg = _config_str(config_settings, "profile")
    if cfg:
        return cfg
    return os.environ.get("MESH_TOOLS_PROFILE", "release")


def _resolve_gpu(config_settings: dict | None) -> str | None:
    return _config_str(config_settings, "gpu") or os.environ.get("MESH_TOOLS_GPU") or None


TOP_LEVEL = ("mesh_io", "mesh_proc", "mesh_bem")


def _ensure_nobcpp_binary(root: Path, build_dir: Path) -> Path:
    build_dir.mkdir(parents=True, exist_ok=True)
    exe_name = "nobcpp_python.exe" if sys.platform == "win32" else "nobcpp_python"
    nobcpp_bin = build_dir / exe_name

    src = (root / "packaging" / "nobcpp.cpp").resolve()
    deps = [
        src,
        (root / "nobcpp.hpp").resolve(),
        (root / "mesh_common" / "mesh_common_build.hpp").resolve(),
        (root / "mesh_io" / "mesh_io_build.hpp").resolve(),
        (root / "mesh_proc" / "mesh_proc_build.hpp").resolve(),
        (root / "mesh_bem" / "mesh_bem_build.hpp").resolve(),
    ]

    needs_build = not nobcpp_bin.exists()
    if not needs_build:
        bin_mtime = nobcpp_bin.stat().st_mtime
        needs_build = any(p.exists() and p.stat().st_mtime > bin_mtime for p in deps)

    if needs_build:
        cxx, is_msvc = _find_cxx_compiler()
        if is_msvc:
            cmd = [
                cxx,
                "/nologo",
                "/std:c++20",
                "/EHsc",
                "/O2",
                "/DNOBCPP_NO_SELF_REBUILD",
                str(src),
                f"/Fe:{nobcpp_bin}",
                f"/Fo:{build_dir / 'nobcpp_python.obj'}",
            ]
        else:
            cmd = [
                cxx,
                "-std=c++20",
                "-O2",
                "-DNOBCPP_NO_SELF_REBUILD",
                "-o",
                str(nobcpp_bin),
                str(src),
            ]
        subprocess.run(cmd, cwd=str(root), check=True)

    return nobcpp_bin


def _build_extension(root: Path, config_settings: dict | None) -> Path:
    """Build the Python modules with nobcpp and return the directory holding them."""
    build_dir = _resolve_build_dir(root, config_settings)
    profile = _resolve_profile(config_settings)
    nobcpp_bin = _ensure_nobcpp_binary(root, build_dir)
    cmd = [str(nobcpp_bin), profile, "--build-dir", str(build_dir), "--python", sys.executable]
    gpu = _resolve_gpu(config_settings)
    if gpu:
        cmd.append(f"--gpu={gpu}")
    cmd += ["build", "mesh_io", "mesh_proc_python", "mesh_bem_python", "python_stubs"]
    subprocess.run(cmd, cwd=str(root), check=True)

    out_dir = Path((build_dir / "python_dir.txt").read_text(encoding="utf-8").strip())
    ext_suffix = sysconfig.get_config_var("EXT_SUFFIX") or (".pyd" if sys.platform == "win32" else ".so")
    for rel in (f"mesh_io{ext_suffix}", f"mesh_proc{ext_suffix}", f"mesh_bem/_core{ext_suffix}"):
        if not (out_dir / rel).is_file():
            raise FileNotFoundError(f"Expected built extension at {out_dir / rel}, but it was not produced.")
    return out_dir


def _payload(out_dir: Path) -> list[tuple[str, Path]]:
    """The files of the wheel: everything below the Python output directory."""
    files = []
    for p in sorted(out_dir.rglob("*")):
        if p.is_file() and "__pycache__" not in p.parts and p.suffix not in {".pyc", ".pyo"}:
            files.append((p.relative_to(out_dir).as_posix(), p))
    return files


def _record_entry(arcname: str, data: bytes) -> str:
    digest = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).rstrip(b"=").decode("ascii")
    return f"{arcname},sha256={digest},{len(data)}"


def _write_wheel_file(
    wheel_directory: str,
    root: Path,
    pyproject: dict,
    payload_files: list[tuple[str, bytes | Path]],
) -> str:
    proj = pyproject["project"]
    dist = _normalize_dist_name(proj["name"])
    version = proj["version"]
    py_tag, abi_tag, plat_tag = _wheel_tags()
    tag = f"{py_tag}-{abi_tag}-{plat_tag}"

    wheel_name = f"{dist}-{version}-{tag}.whl"
    wheel_path = Path(wheel_directory) / wheel_name
    dist_info = f"{dist}-{version}.dist-info"

    metadata_bytes = _format_metadata(root, pyproject).encode("utf-8")
    wheel_bytes = _format_wheel_file(tag).encode("utf-8")
    top_level_bytes = ("\n".join(TOP_LEVEL) + "\n").encode("utf-8")

    records: list[str] = []
    with zipfile.ZipFile(wheel_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for arcname, source in payload_files:
            if isinstance(source, Path):
                data = source.read_bytes()
                zi = zipfile.ZipInfo(arcname)
                zi.external_attr = (source.stat().st_mode & 0xFFFF) << 16
                zf.writestr(zi, data, compress_type=zipfile.ZIP_DEFLATED)
            else:
                data = source
                zf.writestr(arcname, data)
            records.append(_record_entry(arcname, data))

        for name, data in (
            (f"{dist_info}/METADATA", metadata_bytes),
            (f"{dist_info}/WHEEL", wheel_bytes),
            (f"{dist_info}/top_level.txt", top_level_bytes),
        ):
            zf.writestr(name, data)
            records.append(_record_entry(name, data))

        record_arcname = f"{dist_info}/RECORD"
        records.append(f"{record_arcname},,")
        zf.writestr(record_arcname, ("\n".join(records) + "\n").encode("utf-8"))

    return wheel_name


# ---------------------------------------------------------------------------
# PEP 517 / PEP 660 hooks
# ---------------------------------------------------------------------------


def get_requires_for_build_wheel(config_settings: dict | None = None) -> list[str]:
    return []


def get_requires_for_build_sdist(config_settings: dict | None = None) -> list[str]:
    return []


def get_requires_for_build_editable(config_settings: dict | None = None) -> list[str]:
    return []


def prepare_metadata_for_build_wheel(metadata_directory: str, config_settings: dict | None = None) -> str:
    root = Path.cwd().resolve()
    pyproject = _load_pyproject(root)
    proj = pyproject["project"]
    dist = _normalize_dist_name(proj["name"])
    version = proj["version"]
    py_tag, abi_tag, plat_tag = _wheel_tags()
    tag = f"{py_tag}-{abi_tag}-{plat_tag}"

    dist_info = f"{dist}-{version}.dist-info"
    out = Path(metadata_directory) / dist_info
    out.mkdir(parents=True, exist_ok=True)
    (out / "METADATA").write_text(_format_metadata(root, pyproject), encoding="utf-8")
    (out / "WHEEL").write_text(_format_wheel_file(tag), encoding="utf-8")
    (out / "top_level.txt").write_text("\n".join(TOP_LEVEL) + "\n", encoding="utf-8")
    return dist_info


def prepare_metadata_for_build_editable(metadata_directory: str, config_settings: dict | None = None) -> str:
    return prepare_metadata_for_build_wheel(metadata_directory, config_settings)


def build_wheel(
    wheel_directory: str,
    config_settings: dict | None = None,
    metadata_directory: str | None = None,
) -> str:
    root = Path.cwd().resolve()
    pyproject = _load_pyproject(root)
    out_dir = _build_extension(root, config_settings)
    return _write_wheel_file(wheel_directory, root, pyproject, _payload(out_dir))


def build_editable(
    wheel_directory: str,
    config_settings: dict | None = None,
    metadata_directory: str | None = None,
) -> str:
    root = Path.cwd().resolve()
    pyproject = _load_pyproject(root)
    out_dir = _build_extension(root, config_settings)
    pth_bytes = (str(out_dir.resolve()) + "\n").encode("utf-8")
    return _write_wheel_file(wheel_directory, root, pyproject, [("mesh_tools.pth", pth_bytes)])


def _iter_sdist_files(root: Path) -> list[Path]:
    include_files = [
        "pyproject.toml",
        "nobcpp.hpp",
        "nobcpp.lock",
        "mesh_common/mesh_common_build.hpp",
        "mesh_io/mesh_io_build.hpp",
        "mesh_io/nobcpp.cpp",
        "mesh_io/README.md",
        "README.md",
        "packaging/backend.py",
        "packaging/nobcpp.cpp",
        "mesh_proc/mesh_proc_build.hpp",
        "mesh_bem/mesh_bem_build.hpp",
        "mesh_bem/README.md",
    ]
    include_dirs = [
        "mesh_common/src/core",
        "mesh_io/src/core",
        "mesh_io/src/python",
        "mesh_io/src/python_shared",
        "mesh_proc/src/core",
        "mesh_proc/src/python",
        "mesh_bem/src/mesh_bem",
        "mesh_bem/src/gpu",
        "mesh_bem/src/cli",
        "mesh_bem/src/python",
    ]
    skip_suffixes = {".pyc", ".pyo", ".so", ".pyd", ".dll", ".o", ".obj", ".a"}

    files: list[Path] = []
    for rel in include_files:
        p = root / rel
        if p.is_file():
            files.append(p)

    for rel_dir in include_dirs:
        base = root / rel_dir
        if not base.is_dir():
            continue
        for p in sorted(base.rglob("*")):
            if not p.is_file():
                continue
            if "__pycache__" in p.parts or p.suffix.lower() in skip_suffixes:
                continue
            files.append(p)

    return files


def build_sdist(sdist_directory: str, config_settings: dict | None = None) -> str:
    root = Path.cwd().resolve()
    pyproject = _load_pyproject(root)
    proj = pyproject["project"]
    dist = _normalize_dist_name(proj["name"])
    version = proj["version"]
    prefix = f"{dist}-{version}"

    sdist_name = f"{prefix}.tar.gz"
    sdist_path = Path(sdist_directory) / sdist_name

    pkg_info_bytes = _format_metadata(root, pyproject).encode("utf-8")

    with tarfile.open(sdist_path, "w:gz") as tf:
        info = tarfile.TarInfo(name=f"{prefix}/PKG-INFO")
        info.size = len(pkg_info_bytes)
        info.mode = 0o644
        tf.addfile(info, io.BytesIO(pkg_info_bytes))

        for path in _iter_sdist_files(root):
            rel = path.relative_to(root).as_posix()
            tf.add(path, arcname=f"{prefix}/{rel}", recursive=False)

    return sdist_name
