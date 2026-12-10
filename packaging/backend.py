"""Minimal PEP 517 / PEP 660 build backend for mesh_tools' Python modules (mesh_io, mesh_proc,
mesh_bem, mesh_viewer) backed by nobcpp (packaging/nobcpp.cpp).

Two distributions come from this repository, chosen by `[tool.mesh_tools] package` in pyproject.toml:
    mesh-tools  everything (mesh_proc, mesh_bem, mesh_viewer); requires mesh-io of the same version
    mesh-io     only the mesh_io module (its sdist: `python packaging/backend.py sdist mesh-io <dir>`)

Settings (pip --config-settings / uv --config-setting, or environment variables):
    build-dir   MESH_TOOLS_BUILD_DIR   default: build/nob for editable installs (shared with ./nobcpp, so
                                       rebuilds take effect), build/wheel/<python tag> for wheels
    profile     MESH_TOOLS_PROFILE     default release
    gpu         MESH_TOOLS_GPU         mesh_bem GPU offload: auto (default), hip, cuda, off
    viewer      MESH_TOOLS_VIEWER      mesh_viewer: auto (default: if pkg-config finds Vulkan), on, off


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


def _stable_abi() -> bool:
    """The modules are built for the stable ABI (mesh_io_build.hpp: Python >= 3.12, not free-threaded):
    one wheel (cp312-abi3) for every Python from 3.12 on."""
    return (
        sys.implementation.name == "cpython"
        and sys.version_info >= (3, 12)
        and not sysconfig.get_config_var("Py_GIL_DISABLED")
    )


def _ext_suffix() -> str:
    if _stable_abi():
        return ".pyd" if sys.platform == "win32" else ".abi3.so"
    return sysconfig.get_config_var("EXT_SUFFIX") or (".pyd" if sys.platform == "win32" else ".so")


def _wheel_tags() -> tuple[str, str, str]:
    plat = sysconfig.get_platform().replace("-", "_").replace(".", "_")
    if _stable_abi():
        return "cp312", "abi3", plat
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
    return py_tag, abi_tag, plat


# Third-party code in the mesh_io module (licenses/README.md); mesh-tools ships all of licenses/.
MESH_IO_LICENSES = {"README.md", "pugixml.txt", "base64.txt", "zlib.txt", "hdf5.txt", "netcdf-c.txt",
                    "seacas-exodus.txt", "nanobind.txt", "robin-map.txt"}


def _license_files(root: Path, kind: str = "mesh-tools") -> list[Path]:
    """LICENSE (if there is one) and the third-party license texts in licenses/."""
    files = [p for p in (root / "LICENSE", root / "LICENSE.md", root / "LICENSE.txt") if p.is_file()]
    if (root / "licenses").is_dir():
        files += sorted(
            p for p in (root / "licenses").iterdir()
            if p.is_file() and (kind == "mesh-tools" or p.name in MESH_IO_LICENSES)
        )
    return files


def _format_entry_points(pyproject: dict) -> str:
    scripts = pyproject["project"].get("scripts", {})
    gui = pyproject["project"].get("gui-scripts", {})
    out = ""
    for section, entries in (("console_scripts", scripts), ("gui_scripts", gui)):
        if entries:
            out += f"[{section}]\n" + "".join(f"{k} = {v}\n" for k, v in entries.items()) + "\n"
    return out


def _format_metadata(root: Path, pyproject: dict, editable: bool = False) -> str:
    proj = pyproject["project"]
    lines = [
        "Metadata-Version: 2.4",
        f"Name: {proj['name']}",
        f"Version: {proj['version']}",
    ]
    lic = proj.get("license")
    if isinstance(lic, str):
        lines.append(f"License-Expression: {lic}")
    for p in _license_files(root, _package(pyproject)):
        lines.append(f"License-File: {p.relative_to(root).as_posix()}")
    for name, url in proj.get("urls", {}).items():
        lines.append(f"Project-URL: {name}, {url}")
    if "description" in proj:
        lines.append(f"Summary: {proj['description']}")
    if "requires-python" in proj:
        lines.append(f"Requires-Python: {proj['requires-python']}")
    if "keywords" in proj:
        kw = proj["keywords"]
        lines.append(f"Keywords: {','.join(kw) if isinstance(kw, list) else kw}")
    for c in proj.get("classifiers", []):
        lines.append(f"Classifier: {c}")
    for dep in _dependencies(pyproject, editable):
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


def _resolve_build_dir(root: Path, config_settings: dict | None, editable: bool = False) -> Path:
    cfg = _config_str(config_settings, "build-dir")
    if cfg:
        return Path(cfg).resolve()
    env_dir = os.environ.get("MESH_TOOLS_BUILD_DIR")
    if env_dir:
        return Path(env_dir).resolve()
    if editable:
        return (root / "build" / "nob").resolve()
    # Wheels: apart from the development build. Two nobcpp scripts (./nobcpp, nobcpp_python) in one
    # build directory each keep their own record of what they built, so one can take an object
    # file the other rebuilt (e.g. for another Python) as up to date.
    py_tag, abi_tag, _ = _wheel_tags()
    return (root / "build" / "wheel" / f"{py_tag}-{abi_tag}").resolve()


def _resolve_profile(config_settings: dict | None) -> str:
    cfg = _config_str(config_settings, "profile")
    if cfg:
        return cfg
    return os.environ.get("MESH_TOOLS_PROFILE", "release")


def _resolve_gpu(config_settings: dict | None) -> str | None:
    return _config_str(config_settings, "gpu") or os.environ.get("MESH_TOOLS_GPU") or None


TOP_LEVEL = {"mesh-tools": ("mesh_proc", "mesh_bem", "mesh_viewer"), "mesh-io": ("mesh_io", "mesh_io-stubs")}


def _package(pyproject: dict) -> str:
    kind = pyproject.get("tool", {}).get("mesh_tools", {}).get("package", "mesh-tools")
    if kind not in TOP_LEVEL:
        raise ValueError(f"[tool.mesh_tools] package: mesh-tools or mesh-io, not {kind!r}")
    return kind


def _dependencies(pyproject: dict, editable: bool = False) -> list[str]:
    """[project] dependencies, or [tool.mesh_tools] dependencies when they are dynamic. A mesh-tools
    wheel requires mesh-io of the same version (its mesh_io module); an editable install has it in
    its own build directory."""
    proj = pyproject["project"]
    deps = list(proj.get("dependencies", []) or pyproject.get("tool", {}).get("mesh_tools", {}).get("dependencies", []))
    if _package(pyproject) == "mesh-tools" and not editable:
        deps.insert(0, f"mesh-io=={proj['version']}")
    return deps


def _is_mesh_io_file(rel: str) -> bool:
    """The mesh_io module's files in the Python output directory (mesh_io.cpython-*.so, mesh_io.pyi)."""
    return "/" not in rel and rel.startswith("mesh_io.")


def _resolve_viewer(config_settings: dict | None) -> bool:
    val = (_config_str(config_settings, "viewer") or os.environ.get("MESH_TOOLS_VIEWER") or "auto").lower()
    if val in ("on", "1", "true", "yes"):
        return True
    if val in ("off", "0", "false", "no"):
        return False
    if sys.platform == "win32":
        return bool(os.environ.get("VULKAN_SDK"))
    pkg_config = shutil.which("pkg-config") or shutil.which("pkgconf")
    have_glslc = shutil.which("glslc") or shutil.which("glslangValidator")
    if not pkg_config or not have_glslc:
        return False
    return subprocess.run([pkg_config, "--exists", "vulkan"], check=False).returncode == 0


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
        (root / "mesh_viewer" / "mesh_viewer_build.hpp").resolve(),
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
                "-pthread",  # glibc < 2.34 (manylinux_2_28): std::thread needs libpthread
                "-DNOBCPP_NO_SELF_REBUILD",
                "-o",
                str(nobcpp_bin),
                str(src),
            ]
        subprocess.run(cmd, cwd=str(root), check=True)

    return nobcpp_bin


def _build_extension(root: Path, config_settings: dict | None, kind: str = "mesh-tools", editable: bool = False) -> Path:
    """Build the Python modules with nobcpp and return the directory holding them."""
    build_dir = _resolve_build_dir(root, config_settings, editable)
    profile = _resolve_profile(config_settings)
    nobcpp_bin = _ensure_nobcpp_binary(root, build_dir)
    cmd = [str(nobcpp_bin), profile, "--build-dir", str(build_dir), "--python", sys.executable]
    gpu = _resolve_gpu(config_settings)
    if gpu and kind == "mesh-tools":  # (mesh_bem's option)
        cmd.append(f"--gpu={gpu}")
    viewer = kind == "mesh-tools" and _resolve_viewer(config_settings)
    if kind == "mesh-io":
        targets = ["mesh_io"]
        if (root / "mesh_proc").is_dir():
            cmd.append("--mesh-io-only")  # the repository, not the mesh-io sdist
    else:
        targets = ["mesh_io", "mesh_proc_python", "mesh_bem_python"]
        if viewer:
            targets.append("mesh_viewer_python")
        else:
            cmd.append("--no-viewer")
            print("mesh_tools: building without mesh_viewer (no Vulkan found; MESH_TOOLS_VIEWER=on forces it)")
    cmd += ["build", *targets, "python_stubs"]
    subprocess.run(cmd, cwd=str(root), check=True)

    out_dir = Path((build_dir / "python_dir.txt").read_text(encoding="utf-8").strip())
    if not viewer and (out_dir / "mesh_viewer").exists():
        shutil.rmtree(out_dir / "mesh_viewer")  # left over from an earlier build with it
    ext_suffix = _ext_suffix()
    expected = [f"mesh_io{ext_suffix}"]
    if kind == "mesh-tools":
        expected += [f"mesh_proc{ext_suffix}", f"mesh_bem/_core{ext_suffix}"]
    if viewer:
        expected.append(f"mesh_viewer/_core{ext_suffix}")
    for rel in expected:
        if not (out_dir / rel).is_file():
            raise FileNotFoundError(f"Expected built extension at {out_dir / rel}, but it was not produced.")
    return out_dir


def _payload(out_dir: Path, kind: str) -> list[tuple[str, bytes | Path]]:
    """The files of the wheel: below the Python output directory, the mesh_io module (mesh-io) or
    everything else (mesh-tools)."""
    files = []
    for p in sorted(out_dir.rglob("*")):
        rel = p.relative_to(out_dir).as_posix()
        if _is_mesh_io_file(rel) != (kind == "mesh-io"):
            continue
        # modules of other Python versions left in the build directory (stable ABI: *.abi3.so only)
        if p.suffix in (".so", ".pyd") and _stable_abi() and sys.platform != "win32" and ".abi3." not in p.name:
            continue
        if p.is_file() and "__pycache__" not in p.parts and p.suffix not in {".pyc", ".pyo"}:
            files.append((rel, p))
    return files + _typing_markers(files, kind)


def _typing_markers(files: list[tuple[str, Path]], kind: str) -> list[tuple[str, bytes | Path]]:
    """What type checkers need besides the .pyi files (PEP 561): mypy only reads installed stubs of
    packages marked with py.typed. mesh_io is a single extension module, which cannot be marked:
    its stub also goes into the stub-only package mesh_io-stubs. mesh_proc's stubs (a directory
    next to the extension module) get a py.typed."""
    names = {rel for rel, _ in files}
    extra: list[tuple[str, bytes | Path]] = []
    if kind == "mesh-io":
        stub = next((p for rel, p in files if rel == "mesh_io.pyi"), None)
        if stub is not None:
            extra.append(("mesh_io-stubs/__init__.pyi", stub))
    elif "mesh_proc/__init__.pyi" in names and "mesh_proc/py.typed" not in names:
        extra.append(("mesh_proc/py.typed", b""))
    return extra


def _record_entry(arcname: str, data: bytes) -> str:
    digest = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).rstrip(b"=").decode("ascii")
    return f"{arcname},sha256={digest},{len(data)}"


def _write_wheel_file(
    wheel_directory: str,
    root: Path,
    pyproject: dict,
    payload_files: list[tuple[str, bytes | Path]],
    editable: bool = False,
) -> str:
    proj = pyproject["project"]
    kind = _package(pyproject)
    dist = _normalize_dist_name(proj["name"])
    version = proj["version"]
    py_tag, abi_tag, plat_tag = _wheel_tags()
    tag = f"{py_tag}-{abi_tag}-{plat_tag}"

    wheel_name = f"{dist}-{version}-{tag}.whl"
    wheel_path = Path(wheel_directory) / wheel_name
    dist_info = f"{dist}-{version}.dist-info"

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

        meta = _dist_info_files(root, pyproject, tag, editable)
        meta += [(f"licenses/{p.relative_to(root).as_posix()}", p.read_bytes()) for p in _license_files(root, kind)]
        for name, data in meta:
            zf.writestr(f"{dist_info}/{name}", data)
            records.append(_record_entry(f"{dist_info}/{name}", data))

        record_arcname = f"{dist_info}/RECORD"
        records.append(f"{record_arcname},,")
        zf.writestr(record_arcname, ("\n".join(records) + "\n").encode("utf-8"))

    return wheel_name


def _dist_info_files(root: Path, pyproject: dict, tag: str, editable: bool) -> list[tuple[str, bytes]]:
    """METADATA, WHEEL, top_level.txt and entry_points.txt."""
    files = [
        ("METADATA", _format_metadata(root, pyproject, editable).encode("utf-8")),
        ("WHEEL", _format_wheel_file(tag).encode("utf-8")),
        ("top_level.txt", ("\n".join(TOP_LEVEL[_package(pyproject)]) + "\n").encode("utf-8")),
    ]
    if entry_points := _format_entry_points(pyproject):
        files.append(("entry_points.txt", entry_points.encode("utf-8")))
    return files


# ---------------------------------------------------------------------------
# PEP 517 / PEP 660 hooks
# ---------------------------------------------------------------------------


def get_requires_for_build_wheel(config_settings: dict | None = None) -> list[str]:
    # nanobind's stubgen (the .pyi stubs) needs typing_extensions before Python 3.11; the stubs of
    # mesh_viewer import the package, which imports numpy
    reqs = ["typing_extensions; python_version < '3.11'"]
    pyproject = _load_pyproject(Path.cwd().resolve())
    if _package(pyproject) == "mesh-tools" and _resolve_viewer(config_settings):
        reqs.append("numpy")
    return reqs


def get_requires_for_build_sdist(config_settings: dict | None = None) -> list[str]:
    return []


def get_requires_for_build_editable(config_settings: dict | None = None) -> list[str]:
    return get_requires_for_build_wheel(config_settings)


def _prepare_metadata(metadata_directory: str, editable: bool) -> str:
    root = Path.cwd().resolve()
    pyproject = _load_pyproject(root)
    proj = pyproject["project"]
    py_tag, abi_tag, plat_tag = _wheel_tags()
    dist_info = f"{_normalize_dist_name(proj['name'])}-{proj['version']}.dist-info"
    out = Path(metadata_directory) / dist_info
    out.mkdir(parents=True, exist_ok=True)
    for name, data in _dist_info_files(root, pyproject, f"{py_tag}-{abi_tag}-{plat_tag}", editable):
        (out / name).write_bytes(data)
    return dist_info


def prepare_metadata_for_build_wheel(metadata_directory: str, config_settings: dict | None = None) -> str:
    return _prepare_metadata(metadata_directory, editable=False)


def prepare_metadata_for_build_editable(metadata_directory: str, config_settings: dict | None = None) -> str:
    return _prepare_metadata(metadata_directory, editable=True)


def build_wheel(
    wheel_directory: str,
    config_settings: dict | None = None,
    metadata_directory: str | None = None,
) -> str:
    root = Path.cwd().resolve()
    pyproject = _load_pyproject(root)
    kind = _package(pyproject)
    out_dir = _build_extension(root, config_settings, kind)
    return _write_wheel_file(wheel_directory, root, pyproject, _payload(out_dir, kind))


def build_editable(
    wheel_directory: str,
    config_settings: dict | None = None,
    metadata_directory: str | None = None,
) -> str:
    # all modules (mesh_io included) from the build directory, whatever the package
    root = Path.cwd().resolve()
    pyproject = _load_pyproject(root)
    out_dir = _build_extension(root, config_settings, _package(pyproject), editable=True)
    pth_bytes = (str(out_dir.resolve()) + "\n").encode("utf-8")
    return _write_wheel_file(wheel_directory, root, pyproject, [("mesh_tools.pth", pth_bytes)], editable=True)


# What each sdist holds (relative to the repository root).
SDIST_FILES = {
    "mesh-io": [
        "nobcpp.hpp",
        "nobcpp.lock",
        "mesh_common/mesh_common_build.hpp",
        "mesh_io/mesh_io_build.hpp",
        "mesh_io/nobcpp.cpp",
        "mesh_io/README.md",
        "packaging/backend.py",
        "packaging/nobcpp.cpp",
        "LICENSE",
    ],
    "mesh-tools": [
        "pyproject.toml",
        "README.md",
        "mesh_proc/mesh_proc_build.hpp",
        "mesh_bem/mesh_bem_build.hpp",
        "mesh_bem/README.md",
        "mesh_viewer/mesh_viewer_build.hpp",
        "mesh_viewer/README.md",
        "res/IoskeleyMonoNerdFontMono-Regular.ttf",
    ],
}
SDIST_DIRS = {
    "mesh-io": ["mesh_common/src/core", "mesh_io/src/core", "mesh_io/src/python", "mesh_io/src/python_shared"],
    "mesh-tools": [
        "mesh_proc/src/core",
        "mesh_proc/src/python",
        "mesh_bem/src/mesh_bem",
        "mesh_bem/src/gpu",
        "mesh_bem/src/cli",
        "mesh_bem/src/python",
        "mesh_viewer/src",
        "mesh_viewer/third_party",
    ],
}


def _iter_sdist_files(root: Path, kind: str) -> list[Path]:
    """mesh-io: mesh_common and mesh_io; mesh-tools: everything (the pip install from the sdist builds
    mesh_io too, for the type stubs and editable installs)."""
    kinds = ["mesh-io"] if kind == "mesh-io" else ["mesh-io", "mesh-tools"]
    include_files = [f for k in kinds for f in SDIST_FILES[k]]
    include_dirs = [d for k in kinds for d in SDIST_DIRS[k]]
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
    files += _license_files(root, kind)
    return list(dict.fromkeys(files))


def _write_sdist(sdist_directory: str, root: Path, pyproject: dict, pyproject_text: str | None = None) -> str:
    proj = pyproject["project"]
    kind = _package(pyproject)
    prefix = f"{_normalize_dist_name(proj['name'])}-{proj['version']}"
    sdist_name = f"{prefix}.tar.gz"

    def add_bytes(tf: tarfile.TarFile, name: str, data: bytes) -> None:
        info = tarfile.TarInfo(name=f"{prefix}/{name}")
        info.size = len(data)
        info.mode = 0o644
        tf.addfile(info, io.BytesIO(data))

    with tarfile.open(Path(sdist_directory) / sdist_name, "w:gz") as tf:
        add_bytes(tf, "PKG-INFO", _format_metadata(root, pyproject).encode("utf-8"))
        if pyproject_text is not None:
            add_bytes(tf, "pyproject.toml", pyproject_text.encode("utf-8"))
        for path in _iter_sdist_files(root, kind):
            rel = path.relative_to(root).as_posix()
            tf.add(path, arcname=f"{prefix}/{rel}", recursive=False)
    return sdist_name


def build_sdist(sdist_directory: str, config_settings: dict | None = None) -> str:
    root = Path.cwd().resolve()
    pyproject = _load_pyproject(root)
    if _package(pyproject) == "mesh-io":  # building again from an extracted mesh-io sdist
        return _write_sdist(sdist_directory, root, pyproject, (root / "pyproject.toml").read_text(encoding="utf-8"))
    return _write_sdist(sdist_directory, root, pyproject)


def build_mesh_io_sdist(sdist_directory: str, root: Path | None = None) -> str:
    """The mesh-io sdist from the repository: its pyproject.toml is packaging/mesh_io.pyproject.toml
    with the version of the repository's pyproject.toml (both packages are released together)."""
    root = (root or Path.cwd()).resolve()
    version = _load_pyproject(root)["project"]["version"]
    text = (root / "packaging" / "mesh_io.pyproject.toml").read_text(encoding="utf-8")
    text = re.sub(r'(?m)^version = ".*"$', f'version = "{version}"', text, count=1)
    return _write_sdist(sdist_directory, root, tomllib.loads(text), text)


if __name__ == "__main__":
    # python packaging/backend.py sdist mesh-io <dir>
    if len(sys.argv) == 4 and sys.argv[1] == "sdist" and sys.argv[2] == "mesh-io":
        Path(sys.argv[3]).mkdir(parents=True, exist_ok=True)
        print(build_mesh_io_sdist(sys.argv[3]))
    else:
        sys.exit("usage: python packaging/backend.py sdist mesh-io <dir>")
