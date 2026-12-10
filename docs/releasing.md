# Releasing

Two Python packages come from this repository, always with the same version:

| package | contents | built from |
|---|---|---|
| `mesh-io` | the `mesh_io` module (meshio drop-in), useful on its own | `packaging/mesh_io.pyproject.toml` (sdist: `python packaging/backend.py sdist mesh-io dist`) |
| `mesh-tools` | `mesh_proc`, `mesh_bem`, `mesh_viewer` and the `mesh-viewer` command; requires `mesh-io==<same version>` | `pyproject.toml` |

Two packages, not one wheel with everything: two packages may not ship the same module, so
`mesh-io` alone and an all-in-one `mesh-tools` with its own `mesh_io` could not be installed
together. Users still install one thing (`pip install mesh-tools`). The modules share
`mesh_io.Mesh` through nanobind: both wheels come from the same CI run (same nanobind,
compiler and source version), and the exact version pin keeps them together.

The GitHub release also carries `mesh_viewer-windows-x64.zip` (the viewer executable, shaders,
font and licenses), built natively on a Windows runner (`.github/workflows/windows.yml`:
clang-cl with the runner's Visual Studio libraries, the Vulkan SDK; runnable on its own from the
Actions tab). The Linux cross build (`./nobcpp release --win`, clang-cl + xwin + Wine) stays for
local use.

## CI (`.github/workflows/ci.yml`)

On every push to `main` and every pull request (Ubuntu 24.04, GCC 14):

- `./nobcpp release` and the quick test suites: the runner has 4 cores, so `mesh_bem_test --quick`
  and `pytest -m "not slow"` leave out the long solves (`SLOW_TEST`, `@pytest.mark.slow`; run
  the full suites locally, e.g. before a release). `mesh_viewer_test` renders on lavapipe, Mesa's
  CPU Vulkan driver; its images are uploaded when it fails.
- both sdists, wheels built from them, installed into a fresh venv and tested

- natively on Windows (windows.yml): the build with clang-cl, the C++ tests, the viewer's on
  lavapipe (mesa-dist-win), and the viewer zip

The Python rendering tests skip themselves without a Vulkan device; CI sets
`MESH_VIEWER_REQUIRE_VULKAN=1`, so a broken driver setup fails instead. Fetched dependencies
(`build/nob/_deps`) are cached per `nobcpp.lock` / build headers.

## Making a release

1. Set the version in `pyproject.toml` (`[project] version`), commit, push; CI green.
2. Tag and push the tag:

   ```sh
   git tag v0.2.0
   git push origin v0.2.0
   ```

`.github/workflows/release.yml` then:

1. checks that the tag is `v` + the version in `pyproject.toml`
2. builds both sdists
3. builds manylinux_2_28 x86_64 wheels (CPython 3.10 - 3.14) with cibuildwheel, from the sdists
   (proves they are complete), mesh-io first; auditwheel bundles libgomp (OpenMP) and leaves the
   Vulkan loader to the system; mesh_bem without GPU offload (GPU users: build from the sdist,
   `MESH_TOOLS_GPU=cuda pip install --no-binary mesh-tools mesh-tools`)
4. the same for Windows (AMD64): native wheels, delvewheel bundles the C++ / OpenMP runtimes (not
   the Vulkan loader)
5. installs the wheels on a plain Ubuntu (3.10, 3.12, 3.14) and Windows (3.10, 3.14) and runs all
   Python tests, the viewer's on lavapipe
6. builds `mesh_viewer.exe` natively on Windows (windows.yml) with the C++ tests
7. uploads sdists and wheels to PyPI, then creates the GitHub release with all files and
   generated release notes

*Actions > Release > Run workflow* runs it without a tag: everything but the uploads, or with
*Upload to TestPyPI* checked, to test.pypi.org.

## One-time setup

PyPI uploads use trusted publishing: PyPI trusts this repository's release workflow, no API
token is stored anywhere.

1. Accounts on pypi.org and test.pypi.org (2FA required).
2. For each project name (`mesh-tools`, `mesh-io`) and on both sites: *Your account > Publishing >
   Add a new pending publisher* (works before the project exists):
   - PyPI project name: `mesh-tools` (then again for `mesh-io`)
   - Owner: `FelixKimmerle`, repository: `mesh_tools`
   - Workflow name: `release.yml`
   - Environment name: `pypi` (on test.pypi.org: `testpypi`)
3. On GitHub: *Settings > Environments*: create `pypi` and `testpypi`; for `pypi` optionally
   *Required reviewers* (yourself), so every upload waits for a click.

## Licenses

`licenses/` holds the license texts of everything linked into the binaries (see
`licenses/README.md`); they go into every wheel (`*.dist-info/licenses/`) and the Windows zip.
The project is MIT licensed (`LICENSE`, `license = "MIT"` in both pyproject files).

## Not yet

- macOS (not supported: no device to test on; the viewer would need MoltenVK), Linux aarch64
- the stable Python ABI (one wheel for 3.12+ instead of one per version; nanobind supports it)
