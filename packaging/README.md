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

The GitHub release also carries the standalone viewer for use without Python:
`mesh_viewer-windows-x64.zip` and `mesh_viewer-linux-x86_64.tar.gz` (executable, shaders, font,
licenses; unpack and run). `mesh_viewer.exe` carries the icon (drawn by
`mesh_viewer/assets/gen_icon.py`) and opens no console window when started from Explorer, but prints
to the terminal it is started from; the Linux archive has an `install.sh` that adds the viewer to the
application menu with its icon and to "Open with" for mesh files (`packaging/linux`;
`--uninstall` removes it). The Linux one is built in the manylinux_2_28 container like the wheels,
so it runs on any distro with glibc 2.28 or newer and a Vulkan driver. The Linux cross build for Windows (`./nobcpp release --win`, clang-cl + xwin +
Wine) stays a local option.

## Workflows

Three workflows start on events; four building blocks do the work, one per operating system and
task. Every build and every test runs once per commit: the C++ tests in CI, the packages in the
release.

| workflow | runs | jobs (as GitHub shows them) |
|---|---|---|
| `ci.yml` (CI) | every push to `main` and every pull request; pushes that only change docs (`*.md`, `docs/`, notebooks, `licenses/`) are skipped | `linux / build and test`, `windows / build and test` |
| `release.yml` (Release) | a `v*` tag; by hand or on `main` when the dependencies / build scripts change, as a dry run | `version`, `sdist`, `linux-wheels / …`, `windows-wheels / …`, `windows-viewer / build and test`, `linux-viewer / build`, `linux-viewer / start on other distros`, `publish-mesh-io`, `publish-mesh-tools`, `github-release` |
| `preview.yml` (Preview) | a push to a branch `preview/<name>` | `windows / build and test`, `linux / build`, `linux / start on other distros`: the viewer for both systems to try a branch, only as artifacts of the run (see [Test builds](#test-builds-of-a-branch)) |

| building block | what it does |
|---|---|
| `build-linux.yml` | Ubuntu 24.04, GCC 14: `./nobcpp release`, the C++ tests, the viewer test on lavapipe (images uploaded when it fails), the Python tests against the build |
| `build-windows.yml` | Windows, clang-cl with the runner's Visual Studio: the same C++ tests (the viewer's on lavapipe from mesa-dist-win) and the viewer zip; the release calls it with `viewer-only` (just the zip) |
| `wheels-linux.yml` | jobs `mesh-io`, `mesh-tools`: manylinux_2_28 x86_64 wheels built from the sdists with cibuildwheel; `test (Python 3.12 / 3.14)`: installed on a plain Ubuntu, all Python test suites |
| `wheels-windows.yml` | the same for Windows (AMD64) |
| `viewer-linux.yml` | the standalone Linux viewer, built in the manylinux_2_28 container; then started on Ubuntu 20.04 / 24.04, Debian 12, Rocky 8, Fedora and Arch (no missing library, `--help`) |

Shared Windows steps are the local actions `.github/actions/windows-toolchain` (Vulkan SDK, Visual
Studio's clang-cl, ninja) and `.github/actions/lavapipe-windows`. `build-*` can also be started
on their own from the Actions tab; `wheels-*` are only called by the release, `viewer-linux` by the release and previews.

Details:

- **Quick test suites:** the runners have 4 cores, so `mesh_bem_test --quick` and
  `pytest -m "not slow"` leave out the long solves (`SLOW_TEST`, `@pytest.mark.slow`). Run the full
  suites locally before a release.
- **Rendering:** the viewer tests need a Vulkan driver; CI uses lavapipe (Mesa's CPU driver) on
  Linux and Windows.
- **One wheel per package and platform:** the stable ABI (`cp312-abi3`) runs on every CPython from
  3.12 on, so the wheels are tested on the lowest and the newest version only.
- **Wheels from the sdists:** proves the sdists are complete. auditwheel (Linux) and delvewheel
  (Windows) bundle the C++ / OpenMP runtimes and leave the Vulkan loader to the system. mesh_bem
  without GPU offload (GPU users build from the sdist:
  `MESH_TOOLS_GPU=cuda pip install --no-binary mesh-tools mesh-tools`).
- **Caches:** the fetched and built dependencies (HDF5, netCDF, SEACAS, SDL, ...) per job, keyed on
  `nobcpp.lock`, `nobcpp.hpp`, the `*_build.hpp` and (manylinux) `packaging/manylinux_before_all.sh`;
  with a changed key a job starts from the closest older cache (nobcpp rebuilds only what changed).
  GitHub scopes caches to the branch or tag that saved them, and a tag run can only read its own
  and `main`'s. So a push to `main` that changes one of these files also runs the release as a dry
  run, which saves the caches on `main` for the next tags. After deleting caches, start a dry run
  by hand on `main` (`gh workflow run release.yml --ref main`). The repository has 10 GB of cache;
  above that GitHub evicts the least recently used.

## Test builds of a branch

To try a branch on other machines without a release or pre-release:

```sh
git push origin my-branch:preview/my-branch       # builds the viewer for Linux and Windows
git push origin --delete preview/my-branch        # when done
```

The files are under *Actions > Preview > (the run) > Artifacts* for 90 days, or
`gh run download <run id>`. No tag, no version, nothing on PyPI or the Releases page; ordinary pushes to
other branches build nothing.

## Making a release

Where a release goes depends on its version (`[project] version` in `pyproject.toml`; mesh-io gets
the same):

| version / tag | uploads to | GitHub release |
|---|---|---|
| `0.0.0.3` / `v0.0.0.3` (four parts): a trial release | TestPyPI | yes, marked as pre-release |
| `0.2.0` / `v0.2.0` (three parts): a release | PyPI | yes |
| started by hand (*Actions > Release > Run workflow*) | nothing, or TestPyPI with *Upload to TestPyPI* | no |

Until the first real release (0.0.1), trial releases count up the fourth part: 0.0.0.0, 0.0.0.1, ...
A version can be uploaded only once per index (also when an attempt failed halfway): the next try
needs the next number.

1. Set the version, commit, push, and wait for CI to be green.
2. Optional, after changes to packaging or the workflows: a run by hand (a dry run).
3. Tag and push the tag:

   ```sh
   git tag v0.0.0.1          # trial: TestPyPI + pre-release
   git push origin v0.0.0.1
   ```

The release workflow then builds and tests the sdists and wheels, uploads them and creates the
GitHub release (all files, generated release notes). A tag that does not match the version in
`pyproject.toml` stops it in the first job.

## One-time setup

PyPI uploads use trusted publishing: PyPI trusts this repository's release workflow, no API
token is stored anywhere.

1. Accounts on pypi.org and test.pypi.org (2FA required).
2. For each project name (`mesh-tools`, `mesh-io`) and on both sites: *Your account > Publishing >
   Add a new pending publisher* (works before the project exists):
   - PyPI project name: `mesh-tools` (then again for `mesh-io`)
   - Owner: `FelixKimmerle`, repository: `mesh_tools`
   - Workflow name: `release.yml` (the upload jobs are in it; the building blocks only build)
   - Environment name: one per project, because PyPI accepts a pending publisher (repository,
     workflow, environment) for one project name only:

     | project | pypi.org | test.pypi.org |
     |---|---|---|
     | `mesh-tools` | `pypi-mesh-tools` | `testpypi-mesh-tools` |
     | `mesh-io` | `pypi-mesh-io` | `testpypi-mesh-io` |

     (Once the projects exist the publishers are ordinary trusted publishers.)
3. On GitHub: *Settings > Environments*: create `pypi-mesh-io`, `pypi-mesh-tools`,
   `testpypi-mesh-io` and `testpypi-mesh-tools` (a job also creates its environment on first use);
   for the `pypi-*` ones optionally *Required reviewers* (yourself), so every upload waits for a
   click (two per release).

## Licenses

`licenses/` holds the license texts of everything linked into the binaries (see
`licenses/README.md`); they go into every wheel (`*.dist-info/licenses/`) and the Windows zip.
The project is MIT licensed (`LICENSE`, `license = "MIT"` in both pyproject files).

## Not yet

- macOS (not supported: no device to test on; the viewer would need MoltenVK), Linux aarch64
