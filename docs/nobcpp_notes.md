# Notes for nobcpp

Things found while building mesh_tools (including mesh_bem's CUDA / HIP code and the Windows
cross build) that nobcpp could do better. Each has the workaround used here. Newest first.

## Job count of CMake dependencies

`Dependencies::build_cmake_dep` gets `total_jobs / (number of CMake deps still to build)`
(`nobcpp.hpp`, `per_dep_jobs`). Dependencies that depend on each other build one after another,
each with that share: on a 4-core machine zlib -> HDF5 -> netCDF -> SEACAS all ran with `-j1`.
Simplest fix: pass the full `-jN` to every dependency (oversubscription only when independent
deps overlap, e.g. SDL3 next to the HDF5 chain); better: share one job budget (act as a GNU make
jobserver: `--jobserver-auth`, which recent Ninja also joins).

## nvcc is recognised by the last word of the compiler command

`compile_command` passes `-Xcompiler=-fPIC` instead of `-fPIC` when
`fs::path(lang.compiler.back()).stem() == "nvcc"`. With `.compiler = {nvcc, "-ccbin", g++}` the
last word is the host compiler, so nvcc got `-fPIC` and failed. Workaround (mesh_bem_build.hpp):
`-ccbin` goes into the language flags. Fix: look at the first word (after a launcher), or let
`add_language` declare the compiler family.

## `/MT` reaches lld-link

On the `--win` cross build the link lines contain `-MT` (from the compile flags), and lld-link
warns `ignoring unknown argument '-MT'` once per library. Harmless, but it is the bulk of the
warnings of a cross build.

## `add_sources(dir)` always makes `dir` a public include directory

Every library's source directory ends up on the include path of everything that links it
(`mesh_proc/src/core`, `mesh_bem/src/mesh_bem`, `mesh_bem/src/gpu`, ...). mesh_proc includes
`"core/..."` and mesh_bem has its own `core/` directory: no clash today, but one same-named file
would silently pick the wrong header. Suggestion: a private default (or a flag) for the
automatic include directory.

## One optimization level per target

ImPlot needed its own target to compile at `-O1` while ImGui stays at `-O3`. Per-file flags
(`add_source(path, {.opt = O1})`) would avoid such split targets.

## Output directory of a build with option tags

Options with `affects_build_dir` give directories like `release-gpu_cuda` / `release-no-exodus`.
The Python packaging backend cannot predict them, so `packaging/nobcpp.cpp` writes the output
directory into `build/nob/python_dir.txt`. A command such as `./nobcpp print-output-dir
[options]` (or a JSON summary of what was built where) would remove that.

## Windows cross compilation lives in the project

`nobcpp.cpp` of mesh_tools has ~200 lines for clang-cl + lld-link + xwin (toolchain file for
CMake deps, Wine wrapper for build-time generators, vulkan-1.lib from Wine's DLL, sysroot
discovery). Most of it is not project specific and would fit nobcpp as a `--win` / xwin
toolchain preset.

## Earlier notes (still open)

- `CXX` cannot carry flags: `CXX="clang++ -stdlib=libc++"` fails ("compiler '-stdlib=libc++' not
  found"); flags have to go into `b.flags`.
- No API to choose the default compiler from the build script (probe candidates, e.g.
  `b.default_compiler({"g++-15", "g++-14", "c++"}, probe_source)`).
- `b.add_language()` is global: a `.cu` language added by one module applies to every target.
