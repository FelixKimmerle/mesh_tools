# Third-party licenses

mesh_tools links these libraries statically into its executables and Python modules (or
includes their sources), so their license texts ship with every binary distribution (wheels,
the viewer executable). Versions: [nobcpp.lock](../nobcpp.lock).

| Component | Used by | License | Text |
|---|---|---|---|
| pugixml 1.16 (in `mesh_io/src/core`) | mesh_io | MIT | [pugixml.txt](pugixml.txt) |
| base64 2.rc.09, René Nyffenegger (in `mesh_io/src/core`) | mesh_io | zlib-style | [base64.txt](base64.txt) |
| zlib 1.3.1 | mesh_io | Zlib | [zlib.txt](zlib.txt) |
| HDF5 1.14.6 | mesh_io (Exodus II) | BSD-3-Clause-style (HDF5) | [hdf5.txt](hdf5.txt) |
| netCDF-c 4.9.3 | mesh_io (Exodus II) | BSD-3-Clause | [netcdf-c.txt](netcdf-c.txt) |
| SEACAS Exodus II | mesh_io (Exodus II) | BSD-3-Clause | [seacas-exodus.txt](seacas-exodus.txt) |
| nanobind 2.5.0 | Python modules | BSD-3-Clause | [nanobind.txt](nanobind.txt) |
| robin-map (in nanobind) | Python modules | MIT | [robin-map.txt](robin-map.txt) |
| Eigen 5.0.1 (header only, unmodified; source: https://gitlab.com/libeigen/eigen) | mesh_proc, mesh_bem, mesh_viewer | MPL-2.0 | [eigen-MPL2.txt](eigen-MPL2.txt) |
| SDL 3.2.0 | mesh_viewer | Zlib | [SDL3.txt](SDL3.txt) |
| Dear ImGui (docking) | mesh_viewer | MIT | [dear-imgui.txt](dear-imgui.txt) |
| ImPlot | mesh_viewer | MIT | [implot.txt](implot.txt) |
| ImGuiFileDialog 0.6.8 | mesh_viewer | MIT | [imguifiledialog.txt](imguifiledialog.txt) |
| Ioskeley Mono Nerd Font (`res/`) | mesh_viewer | SIL OFL 1.1 | [ioskeley-mono-OFL.txt](ioskeley-mono-OFL.txt) |

The id labels used a 5x7 pixel font (Nothing Font 5x7, FontStruct EULA) until December 2026; its
license forbids redistribution, so it was removed and the labels use Ioskeley Mono. It is still
in the git history before that. A replacement pixel font needs a license like the OFL.

Linux wheels also bundle the GCC OpenMP runtime (`libgomp`, GPL-3.0 with the GCC Runtime
Library Exception) through auditwheel.

Updating a dependency in `nobcpp.lock`: copy its license file again from
`build/nob/_deps/src/<name>-*/`.
