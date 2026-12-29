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
| OpenXR loader 1.1.60 | mesh_viewer | Apache-2.0 | [openxr.txt](openxr.txt) |
| JsonCpp (in the OpenXR loader) | mesh_viewer | MIT / public domain | [jsoncpp.txt](jsoncpp.txt) |
| Dear ImGui (docking) | mesh_viewer | MIT | [dear-imgui.txt](dear-imgui.txt) |
| ImPlot | mesh_viewer | MIT | [implot.txt](implot.txt) |
| ImGuiFileDialog 0.6.8 | mesh_viewer | MIT | [imguifiledialog.txt](imguifiledialog.txt) |
| stb_image 2.29 (in ImGuiFileDialog) | mesh_viewer | MIT | [stb_image.txt](stb_image.txt) |
| YuNet face detector, Shiqi Yu (in `mesh_viewer/src/tracking/models`; converted: weights as 16-bit floats in an own format) | mesh_viewer | MIT | [yunet.txt](yunet.txt) |
| MediaPipe Face Mesh network and canonical face model, The MediaPipe Authors (same file, converted the same way) | mesh_viewer | Apache-2.0 | [mediapipe.txt](mediapipe.txt) |
| Ioskeley Mono Nerd Font (`res/`) | mesh_viewer | SIL OFL 1.1 | [ioskeley-mono-OFL.txt](ioskeley-mono-OFL.txt) |

Heart in `res/` (not in the binary distributions):

- `heart.vtu`: `result_mesh_init_final.vtu` of the [Geodesic-BP Dataset](https://zenodo.org/records/8027712)
  (doi:10.5281/zenodo.8027712) by Thomas Grandits, Jan Verhülsdonk, Gundolf Haase, Alexander Effland and Simone Pezzuto,
  [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)
- `heart_coarse.vtu`: our own coarser remeshing of it; `heart_wave.exo`: this mesh with a field of our own

Map data in `res/`, made by [parallax_scenes.py](../examples/parallax_scenes.py) (not in the binary distributions):

- `everest.vtu`, `stuttgart.vtu`: terrain from [Terrain Tiles](https://registry.opendata.aws/terrain-tiles/) (SRTM,
  EU-DEM and others, [attribution](https://github.com/tilezen/joerd/blob/master/docs/attribution.md))
- `stuttgart.vtu`: buildings © OpenStreetMap contributors, [ODbL](https://www.openstreetmap.org/copyright)

Linux wheels also bundle the GCC OpenMP runtime (`libgomp`, GPL-3.0 with the GCC Runtime
Library Exception) through auditwheel.

Updating a dependency in `nobcpp.lock`: copy its license file again from
`build/nob/_deps/src/<name>-*/`.
