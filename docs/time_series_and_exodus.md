# Time Series & Exodus II Design (mesh_io + mesh_viewer)

## 1. Core Data Model (`mesh_io/src/core/time_series.hpp`)

Transient and frequency-swept simulations share a **fixed mesh** (points + cell blocks + topology) while only field values vary from step to step. Duplicating `Mesh` per time step wastes RAM, disk I/O, and GPU rebuild time.

`mesh_io` separates geometry from per-step field data:

```cpp
struct TimeStep
{
    double time = 0.0;
    std::unordered_map<std::string, Field> point_data;
    // Indexed identically to Mesh::cell_blocks (no duplicated connectivity)
    std::vector<std::unordered_map<std::string, Field>> cell_data;
    // Whole-mesh / global variables at this timestamp (Exodus global vars)
    std::unordered_map<std::string, Field> field_data;
};

template <typename T_INDEX = Dynamic, typename T_COORDS = Dynamic>
class TimeSeries
{
  public:
    Mesh<T_INDEX, T_COORDS> mesh; // Stored ONCE
    std::vector<TimeStep> steps;  // Varying data only
    void apply_step(size_t index); // Updates mesh fields in-place
};
```

For large files (hundreds of time steps or millions of nodes), `mesh_io` also provides **streaming and O(1) random-access I/O**:

- `io::TimeSeriesReader` (`open_time_series_reader(path, args)`):
  - Reads points, cell blocks, variable metadata, truth table, and all timestamps **once** on open.
  - `read_step(k)` seeks directly to step `k` in Exodus II / NetCDF without loading other steps.
- `io::TimeSeriesWriter` (`open_time_series_writer(path, args)`):
  - `write_mesh(mesh)` writes geometry and element blocks **once**.
  - `write_step(step)` defines the Exodus variable schema and element truth table on step 0, then appends each step directly to disk.

## 2. Exodus II Format (`mesh_io/src/core/formats/io_exodus.cpp`)

Built directly on Sandia's official **SEACAS Exodus II** C library (`sandialabs/seacas`, fetched and built as a static library via `nobcpp`'s `b.cmake()` / CMake `FetchContent`) linked against system NetCDF-C.

- **Node order**: converted via `to_vtk_order()` / `from_vtk_order()` between `mesh_io`'s internal prism order and Exodus II's cyclic order (`QUAD4`, `PYRAMID`, `HEX8`), with 1-based Exodus indexing.
- **Multi-component fields**: 3-component vectors map to `<name>X`/`<name>Y`/`<name>Z` (automatically grouped back into 3D vectors by VTK/ParaView, `nschloe/meshio`, and `mesh_io`). Other multi-component fields map to `<name>_0`..`<name>_{k-1}`.
- **Complex fields**: split into `<name>_real` / `<name>_imag` on write and merged back when `merge_complex=true` (or via `merge_complex()`).
- **Per-block cell data**: mapped 1:1 to Exodus II's element variable **truth table**, so fields defined on only a subset of blocks do not allocate or fabricate data on other blocks.
- **Global variables**: mapped to `TimeStep::field_data` (one scalar per global variable at each timestep).
- **Compression**: NetCDF-4 files (`EX_NETCDF4`) support optional per-variable zlib compression + byte shuffle via `compression_level=1..9` (or `compress=true`).
- **Python symbol isolation**: on Linux, the `mesh_io` Python extension links with `-Wl,--exclude-libs,ALL` so statically linked `zlib` and `SEACASExodus` never collide with system `zlib-ng` or VTK's `libvtkexodusII` when both are imported in the same Python process.

## 3. Incorporating Time Series into `mesh_viewer`

`mesh_viewer`'s rendering pipeline is already split between **geometry/topology** (expensive, built once) and **per-vertex / per-cell scalars** (cheap GPU buffer updates). That makes time-series playback fast without duplicating meshes:

### What stays untouched across time steps
- `SceneObject::mesh->points` and `cell_blocks[*].connectivity`
- `SceneObject::boundary` (`MeshGeometry` CPU + `GpuMesh` vertex/index/edge/node buffers)
- `SceneObject::cells` (`PerCellGeometry` CPU + `GpuCells` vertex-pulling buffers + BVH)
- `SceneObject::topology` (`proc::MeshTopology`) and `face_ids` (ID labels)
- `selected_cells` / `selected_blocks` highlight geometry

### What changes on a time-step switch (`step = k`)
1. **Attach a time-series handle to `SceneObject`**:
   ```cpp
   struct TimeSeriesState
   {
       std::shared_ptr<io::TimeSeriesReader> reader;
       std::vector<double> times;
       size_t current_step = 0;
       bool playing = false;
       bool loop = true;
       float playback_fps = 15.0f;
       double accumulator = 0.0;
       // Small LRU cache (e.g. 16-32 steps) so scrubbing / looping avoids disk I/O
       std::unordered_map<size_t, io::TimeStep> cache;
   };
   std::optional<TimeSeriesState> time_series;
   ```
2. **Loading in `mesh_loader.cpp`**:
   - When `TimeSeriesRegistry::readers().contains(ext)` (currently `.e`, `.exo`, `.ex2`, `.g`, `.gen`, `.exodus`; later `.pvd` / `.xdmf`), open via `io::open_time_series_reader(path, {{"skip_unsupported_cells", true}})`.
   - If `reader->num_steps() > 1`, construct the `SceneObject` from `reader->mesh()` with step 0 applied, and store `TimeSeriesState` on the object (single-step files continue through the existing static path with zero overhead).
3. **Fast step switching (`Scene::set_time_step(ObjectId, size_t step)`)**:
   - Look up `step` in `time_series->cache` (on miss, call `reader->read_step(step)` — optionally asynchronously on a background thread for very large meshes).
   - Swap `point_data`, per-block `cell_data`, and `field_data` into a mutable copy of `SceneObject::mesh` (or split `SceneObject` into `const MeshGeometryPart` + `ActiveFields` so `points` and `connectivity` aren't even copied when swapping steps!).
   - Invalidate ONLY scalar caches:
     - `boundary.scalars_for.reset()` -> `Scene::update()` recomputes `vertex_scalars()` and calls `boundary.gpu->set_scalars(ctx, scalars)` (single small float buffer upload!).
     - `cells.scalars_for.reset()` -> `Scene::update()` recomputes `mesh_scalars()` and updates `cells.gpu` scalars.
     - Bump `obj.version` so downstream pipeline filters (e.g. Glyphs, Gradient) re-evaluate on the new step's fields while keeping `reusable_cells` intact.
   - Respect a **"Lock color range"** toggle in `ColorBy`: locked keeps a constant color scale during animation (essential for comparing amplitudes across time); unlocked rescales per step.
4. **UI integration**:
   - **Timeline transport bar** (shown in the toolbar or bottom dock whenever any `SceneObject` has `time_series`): Play/Pause (`Space`), Step Back/Forward (`[` / `]`), Loop toggle, FPS selector, and a step slider displaying `Step k+1 / N  (t = ...)`.
   - **Global variable time-history plots** (`ui/field_data_plot.cpp`): because `TimeStep::field_data` stores Exodus global variables, `FieldDataPlot` can plot any global variable directly against `times` across the full simulation.
   - **Future `.pvd` support**: implementing a `PvdTimeSeriesReader : public io::TimeSeriesReader` in `mesh_io` (reading geometry from step 0's `.vtu` and fields from step `k`'s `.vtu`) immediately gives `mesh_viewer` `.pvd` animation through the exact same `TimeSeriesState` path!
