# Performance

Profiling notes for `res/heart.vtu` (2.5M tets). Measured on a Ryzen 9 3950X
(32 threads) and an RX 9070 XT; CPU stages were also run with 4 threads to get
closer to laptop numbers. A fast GPU hides bottlenecks, so the numbers to watch
are GPU time per pass and memory, not FPS.

## How to measure

```bash
./nobcpp release run mesh_viewer -- --benchmark 300 --explode res/heart.vtu
```

`--benchmark <frames>` waits for loading to finish, orbits the camera for that
many frames, logs CPU time per frame phase and GPU time per render pass (mean,
p50, p95, max), then quits. GPU times come from `GpuTimer`
(`mesh_viewer/src/vulkan/gpu_timer.*`, timestamp queries without stalling).
Compare GPU time, not FPS: FPS can be capped by vsync or the compositor.

Add `--nodes`, or `--labels nodes,edges,faces --labels-everywhere --zoom 8`, to
test those paths. The per-cell geometry upload logs its time and size.

## Where the time goes

| Stage | Cost |
|---|---|
| Read the file | 160 ms |
| Outer surface + BVH | 250 ms (about 650 ms with 4 threads) |
| `build_topology` (id labels), 32 / 4 threads | 0.71 s / 2.05 s |
| Per-cell (exploded) geometry build | 242 ms (was 1.0 s) |
| Per-cell geometry upload | 19 ms, 77 MB (was 0.6 s, 2.5 GB) |
| Ray cast | 2–6 µs per ray |
| Normal view, GPU | 0.7 ms (surfaces 0.5, edges 0.17) |
| Exploded view, GPU | 4.3 ms p50 (surfaces 2.1, edges 2.2); was 6.0 ms (surfaces 3.8) |
| CPU per frame without labels | under 0.1 ms |
| Id labels per frame while the camera moves | 4.8–5.9 ms |
| Peak memory, heart loaded + exploded | 0.67 GB (was 4.4 GB) |

The exploded view is limited by vertex count, not by pixels: GPU time is the
same at 477×426 and 1277×989, and back-face culling changed nothing (tested and
reverted). With vertex pulling the surfaces got ~1.8x faster on the RX 9070 XT
(the shader reads ~80 MB of mesh instead of ~1.3 GB of vertices per frame); the
edges are unchanged. Expect a larger gain on bandwidth-limited laptop GPUs.

Slow frames: ~200-600 ms stalls in `vkAcquireNextImageKHR` (the fence wait is
0 ms), in steps of ~200 ms, during loading and once or so in each benchmark
run. GNOME / Wayland, FIFO present mode (Mailbox is not offered there). Most
likely the compositor throttling a window that is not really visible (the runs
were started by tools); to check on a visible window. Benchmark FPS here are
vsync-capped at 60; the GPU times are not affected. The benchmark now logs the
slowest frame and its phases.

MSAA: 4x, fixed (`RenderTarget`). Cost on the RX 9070 XT: 0.49 -> 0.68 ms in the
normal view, nothing measurable in the exploded view (vertex-bound). On laptop
GPUs it costs bandwidth (4 color + depth samples per pixel); a setting (1 / 2 / 4)
is worth adding when testing there.

## Build times (Ryzen 9 3950X, 32 threads)

| | time |
|---|---|
| clean build, release (dependencies cached) | 36 s (was 2m07s) |
| edit one viewer .cpp | ~11 s |
| edit a viewer header (24 files) | ~15 s |
| edit `mesh_types.hpp` (47 files) | ~19 s |
| edit a shader | 0.3 s |

The clean build waited 2 minutes for one file: ImPlot instantiates every plot
function for 10 numeric types, `implot_items.cpp` alone took 2m07s at -O3.
Limited to float / double (`IMPLOT_CUSTOM_NUMERIC_TYPES`, both builds).

One viewer file takes ~10 s (`scene.cpp`: 3.5 s parsing 250k lines of headers,
mostly Eigen and the standard library; ~4 s -O2; ~3 s debug info). A
precompiled header (std + Eigen) would save ~3 s per file.

## Already fixed

| What | Before | After |
|---|---|---|
| `build_topology`, 32 / 4 threads | 6.6 s / 3.7 s | 0.71 s / 2.05 s |
| Id labels per frame, exploded | 24.5 ms | 5.7 ms |
| Id labels per frame, whole view / lens | 8.4 / 6.9 ms | 4.4 / 5.1 ms |
| Per-cell geometry build | 921 ms | 774 ms |

- **Topology:** every face and edge candidate called `sub_elements()`, which
  takes a global mutex and searches a `std::map`. With 32 threads this lock
  contention was almost all of the time. The lookup now happens once per block.
  Face adjacency is parallel (273 → 63 ms at 32 threads, 192 ms at 4). The
  output was checked bit-identical by hash on heart, heart_coarse and a
  mixed-element file.
- **Labels:** the ~2,500 BVH rays per frame now run in parallel; results keep
  their order. The remaining ~4.5 ms is the single-threaded candidate stage
  (hash map, small allocations per face).
- **Per-cell build:** the mean edge length was a serial `std::hypot` loop over
  15M edges; now parallel with `sqrt`.
- **Tried and reverted:** a parallel scatter for outer-surface bucketing. Faster
  on 32 threads, slower on 4.

## Done: the exploded (per-cell) geometry by vertex pulling

It used to be 10M triangles, 15M lines and 30M copies of 40-byte vertices:
2.7 GB RAM, 2.5 GB VRAM, 1.1 s to build, a 0.6 s main-thread freeze for the
upload, ~1.3 GB of vertex data read by the GPU per frame.

Now nothing is stored per face (`PerCellGeometry` + `GpuCells`, see the
mesh_viewer README "Exploded view" and [mesh_proc_boundary.md](mesh_proc_boundary.md)):

| heart.vtu, exploded | before | after |
|---|---|---|
| build (background) | 1034 ms | 242 ms |
| upload (main thread) | 579 ms | 19 ms |
| GPU memory | 2542 MB | 77 MB |
| peak process memory | 4.4 GB | 0.67 GB |
| GPU per frame, p50 | 5.95 ms | 4.31 ms |
| surfaces / edges, p50 | 3.78 / 2.17 ms | 2.12 / 2.16 ms |

Same image as before (pixel diffs only at a few line ends, where an edge is now
drawn in the other direction), same ray hits / faces / topology ids (compared
on every test mesh), no validation errors. It stays eager, as decided: built
right after the import, ready when the view is switched on.

Constraints that still hold: no lazy build on first use, no decimated stand-in.

### Next for the exploded view

- ~~Edges are half of the GPU time~~: edges shorter than *Hide edges below*
  (default 4 px) fade out and are clipped away whole. Edges of 1-3 px already
  cover the surface, so a 1 px limit hardly helps; 4 px keeps the zoomed-out
  surface readable and cuts the exploded edge pass from 2.5 to 1.1 ms. Off
  while the surface is hidden (wireframe).
- Every cell draws all its faces; interior faces between two cells hidden behind
  others are still rasterized. Occlusion culling per cell block would cut that.
- Storage buffers must fit `maxStorageBufferRange` (128 MB on some Intel
  drivers, ~8M tets); split buffers if larger meshes are needed there.

## Other open items

- **Redraw only when something changes.** The app renders every frame even when
  idle, uncapped when the display allows it. That drains a laptop battery and
  makes it throttle. Waiting for events while idle is fairly easy.
- **Outer-surface extraction** scales with cores (~650 ms at 4 threads). Compact
  32-bit keys and not rebuilding faces would help.
- **Label candidate stage** (~4.5 ms, single-threaded): fewer allocations, a
  flat hash map.
- Re-run `--benchmark` on the weaker laptop.
