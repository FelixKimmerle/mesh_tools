# Thingi10K harness

Runs `mesh_io` and `mesh_proc` over [Thingi10K](https://ten-thousand-models.appspot.com) (10,000 real-world
3D-printing surfaces) and checks the results against the dataset's own metadata. The dataset is not part of
the repository. Point the harness at a local copy that contains `Thingi10K/raw_meshes` and `Thingi10K/metadata`.

```sh
export PYTHONPATH=build/nob/release/python THINGI10K_ROOT=/path/to/thingi10k
python tests/thingi10k/run.py                    # small tier
python tests/thingi10k/run.py --tier smoke -v    # 50 meshes, one line each
python tests/thingi10k/run.py --ids 68814 123787 # exactly these files
```

Each mesh runs in its own process with a timeout (`--timeout`, 120 s), so a crash or hang fails only that
mesh. `-j` sets the number of meshes processed in parallel (default 8). Results go to
`build/thingi10k/<tier>.jsonl`, one JSON object per mesh with every check's values and timings. The exit code
is 1 if any check failed unexpectedly.

## Tiers

The sample is seeded (`--seed`, 0), so a tier always runs the same meshes. `-n` and `--max-faces` override a
tier's sample size and face limit.

| tier | meshes | max faces | time (16 jobs) |
|------|--------|-----------|----------------|
| `smoke` | 50 | 20k | < 1 s |
| `small` (default) | 300 | 50k | ~6 s |
| `medium` | 2000 | 500k | ~1 min |
| `full` | all 9996 with metadata | – | not tried yet |
| `known` | the meshes in `known_failures.json` | – | |

## Checks

`--checks` selects a subset (default all).

- **read**: `mesh_io.read` succeeds. Vertex and face counts match `geometry_data.csv`.
  - Thingi10K keeps the polygons of files with one face size (an all-quad OBJ counts quads) and triangulates
    files with mixed sizes.
  - mesh_io keeps quads and triangulates larger polygons.
  - Either count is accepted: polygons, or triangles + 2·quads.
- **topology**: `mesh_proc.surface_topology` gives the expected connected components, boundary edges,
  Euler characteristic and edge manifoldness. Thingi10K counts components of faces that share a *vertex*,
  while `mesh_proc` joins faces only across edges. The harness compares a vertex-connected count and records
  `mesh_proc`'s count as `edge_connected_components`. The two differ on non-vertex-manifold meshes.
- **cohomology** (connectivity only): `mesh_proc.surface_cohomology` runs on closed, edge-manifold, oriented
  surfaces with at most `--cohomology-max-faces` (100k) faces and genus `--cohomology-max-genus` (300; the
  dual cochains are dense, 2g × edges). The harness checks:
  - the genus against the per-component Euler characteristics;
  - that there are 2g generators;
  - `dual(generator_j) = δ_ij`;
  - that the dual cochains are closed (zero around every face).
- **classification** (geometry): `mesh_proc.classify_loops` on a cohomology that passed, up to genus
  `--classification-max-genus` (100; the linking matrix costs O(genus²) loop pairs). The harness checks that the
  current fields are closed, with period 1 on their own inside-bounding loop and 0 on the outside-bounding ones.

## Expected failures

`xfail` (expected failure) marks a failing check that doesn't fail the run. `xpass` marks a known failure
that now passes. A failing check is `xfail` when:

- **it is a known failure:** `known_failures.json` maps `check -> mesh id -> error`, and the check fails with
  exactly that error. The recorded error must be a prefix of the reason. A known mesh that fails differently
  (another exception, a wrong result, a crash) is a `fail`, shown with the error it was expected to have.
- **the mesh can't support the check:**
  - cohomology and classification on meshes that Thingi10K lists as not vertex-manifold (pinched vertices
    break the genus count);
  - classification on self-intersecting meshes (linking numbers need an embedded surface).

  Any failure is accepted here, except a crash or timeout of the process.

A known failure that passes is reported as `xpass`: remove it from the file. `--update-known` updates
`known_failures.json` from the current run:
- it records every unexpected failure, including known meshes that now fail differently;
- it removes the entries that now pass.

That turns the file into a ratchet: a run fails only if a mesh fails in a new way.

## Not covered yet

- The tetrahedral and hexahedral volume versions (`10k_tet`, `10k_hex`: the same 3200 ids in Medit `.mesh`
  format) need a Medit reader in `mesh_io`. Once it exists, volume checks can include:
  - the boundary surface against the raw mesh;
  - χ(∂M) = 2χ(M);
  - Betti numbers, once `mesh_proc` has volume topology.
- Vertex manifoldness and self-intersection counts are in the metadata but not checked yet.
- Offscreen `mesh_viewer` renders as a smoke test.
