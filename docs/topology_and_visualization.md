# Topology of a mesh, and showing it

Draft for discussion: the vocabulary, what `proc::MeshTopology` already gives,
what is missing for cohomology (paths / cuts), and how mesh_proc, a Python
viewer API and mesh_viewer could share "sets of entities" so every topological
result can be seen, colored and toggled. See also
[mesh_proc_boundary.md](mesh_proc_boundary.md).

## Vocabulary

A volume mesh is a **cell complex**: a set of cells of dimension 0 to 3, glued
along their boundaries.

| dim | name in math | names in FE / VTK | in a tet mesh |
|---|---|---|---|
| 0 | 0-cells, vertices | nodes, points | the points |
| 1 | 1-cells | edges | 6 per tet, shared |
| 2 | 2-cells | faces | 4 per tet, shared by 1 or 2 tets |
| 3 | 3-cells | cells, elements, volumes | the tets |

- **Incidence / boundary operator** `∂k`: which (k-1)-cells bound a k-cell
  (nodes of an edge, edges of a face, faces of a tet), with a **sign** saying
  whether their orientations agree. As matrices: `D0` (edges × nodes),
  `D1` (faces × edges), `D2` (cells × faces), with `D1·D0 = 0` and `D2·D1 = 0`.
  These are the discrete grad, curl and div (the coboundaries `d0, d1, d2`).
- **Cofaces / upward adjacency:** the edges at a node, the faces at an edge, the
  cells at a face (the transposes).
- **Boundary** `∂M` (the "skin"): the faces with exactly one cell, plus their
  edges and nodes (its **closure**). It is a triangle surface mesh. **Interior**
  is everything else. The **convex hull** is a different, purely geometric thing
  (the tight convex wrapper of the points) and plays no role here.
- **Closure** of a set: the set plus all lower-dimensional cells on its boundary.
  **Star** of a cell: everything containing it (the cells around a node).
  **Link**: the boundary of the star. **k-skeleton**: all cells of dimension ≤ k
  (the 1-skeleton is the graph of nodes and edges).
- **Chains / cochains:** values on k-cells (a set of edges with ±1 is a 1-chain,
  i.e. a path; a value per edge is a 1-cochain, i.e. a discrete 1-form).
  Cohomology paths / cuts are such chains.
- **Euler characteristic** `χ = #nodes − #edges + #faces − #cells`, and the
  **Betti numbers**: b0 components, b1 independent loops (tunnels, handles), b2
  cavities. `χ = b0 − b1 + b2 − b3`.
- **Manifold:** around every boundary edge exactly two boundary faces, around
  every point a ball or half ball. Many results (e.g. `χ(∂M) = 2χ(M)`) only hold
  for manifolds.

## What `MeshTopology` gives today

Every node, edge, face and element gets a unique id (deterministic, parallel,
O(n)); entities that are elements of the file are "original", the others
"induced".

| Query | Available |
|---|---|
| element → faces, element → edges | yes (in local order, `face_loops()` / `edge_node_pairs()`) |
| face → nodes, face → edges, edge → nodes | yes |
| face → volume elements (1: boundary, 2: interior) | yes |
| original vs induced, element of the file for a face / edge / node | yes |
| element / face / edge by its nodes | yes (`find_face`, `find_edge`) |
| node → edges, edge → faces, node / edge → elements | **no** (transposes, cheap to add) |
| boundary / interior flags per dimension | **no** (from face → volumes, cheap) |
| orientation signs of the incidences | **no** |
| incidence matrices, Euler characteristic, manifold check | **no** |

### The two meshes

Computed with a scratch program on top of `MeshTopology`:

| | heart_coarse | heart | grid (3×3×3 hexes) |
|---|---|---|---|
| cells | 17,821 | 2,522,051 | 27 |
| faces: boundary / interior | 11,892 / 29,696 | 344,272 / 4,871,966 | 54 / 54 |
| edges: boundary / interior | 17,333 / 11,896 | 516,316 / 2,686,852 | 108 / 36 |
| nodes: boundary / interior | 5,468 / 2 | 172,028 / 336,947 | 56 / 8 |
| χ(volume) / χ(boundary) | 8 / 27 | −6 / −16 | 1 / 2 |
| non-manifold boundary edges (4 boundary faces) | 499 | 92 | 0 |

The grid is a ball: χ = 1, χ(∂) = 2. Both hearts are **not manifolds**: at some
edges two parts of the volume touch only along that edge (four boundary faces
meet there), so `χ(∂M) ≠ 2χ(M)` and shortcuts that assume a manifold give
nonsense (the coarse heart is also almost all boundary: 2 interior nodes). The
chain complex and its (co)homology are still well defined, computed from the
incidence matrices; but cohomology paths will run through these pinch edges,
and a "manifold check" that lists them belongs in the toolbox.

## What cohomology paths need (mesh_proc)

In order, each step useful on its own:

1. **Oriented incidences.** A canonical orientation per entity (edge: from the
   lower to the higher node id; face: its loop starting at the lowest node,
   direction chosen by the second-lowest neighbor; cell: its node order) and the
   sign of every incidence relative to it. Then `D0, D1, D2` as sparse matrices
   (CSR, Eigen sparse, and to Python as scipy-compatible arrays), with tests
   `D1·D0 = 0`, `D2·D1 = 0`.
2. **Upward adjacency** (transposes) and **boundary flags**, the boundary as a
   subcomplex (its own ids mapped to the volume's).
3. **Counts and checks:** χ, connected components, Betti numbers from ranks
   (over Z/2 first, which is enough for generators), a manifold check listing
   non-manifold edges / nodes.
4. **Generators:** a spanning tree of the 1-skeleton and a cotree on the dual
   graph (cells and faces) leave exactly b1 edges whose fundamental cycles are
   homology loops (tree-cotree). For H¹ / cuts (e.g. relative cohomology
   H¹(M, ∂M), "thick cuts" for eddy currents) the dual reduction gives face sets
   (cut surfaces) and edge cochains. Reference algorithms exist for tet meshes
   (Dłotko & Specogna; Gross & Kotiuga).

All of it is math only, and can be explicit first (vectors / matrices) and fast
later.

## A common currency: entity sets

Every one of these results is "some entities of one dimension, maybe with a
value or a sign": the boundary edges, a cohomology path (edges with ±1), a cut
(faces), the star of a node, the non-manifold edges, the cells of a selection.
Proposal: one small type in mesh_proc that everything produces and the viewers
consume.

```cpp
// proc: a set of entities of one dimension of a MeshTopology, optionally with
// one value per entity (a chain / cochain: ±1 for an oriented path, any value
// for a cochain).
struct EntitySet
{
    EntityKind kind;              // Node, Edge, Face, Element
    std::vector<uint32_t> ids;    // MeshTopology ids
    std::vector<double> values;   // empty, or one per id
    std::string name;             // "boundary edges", "H1 generator 3", ...
};
```

The viewer draws an entity set from the topology and the mesh (nodes as
sprites, edges as lines, faces as polygons, elements as their faces), with the
explode shrink applied to the faces / edges of their cells, colored by value
(sign) or a solid color, as a **layer** in the Scene panel that can be shown /
hidden, recolored and renamed. With layers like "interior nodes", "boundary
edges", "non-manifold edges", "star of node 4711", the topology becomes
something to look at, which is the point for teaching.

## How Python, mesh_proc and the viewers connect

```
          mesh_io  (data, files)            Python: mesh_io
             |
          mesh_proc (math: topology, entity sets, incidence matrices)
             |                              Python: mesh_proc (to be bound)
    +--------+---------+
    |                  |
 viewer core:  scene, renderer, layers (EntitySet), picking
    |                  |
 mesh_viewer app    Python: mesh_view.show(mesh, layers=[...])
 (glass cockpit UI)          (pyvista-like: one call, a window or a screenshot)
```

Recommendation, in this order:

1. **Bind mesh_proc to Python** (nanobind, like mesh_io): topology, entity sets,
   incidence matrices as numpy / scipy arrays. Useful on its own for tests and
   experiments in notebooks.
2. **Layers in mesh_viewer** for `EntitySet`, plus a file format for them (a
   small JSON or a VTU field per dimension) so Python can write a scene and the
   app opens it: `mesh_view.show()` can start with "write files, launch
   mesh_viewer". No shared process, works today.
3. **Split the viewer into a library and the app** once the scene / layer API
   settles, then a real Python module (`mesh_view`) with an embedded window and
   offscreen screenshots (tests, notebooks, documentation images).

Step 2 is what gives "see every topological object in its own color and toggle
it" quickly; step 3 is the pyvista-like experience.
