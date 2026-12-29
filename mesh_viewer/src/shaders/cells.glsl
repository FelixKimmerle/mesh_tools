// Vertex pulling for the exploded view (render/gpu_cells.hpp): every face triangle,
// edge and node of every cell is derived from gl_VertexIndex and the mesh in storage
// buffers. gl_VertexIndex counts from the first cell of its block, the block index is gl_InstanceIndex.
// Cells are drawn in an order of their own (neighbors together, to leave out what does not show):
// `cell` is the place in this order, cell_id() the cell of the mesh.
//
// Include after `#define CELL_SET <descriptor set index>`.

#include "to_picture.glsl"

// Must match GpuBlock in render/gpu_cells.cpp.
struct Block
{
    uint first_connectivity;
    uint nodes_per_cell;
    uint first_cell;         // global index of the block's first cell (centers, cell scalars)
    uint first_face;         // face id of the block's first face (picking)
    uint faces_per_cell;
    uint triangles_per_cell;
    uint edges_per_cell;
    uint table_offset;       // triangles_per_cell triangle entries, then edges_per_cell edge entries
    uint scalar_mode;        // 0 none, 1 per node, 2 per cell
    uint is_volume;          // 1: volume cells (closed: their faces have an outside), 0: surface cells
    uint pad0, pad1;
};

layout(std430, set = CELL_SET, binding = 0) readonly buffer Positions { float positions[]; };   // 3 per node
layout(std430, set = CELL_SET, binding = 1) readonly buffer Connectivity { uint connectivity[]; };
layout(std430, set = CELL_SET, binding = 2) readonly buffer Centers { float centers[]; };       // 3 per cell
layout(std430, set = CELL_SET, binding = 3) readonly buffer Blocks { Block blocks[]; };
layout(std430, set = CELL_SET, binding = 4) readonly buffer Tables { uint tables[]; };
layout(std430, set = CELL_SET, binding = 5) readonly buffer Scalars { float scalars[]; };
layout(std430, set = CELL_SET, binding = 6) readonly buffer CellIds { uint cell_ids[]; };

vec3 node_position(uint node)
{
    return vec3(positions[3u * node], positions[3u * node + 1u], positions[3u * node + 2u]);
}

vec3 cell_center(uint global_cell)
{
    return vec3(centers[3u * global_cell], centers[3u * global_cell + 1u], centers[3u * global_cell + 2u]);
}

// Exploded view: shrink the cell towards its center (1 = no shrink).
vec3 shrink_to(vec3 p, vec3 center, float shrink)
{
    return center + (p - center) * shrink;
}

uint cell_node(Block b, uint cell, uint local)
{
    return connectivity[b.first_connectivity + cell * b.nodes_per_cell + local];
}

// The cell's number within the block.
uint cell_id(Block b, uint cell)
{
    return cell_ids[b.first_cell + cell];
}

// No value: NaN, mapped to the color map's NaN color like missing values of the boundary.
float cell_scalar(Block b, uint cell, uint node)
{
    if (b.scalar_mode == 1u)
        return scalars[node];
    if (b.scalar_mode == 2u)
        return scalars[b.first_cell + cell_id(b, cell)];
    return uintBitsToFloat(0x7fc00000u);
}

struct CellVertex
{
    uint cell;       // place in the order of the block
    uint node;       // mesh node id
    vec3 position;   // model space, not shrunk
    vec3 center;     // cell center
    vec3 other;      // edges: position of the other end (not shrunk)
    uint face;       // triangles: face id (picking)
    uvec3 triangle;  // triangles: local nodes of the triangle
};

// Local nodes (0..15) of the triangle in table entry `entry`: a triangle face, or one half
// of a quad face, split like proc::triangulate_loop (quad_split_at_02) so the CPU ray tests
// agree. Reads the positions of quads only.
uvec3 triangle_locals(Block b, uint cell, uint entry)
{
    uint l[4] = uint[4](entry & 15u, (entry >> 4) & 15u, (entry >> 8) & 15u, (entry >> 12) & 15u);
    if (l[3] == 15u)
        return uvec3(l[0], l[1], l[2]);
    vec3 p[4];
    for (int k = 0; k < 4; ++k)
        p[k] = node_position(cell_node(b, cell, l[k]));
    vec3 d02 = p[2] - p[0], d13 = p[3] - p[1];
    bool split02 = dot(d02, d02) <= dot(d13, d13);
    bool second = ((entry >> 16) & 1u) != 0u;
    uvec3 tri = split02 ? (second ? uvec3(0u, 2u, 3u) : uvec3(0u, 1u, 2u))
                        : (second ? uvec3(1u, 2u, 3u) : uvec3(0u, 1u, 3u));
    return uvec3(l[tri.x], l[tri.y], l[tri.z]);
}

// Vertex `vertex` of the block's triangle list: cell, triangle slot, corner. Reads only the
// corner's node for triangle faces.
CellVertex triangle_vertex(Block b, uint vertex)
{
    uint per_cell = 3u * b.triangles_per_cell;
    uint cell = vertex / per_cell;
    uint r = vertex - cell * per_cell;
    uint slot = r / 3u;
    uint corner = r - slot * 3u;
    uint entry = tables[b.table_offset + slot];

    CellVertex v;
    v.cell = cell;
    v.triangle = triangle_locals(b, cell, entry);
    v.node = cell_node(b, cell, v.triangle[corner]);
    v.position = node_position(v.node);
    v.center = cell_center(b.first_cell + cell);
    v.other = v.position;
    v.face = b.first_face + cell_id(b, cell) * b.faces_per_cell + (entry >> 24);
    return v;
}

// True if the triangle `v` belongs to faces away from the camera, so it can be dropped
// (cull_triangle). Cells are convex: a face is seen from outside only, so seen from the camera
// its winding is the opposite of its winding seen from the cell center. Works whatever the
// orientation of the cell (inverted cells included) and gives the same answer in all three
// vertices of a triangle (same inputs, same arithmetic). Not for triangles crossing the eye plane.
// Surface cells are seen from both sides: never dropped. (Their shape does not tell: the center of a
// quad whose corners do not lie in one plane, as in terrain, is off its triangles' planes too.)
bool triangle_faces_away(Block b, CellVertex v, vec4 m[4], float shrink)
{
    if (b.is_volume == 0u)
        return false;
    vec3 p0 = node_position(cell_node(b, v.cell, v.triangle.x));
    vec3 p1 = node_position(cell_node(b, v.cell, v.triangle.y));
    vec3 p2 = node_position(cell_node(b, v.cell, v.triangle.z));
    vec3 n = cross(p1 - p0, p2 - p0);
    float from_center = dot(n, v.center - p0);
    // Cells without volume (all nodes in one plane): from_center is rounding noise (its sign differs
    // between GPUs), nothing tells their sides apart.
    if (abs(from_center) <= 1e-4 * length(n) * length(v.center - p0))
        return false;
    // The camera inside (or close to) the cell: its faces are seen from inside and must stay
    // (drawn as back faces). Eye depth of the center against the corners' distance from it.
    float radius = max(max(length(p0 - v.center), length(p1 - v.center)), length(p2 - v.center));
    if (dot(m[2], vec4(v.center - m[3].xyz, 1.0)) < 2.0 * radius)
        return false;
    vec4 q0 = to_picture(m, 0.0, shrink_to(p0, v.center, shrink));
    vec4 q1 = to_picture(m, 0.0, shrink_to(p1, v.center, shrink));
    vec4 q2 = to_picture(m, 0.0, shrink_to(p2, v.center, shrink));
    if (q0.w <= 0.0 || q1.w <= 0.0 || q2.w <= 0.0)
        return false;
    vec2 a0 = q0.xy / q0.w, a1 = q1.xy / q1.w, a2 = q2.xy / q2.w;
    float on_screen = (a1.x - a0.x) * (a2.y - a0.y) - (a1.y - a0.y) * (a2.x - a0.x);
    return on_screen * from_center < 0.0;
}

// The triangle's winding normal points towards its cell's center: the face tables have no fixed
// orientation, so faces of volume cells are oriented by the center (outward = front), like the
// boundary surface. Surface cells (and cells without volume): false, the winding counts.
bool triangle_winds_inward(Block b, CellVertex v)
{
    if (b.is_volume == 0u)
        return false;
    vec3 p0 = node_position(cell_node(b, v.cell, v.triangle.x));
    vec3 p1 = node_position(cell_node(b, v.cell, v.triangle.y));
    vec3 p2 = node_position(cell_node(b, v.cell, v.triangle.z));
    vec3 n = cross(p1 - p0, p2 - p0);
    float from_center = dot(n, v.center - p0);
    return from_center > 1e-4 * length(n) * length(v.center - p0);
}

// Clip position of a dropped triangle: all three corners outside the view volume.
const vec4 cull_triangle = vec4(2.0, 2.0, 2.0, 1.0);

// Vertex `vertex` of the block's line list (2 per edge).
CellVertex edge_vertex(Block b, uint vertex)
{
    uint per_cell = 2u * b.edges_per_cell;
    uint cell = vertex / per_cell;
    uint r = vertex - cell * per_cell;
    uint entry = tables[b.table_offset + b.triangles_per_cell + r / 2u];
    uint local = (r & 1u) == 0u ? (entry & 15u) : ((entry >> 4) & 15u);
    uint other_local = (r & 1u) == 0u ? ((entry >> 4) & 15u) : (entry & 15u);

    CellVertex v;
    v.cell = cell;
    v.node = cell_node(b, cell, local);
    v.position = node_position(v.node);
    v.center = cell_center(b.first_cell + cell);
    v.other = node_position(cell_node(b, cell, other_local));
    v.face = 0u;
    v.triangle = uvec3(0u);
    return v;
}

// Vertex `vertex` of the block's point list (every node of every cell).
CellVertex node_vertex(Block b, uint vertex)
{
    uint cell = vertex / b.nodes_per_cell;
    CellVertex v;
    v.cell = cell;
    v.node = cell_node(b, cell, vertex - cell * b.nodes_per_cell);
    v.position = node_position(v.node);
    v.center = cell_center(b.first_cell + cell);
    v.other = v.position;
    v.face = 0u;
    v.triangle = uvec3(0u);
    return v;
}
