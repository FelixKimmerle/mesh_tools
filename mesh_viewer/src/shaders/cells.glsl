// Vertex pulling for the exploded view (render/gpu_cells.hpp): every face triangle,
// edge and node of every cell is derived from gl_VertexIndex and the mesh in storage
// buffers. One draw per cell block, the block index is gl_InstanceIndex.
//
// Include after `#define CELL_SET <descriptor set index>`.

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
    uint pad0, pad1, pad2;
};

layout(std430, set = CELL_SET, binding = 0) readonly buffer Positions { float positions[]; };   // 3 per node
layout(std430, set = CELL_SET, binding = 1) readonly buffer Connectivity { uint connectivity[]; };
layout(std430, set = CELL_SET, binding = 2) readonly buffer Centers { float centers[]; };       // 3 per cell
layout(std430, set = CELL_SET, binding = 3) readonly buffer Blocks { Block blocks[]; };
layout(std430, set = CELL_SET, binding = 4) readonly buffer Tables { uint tables[]; };
layout(std430, set = CELL_SET, binding = 5) readonly buffer Scalars { float scalars[]; };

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

// No value: NaN, mapped to the color map's NaN color like missing values of the boundary.
float cell_scalar(Block b, uint cell, uint node)
{
    if (b.scalar_mode == 1u)
        return scalars[node];
    if (b.scalar_mode == 2u)
        return scalars[b.first_cell + cell];
    return uintBitsToFloat(0x7fc00000u);
}

struct CellVertex
{
    uint cell;       // within the block
    uint node;       // mesh node id
    vec3 position;   // model space, not shrunk
    vec3 center;     // cell center
    vec3 normal;     // triangles: face normal (not normalized, orientation arbitrary)
    vec3 other;      // edges: position of the other end (not shrunk)
    uint face;       // triangles: face id (picking)
};

// Vertex `vertex` of the block's triangle list: cell, triangle slot, corner.
CellVertex triangle_vertex(Block b, uint vertex)
{
    uint per_cell = 3u * b.triangles_per_cell;
    uint cell = vertex / per_cell;
    uint r = vertex - cell * per_cell;
    uint slot = r / 3u;
    uint corner = r - slot * 3u;
    uint entry = tables[b.table_offset + slot];

    uint l[4] = uint[4](entry & 15u, (entry >> 4) & 15u, (entry >> 8) & 15u, (entry >> 12) & 15u);
    uint n[4];
    vec3 p[4];
    for (int k = 0; k < 3; ++k)
    {
        n[k] = cell_node(b, cell, l[k]);
        p[k] = node_position(n[k]);
    }
    uvec3 tri = uvec3(0u, 1u, 2u);
    vec3 normal;
    if (l[3] == 15u)
        normal = cross(p[1] - p[0], p[2] - p[0]);
    else
    {
        n[3] = cell_node(b, cell, l[3]);
        p[3] = node_position(n[3]);
        // Same split as proc::triangulate_loop (quad_split_at_02), so the CPU ray tests agree.
        vec3 d02 = p[2] - p[0], d13 = p[3] - p[1];
        bool split02 = dot(d02, d02) <= dot(d13, d13);
        bool second = ((entry >> 16) & 1u) != 0u;
        tri = split02 ? (second ? uvec3(0u, 2u, 3u) : uvec3(0u, 1u, 2u))
                      : (second ? uvec3(1u, 2u, 3u) : uvec3(0u, 1u, 3u));
        normal = cross(d02, d13); // Newell normal of the whole quad (flat shading per face)
    }
    uint k = tri[corner];

    CellVertex v;
    v.cell = cell;
    v.node = n[k];
    v.position = p[k];
    v.center = cell_center(b.first_cell + cell);
    v.normal = normal;
    v.other = v.position;
    v.face = b.first_face + cell * b.faces_per_cell + (entry >> 24);
    return v;
}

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
    v.normal = vec3(0.0);
    v.other = node_position(cell_node(b, cell, other_local));
    v.face = 0u;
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
    v.normal = vec3(0.0);
    v.other = v.position;
    v.face = 0u;
    return v;
}
