#version 450
#extension GL_GOOGLE_include_directive : require

// Exploded view edges by vertex pulling; pairs with edge.frag.
#define CELL_SET 0
#include "cells.glsl"

#include "draw_push.glsl"
#include "edge_fade.glsl"

layout(location = 0) out float out_alpha;

void main()
{
    CellVertex v = edge_vertex(blocks[uint(gl_InstanceIndex)], uint(gl_VertexIndex));
    gl_Position = place_edge(shrink_to(v.position, v.center, pc.params.x),
                             shrink_to(v.other, v.center, pc.params.x), v.center, out_alpha);
}
