#version 450
#extension GL_GOOGLE_include_directive : require

// Exploded view nodes (every node of every cell) by vertex pulling; same sizing and
// depth pull as node.vert, pairs with node.frag.
#define CELL_SET 0
#include "cells.glsl"

#include "draw_push.glsl"
#include "node_sprite.glsl"

layout(location = 0) out float out_alpha;

void main()
{
    CellVertex v = node_vertex(blocks[uint(gl_InstanceIndex)], uint(gl_VertexIndex));
    vec4 clip = pc.mvp * vec4(shrink_to(v.position, v.center, pc.params.x), 1.0);
    out_alpha = place_node(clip, v.position, v.center);
}
