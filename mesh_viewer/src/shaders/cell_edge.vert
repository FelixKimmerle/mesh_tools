#version 450
#extension GL_GOOGLE_include_directive : require

// Exploded view edges by vertex pulling; pairs with edge.frag.
#define CELL_SET 0
#include "cells.glsl"
#include "edge_fade.glsl"

#include "draw_push.glsl"

layout(location = 0) out float out_alpha;

void main()
{
    CellVertex v = edge_vertex(blocks[uint(gl_InstanceIndex)], uint(gl_VertexIndex));
    vec4 clip = pc.mvp * vec4(shrink_to(v.position, v.center, pc.params.x), 1.0);
    vec4 other = pc.mvp * vec4(shrink_to(v.other, v.center, pc.params.x), 1.0);
    vec4 center = pc.mvp * vec4(v.center, 1.0);
    out_alpha = edge_alpha(clip, other, center, pc.params.y, pc.params.z, pc.depth.zw);
    gl_Position = faded_position(clip, out_alpha);
}
