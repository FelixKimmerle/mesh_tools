#version 450
#extension GL_GOOGLE_include_directive : require

// Selection highlight of exploded cells (whole objects / blocks) by vertex pulling;
// pairs with mask.frag / highlight.frag like highlight.vert.
#define CELL_SET 0
#include "cells.glsl"

#include "draw_push.glsl"

void main()
{
    CellVertex v = triangle_vertex(blocks[uint(gl_InstanceIndex)], uint(gl_VertexIndex));
    gl_Position = pc.mvp * vec4(shrink_to(v.position, v.center, pc.params.x), 1.0);
}
