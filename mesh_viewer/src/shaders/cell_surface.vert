#version 450
#extension GL_GOOGLE_include_directive : require

// Exploded view surfaces by vertex pulling (no vertex input); same outputs as
// surface.vert, so it pairs with surface.frag.
#define CELL_SET 1
#include "cells.glsl"

#include "draw_push.glsl"

#include "block_palette.glsl"

layout(location = 0) out vec3 v_normal;
layout(location = 1) out vec3 v_color;
layout(location = 2) out float v_scalar;

void main()
{
    uint block = uint(gl_InstanceIndex);
    Block b = blocks[block];
    CellVertex v = triangle_vertex(b, uint(gl_VertexIndex));
    gl_Position = pc.mvp * vec4(shrink_to(v.position, v.center, pc.params.x), 1.0);
    v_normal = v.normal;
    v_color = block_palette[block % 8u];
    v_scalar = cell_scalar(b, v.cell, v.node);
}
