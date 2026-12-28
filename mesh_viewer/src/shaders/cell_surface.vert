#version 450
#extension GL_GOOGLE_include_directive : require

// Exploded view surfaces by vertex pulling (no vertex input); pairs with cell_surface.frag,
// which derives the face normal from the position.
#define CELL_SET 1
#include "cells.glsl"

#include "draw_push.glsl"

#include "block_palette.glsl"

layout(location = 0) out vec3 v_position; // model space, shrunk
layout(location = 1) out vec3 v_color;
layout(location = 2) out float v_scalar;
layout(location = 3) flat out uint v_inward; // see cell_surface.frag

void main()
{
    uint block = uint(gl_InstanceIndex);
    Block b = blocks[block];
    CellVertex v = triangle_vertex(b, uint(gl_VertexIndex));
    v_position = shrink_to(v.position, v.center, pc.params.x);
    gl_Position = pc.mvp * vec4(v_position, 1.0);
    // Opaque: faces of volume cells turned away are hidden by the cell's front faces (about half of all).
    // Transparent (light_dir.w < 1) shows them through the front.
    if (pc.light_dir.w >= 1.0 && triangle_faces_away(b, v, pc.mvp, pc.params.x))
        gl_Position = cull_triangle;
    v_color = block_palette[block % 8u];
    v_scalar = cell_scalar(b, v.cell, v.node);
    v_inward = triangle_winds_inward(b, v) ? 1u : 0u;
}
