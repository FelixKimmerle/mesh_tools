#version 450
#extension GL_GOOGLE_include_directive : require

// GPU picking of exploded cells by vertex pulling; pairs with pick.frag.
#define CELL_SET 0
#include "cells.glsl"

// Must match PickPushConstants in picking/gpu_picker.cpp
layout(push_constant) uniform Push
{
    mat4 mvp;
    float shrink;
    uint object;
} pc;

layout(location = 0) flat out uint v_face;

void main()
{
    Block b = blocks[uint(gl_InstanceIndex)];
    CellVertex v = triangle_vertex(b, uint(gl_VertexIndex));
    // Faces turned away are never the nearest hit (cells are convex): skip them.
    gl_Position = triangle_faces_away(b, v, pc.mvp, pc.shrink) ? cull_triangle
                                                               : pc.mvp * vec4(shrink_to(v.position, v.center, pc.shrink), 1.0);
    v_face = v.face;
}
