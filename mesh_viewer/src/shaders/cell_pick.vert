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
    CellVertex v = triangle_vertex(blocks[uint(gl_InstanceIndex)], uint(gl_VertexIndex));
    gl_Position = pc.mvp * vec4(shrink_to(v.position, v.center, pc.shrink), 1.0);
    v_face = v.face;
}
