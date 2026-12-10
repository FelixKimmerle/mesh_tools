#version 450
#extension GL_GOOGLE_include_directive : require

// Exploded view surfaces (cell_surface.vert): the flat face normal comes from the screen-space
// derivatives of the position, so the vertex shader only reads its own node.
layout(location = 0) in vec3 v_position; // model space, shrunk
layout(location = 1) in vec3 v_color;
layout(location = 2) in float v_scalar;

#include "draw_push.glsl"

#include "surface_shading.glsl"

void main()
{
    shade_surface(cross(dFdx(v_position), dFdy(v_position)), v_color, v_scalar);
}
