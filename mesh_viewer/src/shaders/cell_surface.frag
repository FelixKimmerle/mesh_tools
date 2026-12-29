#version 450
#extension GL_GOOGLE_include_directive : require

// Exploded view surfaces (cell_surface.vert): the flat face normal comes from the screen-space
// derivatives of the position, so the vertex shader only reads its own node.
layout(location = 0) in vec3 v_position; // model space, shrunk
layout(location = 1) in vec3 v_color;
layout(location = 2) in float v_scalar;
// 1: the triangle's winding points into its (volume) cell, so its front side is the back of the
// winding (cell_surface.vert); 0: the winding decides (surface cells).
layout(location = 3) flat in uint v_inward;

#include "draw_push.glsl"

#include "surface_shading.glsl"

void main()
{
    // faces of volume cells: front = outward (from the cell center), as on the boundary surface
    // without the exploded view (the element types' face tables have no fixed orientation)
    // (y goes down in the picture: this normal points to the viewer)
    shade_surface(cross(dFdy(v_position), dFdx(v_position)), v_color, v_scalar, gl_FrontFacing != (v_inward != 0u));
}
