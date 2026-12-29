#version 450
#extension GL_GOOGLE_include_directive : require

layout(location = 0) in vec3 v_normal;
layout(location = 1) in vec3 v_color;
layout(location = 2) in float v_scalar;

#include "draw_push.glsl"

#include "surface_shading.glsl"

void main()
{
    shade_surface(gl_FrontFacing ? v_normal : -v_normal, v_color, v_scalar, gl_FrontFacing);
}
