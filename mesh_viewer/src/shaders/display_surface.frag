#version 450
#extension GL_GOOGLE_include_directive : require

layout(location = 0) flat in vec3 v_normal;
layout(location = 1) flat in vec3 v_color;
layout(location = 2) in float v_scalar;           // point data: smooth over the face
layout(location = 3) flat in float v_face_scalar; // cell data: one value per face

#include "draw_push.glsl"

#include "surface_shading.glsl"

void main()
{
    const bool per_face = (int(pc.params.z + 0.5) & 4) != 0;
    shade_surface(gl_FrontFacing ? v_normal : -v_normal, v_color, per_face ? v_face_scalar : v_scalar, gl_FrontFacing);
}
