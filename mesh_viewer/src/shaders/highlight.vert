#version 450
#extension GL_GOOGLE_include_directive : require

// Selection highlight: same vertex input and explode shrink as surface.vert.
layout(location = 0) in vec3 in_position;
layout(location = 2) in vec3 in_center; // center of the owning cell

#include "draw_push.glsl"

void main()
{
    vec3 p = in_center + (in_position - in_center) * pc.params.x;
    gl_Position = pc.mvp * vec4(p, 1.0);
}
