#version 450
#extension GL_GOOGLE_include_directive : require

// Selection highlight: same vertex input and explode shrink as surface.vert.
layout(location = 0) in vec3 in_position;
layout(location = 2) in vec3 in_center; // center of the owning cell

#include "draw_push.glsl"

void main()
{
    // (without a gap exactly where display_surface.vert has it: the fill lies on the surface)
    vec3 p = pc.params.x == 1.0 ? in_position : in_center + (in_position - in_center) * pc.params.x;
    gl_Position = placed(p);
}
