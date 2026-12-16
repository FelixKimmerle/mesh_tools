#version 450
#extension GL_GOOGLE_include_directive : require

#include "edge_fade.glsl"

layout(location = 0) in vec3 in_position;
layout(location = 1) in vec3 in_center; // center of the owning cell
layout(location = 2) in vec3 in_other;  // the other end of the edge

#include "draw_push.glsl"

layout(location = 0) out float out_alpha;

void main()
{
    vec4 clip = pc.mvp * vec4(in_center + (in_position - in_center) * pc.params.x, 1.0);
    vec4 other = pc.mvp * vec4(in_center + (in_other - in_center) * pc.params.x, 1.0);
    vec4 center = pc.mvp * vec4(in_center, 1.0);
    out_alpha = edge_alpha(clip, other, center, pc.params.y, pc.params.z, pc.depth.zw);
    gl_Position = faded_position(clip, out_alpha);
}
