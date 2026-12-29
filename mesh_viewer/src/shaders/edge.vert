#version 450
#extension GL_GOOGLE_include_directive : require

layout(location = 0) in vec3 in_position;
layout(location = 1) in vec3 in_center; // center of the owning cell
layout(location = 2) in vec3 in_other;  // the other end of the edge

#include "draw_push.glsl"
#include "edge_fade.glsl"

layout(location = 0) out float out_alpha;

void main()
{
    gl_Position = place_edge(in_center + (in_position - in_center) * pc.params.x,
                             in_center + (in_other - in_center) * pc.params.x, in_center, out_alpha);
}
