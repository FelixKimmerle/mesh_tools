#version 450
#extension GL_GOOGLE_include_directive : require

layout(location = 0) in vec3 in_position;
layout(location = 1) in vec3 in_center; // center of the owning cell

#include "draw_push.glsl"
#include "node_sprite.glsl"

layout(location = 0) out float out_alpha;

void main()
{
    vec3 p = in_center + (in_position - in_center) * pc.params.x;
    vec4 clip = pc.mvp * vec4(p, 1.0);
    out_alpha = place_node(clip, in_position, in_center);
}
