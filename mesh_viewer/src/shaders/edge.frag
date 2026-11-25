#version 450
#extension GL_GOOGLE_include_directive : require

#include "draw_push.glsl"

layout(location = 0) in float in_alpha; // fades short edges out (edge_fade.glsl)
layout(location = 0) out vec4 out_color;

void main()
{
    out_color = vec4(pc.color.rgb, pc.color.a * in_alpha);
}
