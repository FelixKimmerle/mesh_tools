#version 450
#extension GL_GOOGLE_include_directive : require

// Translucent fill of the selected triangles (alpha blended).
#include "draw_push.glsl"

layout(location = 0) out vec4 out_color;

void main()
{
    out_color = pc.color;
}
