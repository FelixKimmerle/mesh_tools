#version 450
#extension GL_GOOGLE_include_directive : require

// Translucent fill of the selected triangles (alpha blended).
#include "draw_push.glsl"

layout(location = 0) out vec4 out_color;

// The surface shader writes its depth (surface_shading.glsl: back faces pushed back), which gives
// every sample of a pixel the depth at the pixel center. The fill lies exactly on the surface
// (LESS_OR_EQUAL), so it must do the same: with its own per-sample depths it would win some samples
// and lose others (moire rings with multisampling). Back faces are not pushed here: the fill stays
// in front of them.
layout(depth_unchanged) out float gl_FragDepth;

void main()
{
    out_color = pc.color;
    gl_FragDepth = gl_FragCoord.z;
}
