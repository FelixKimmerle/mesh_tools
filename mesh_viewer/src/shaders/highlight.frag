#version 450
#extension GL_GOOGLE_include_directive : require

// Translucent fill of the selected triangles (alpha blended).
#include "draw_push.glsl"

layout(location = 0) out vec4 out_color;

// The surface shader writes its depth (surface_shading.glsl: back faces pushed back), which gives
// every sample of a pixel the depth at the pixel center. The fill lies on the surface, so it writes
// the pixel center's depth too (with per-sample depths it would win some samples and lose others:
// moire rings with multisampling), a few float steps closer: the two pipelines' depths (slope-scaled
// bias, a different shader) can differ in the last bits, and an exact tie lost stripes or whole
// faces of selected cells. Back faces are not pushed here: the fill stays in front of them.
layout(depth_less) out float gl_FragDepth;

void main()
{
    out_color = pc.color;
    gl_FragDepth = gl_FragCoord.z * (1.0 - 5.0e-7); // ~4 float steps near 1; avoids pulling hidden walls forward
}
