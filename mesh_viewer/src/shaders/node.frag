#version 450
#extension GL_GOOGLE_include_directive : require

#include "draw_push.glsl"

layout(location = 0) in float in_alpha;
layout(location = 0) out vec4 out_color;

void main()
{
    // Round points.
    vec2 d = gl_PointCoord * 2.0 - 1.0;
    if (dot(d, d) > 1.0)
        discard;
    out_color = vec4(pc.color.rgb, pc.color.a * in_alpha);
}
