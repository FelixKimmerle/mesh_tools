#version 450
#extension GL_GOOGLE_include_directive : require

#include "draw_push.glsl"

// Lines that stay calm while they move (line.frag): one instance per line, drawn as a strip that is
// wide enough for the soft edges.
layout(location = 0) in vec3 in_a;
layout(location = 1) in vec3 in_b;

layout(location = 0) noperspective out float out_offset; // px from the middle of the line

void main()
{
    vec4 a = pc.mvp * vec4(in_a, 1.0);
    vec4 b = pc.mvp * vec4(in_b, 1.0);
    const float w_min = 1e-4 * max(a.w, b.w);
    if (w_min <= 0.0) // behind the camera
    {
        out_offset = 0.0;
        gl_Position = vec4(0.0, 0.0, 2.0, 1.0);
        return;
    }
    // the part behind the camera has no place on the screen
    if (a.w < w_min)
        a = mix(a, b, (w_min - a.w) / (b.w - a.w));
    else if (b.w < w_min)
        b = mix(b, a, (w_min - b.w) / (a.w - b.w));

    const vec2 half_viewport = pc.depth.zw;
    vec2 along = (b.xy / b.w - a.xy / a.w) * half_viewport;
    along = dot(along, along) > 1e-12 ? normalize(along) : vec2(1.0, 0.0);
    const vec2 across = vec2(-along.y, along.x);

    const float half_width = 0.5 * pc.params.z;
    const bool at_b = gl_VertexIndex == 1 || gl_VertexIndex == 3 || gl_VertexIndex == 5;
    const float side = gl_VertexIndex == 2 || gl_VertexIndex == 3 || gl_VertexIndex == 4 ? 1.0 : -1.0;
    out_offset = side * (half_width + 1.5);
    const vec4 p = at_b ? b : a;
    const vec2 shift = across * out_offset + along * (at_b ? half_width : -half_width); // (corners meet)
    gl_Position = vec4(p.xy + shift / half_viewport * p.w, p.zw);
}
