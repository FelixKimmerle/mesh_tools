#version 450
#extension GL_GOOGLE_include_directive : require

#include "draw_push.glsl"

// Lines that stay calm while they move (line.frag): one instance per line, drawn as a strip that is
// wide enough for the soft edges.
layout(location = 0) in vec3 in_a;
layout(location = 1) in vec3 in_b;

layout(location = 0) noperspective out float out_offset; // px from the middle of the line
layout(location = 1) out vec3 out_position;              // in the model

void main()
{
    vec4 a = placed(in_a);
    vec4 b = placed(in_b);
    const float w_min = 1e-4 * max(a.w, b.w);
    if (w_min <= 0.0) // behind the camera
    {
        out_offset = 0.0;
        out_position = vec3(0.0);
        gl_Position = vec4(0.0, 0.0, 2.0, 1.0);
        return;
    }
    // the part behind the camera has no place on the screen
    vec3 from = in_a, to = in_b;
    if (a.w < w_min)
    {
        const float t = (w_min - a.w) / (b.w - a.w);
        a = mix(a, b, t);
        from = mix(in_a, in_b, t);
    }
    else if (b.w < w_min)
    {
        const float t = (w_min - b.w) / (a.w - b.w);
        b = mix(b, a, t);
        to = mix(in_b, in_a, t);
    }

    const vec2 half_viewport = pc.depth.zw;
    vec2 along = (b.xy / b.w - a.xy / a.w) * half_viewport;
    along = dot(along, along) > 1e-12 ? normalize(along) : vec2(1.0, 0.0);
    const vec2 across = vec2(-along.y, along.x);

    const float half_width = 0.5 * pc.params.z;
    const bool at_b = gl_VertexIndex == 1 || gl_VertexIndex == 3 || gl_VertexIndex == 5;
    const float side = gl_VertexIndex == 2 || gl_VertexIndex == 3 || gl_VertexIndex == 4 ? 1.0 : -1.0;
    out_offset = side * (half_width + 1.5);
    const vec4 p = at_b ? b : a;
    out_position = at_b ? to : from;
    const vec2 shift = across * out_offset + along * (at_b ? half_width : -half_width); // (corners meet)
    gl_Position = vec4(p.xy + shift / half_viewport * p.w, p.zw);
}
