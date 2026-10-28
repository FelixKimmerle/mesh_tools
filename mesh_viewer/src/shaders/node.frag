#version 450

// Must match DrawPushConstants in render/vertex_formats.hpp
layout(push_constant) uniform Push
{
    mat4 mvp;
    vec4 light_dir; // xyz: direction towards the light (model space)
    vec4 color;     // uniform color (edges / nodes)
    vec4 params;    // x: shrink factor, y: point size, z: lighting on/off
    vec4 depth;     // x: projection(2,3), y: pull towards the camera (fraction of distance)
} pc;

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
