#version 450

// Selection highlight: same vertex input and explode shrink as surface.vert.
layout(location = 0) in vec3 in_position;
layout(location = 2) in vec3 in_center; // center of the owning cell

// Must match DrawPushConstants in render/vertex_formats.hpp
layout(push_constant) uniform Push
{
    mat4 mvp;
    vec4 light_dir; // xyz: direction towards the light (model space)
    vec4 color;     // uniform color (edges / nodes)
    vec4 params;    // x: shrink factor, y: point size, z: lighting on/off
    vec4 depth;     // x: projection(2,3), y: pull towards the camera (fraction of distance)
} pc;

void main()
{
    vec3 p = in_center + (in_position - in_center) * pc.params.x;
    gl_Position = pc.mvp * vec4(p, 1.0);
}
