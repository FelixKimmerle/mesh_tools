#version 450

// Translucent fill of the selected triangles (alpha blended).
// Must match DrawPushConstants in render/vertex_formats.hpp
layout(push_constant) uniform Push
{
    mat4 mvp;
    vec4 light_dir; // xyz: direction towards the light (model space)
    vec4 color;     // uniform color (edges / nodes)
    vec4 params;    // x: shrink factor, y: point size, z: lighting on/off
    vec4 depth;     // x: projection(2,3), y: pull towards the camera (fraction of distance)
} pc;

layout(location = 0) out vec4 out_color;

void main()
{
    out_color = pc.color;
}
