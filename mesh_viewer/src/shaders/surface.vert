#version 450

layout(location = 0) in vec3 in_position;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec3 in_center; // center of the owning cell
layout(location = 3) in vec3 in_color;  // block color (solid coloring)
layout(location = 4) in float in_scalar; // value for color mapping (binding 1)

// Must match DrawPushConstants in render/vertex_formats.hpp
layout(push_constant) uniform Push
{
    mat4 mvp;
    vec4 light_dir; // xyz: direction towards the light (model space), w: surface opacity
    vec4 color;     // uniform color (edges / nodes / solid surface)
    vec4 params;    // x: shrink factor, y: point size, z: lighting on/off, w: color map row (-1 block, -2 solid)
    vec4 depth;     // x: projection(2,3), y: pull towards the camera, z: scalar min, w: 1 / (max - min)
} pc;

layout(location = 0) out vec3 v_normal;
layout(location = 1) out vec3 v_color;
layout(location = 2) out float v_scalar;

void main()
{
    // Exploded view: shrink every cell towards its center.
    vec3 p = in_center + (in_position - in_center) * pc.params.x;
    gl_Position = pc.mvp * vec4(p, 1.0);
    v_normal = in_normal;
    v_color = in_color;
    v_scalar = in_scalar;
}
