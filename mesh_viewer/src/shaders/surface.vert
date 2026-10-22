#version 450

layout(location = 0) in vec3 in_position;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec3 in_center; // center of the owning cell
layout(location = 3) in uint in_block;  // cell block (block colors)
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

// "Block Colors": muted palette that reads well on the dark background with black edges.
const vec3 block_palette[8] = vec3[8](vec3(0.70, 0.72, 0.75), // light gray
                                      vec3(0.36, 0.62, 0.85), // blue
                                      vec3(0.90, 0.62, 0.30), // orange
                                      vec3(0.45, 0.75, 0.45), // green
                                      vec3(0.82, 0.45, 0.50), // red
                                      vec3(0.65, 0.55, 0.82), // purple
                                      vec3(0.85, 0.80, 0.45), // yellow
                                      vec3(0.45, 0.78, 0.78)  // teal
);

layout(location = 0) out vec3 v_normal;
layout(location = 1) out vec3 v_color;
layout(location = 2) out float v_scalar;

void main()
{
    // Exploded view: shrink every cell towards its center.
    vec3 p = in_center + (in_position - in_center) * pc.params.x;
    gl_Position = pc.mvp * vec4(p, 1.0);
    v_normal = in_normal;
    v_color = block_palette[in_block % 8u];
    v_scalar = in_scalar;
}
