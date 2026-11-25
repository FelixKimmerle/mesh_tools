#version 450
#extension GL_GOOGLE_include_directive : require

layout(location = 0) in vec3 in_position;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec3 in_center; // center of the owning cell
layout(location = 3) in uint in_block;  // cell block (block colors)
layout(location = 4) in float in_scalar; // value for color mapping (binding 1)

#include "draw_push.glsl"

#include "block_palette.glsl"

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
