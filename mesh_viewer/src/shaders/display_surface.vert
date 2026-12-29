#version 450
#extension GL_GOOGLE_include_directive : require

// The outer surface without a gap (render/display_surface.hpp): faces share their vertices, and what
// belongs to a whole face comes from the first vertex of its triangles (`flat`).
layout(location = 0) in vec3 in_position;
layout(location = 1) in vec2 in_normal;  // of the face this vertex is the first one of, packed
layout(location = 4) in float in_scalar; // value for color mapping (binding 1)

#include "draw_push.glsl"

#include "block_palette.glsl"

layout(location = 0) flat out vec3 v_normal;
layout(location = 1) flat out vec3 v_color;
layout(location = 2) out float v_scalar;
layout(location = 3) flat out float v_face_scalar;

// See pack_normal() in display_surface.cpp.
vec3 unpack_normal(vec2 p)
{
    if (p.x + p.y <= -1.9999)
    {
        return vec3(0.0); // none
    }
    vec3 n = vec3(p, 1.0 - abs(p.x) - abs(p.y));
    if (n.z < 0.0)
    {
        n.xy = (1.0 - abs(p.yx)) * vec2(p.x < 0.0 ? -1.0 : 1.0, p.y < 0.0 ? -1.0 : 1.0);
    }
    return normalize(n);
}

void main()
{
    gl_Position = placed(in_position);
    v_normal = unpack_normal(in_normal);
    v_color = block_palette[uint(gl_InstanceIndex) % 8u]; // instance index: the block
    v_scalar = in_scalar;
    v_face_scalar = in_scalar;
}
