#version 450
#extension GL_GOOGLE_include_directive : require

// Arrow shape (shared by all glyphs, binding 0). Its proportions are applied
// here, so the arrows keep a constant shaft thickness while their length
// follows the vector (ParaView scales the whole arrow: short vectors become
// unreadable needles, long ones fat blobs).
layout(location = 0) in vec3 in_shape; // xy: direction around the axis, z: 0 tail, 1 neck, 2 apex
layout(location = 1) in vec2 in_kind;  // x: radius (0 axis, 1 shaft, 2 tip), y: normal (0 side, 1 cone, 2 back)
// Per instance (binding 1).
layout(location = 2) in vec3 in_anchor;
layout(location = 3) in vec3 in_vector;

#include "to_picture.glsl"

// Must match GlyphPushConstants in render/viewport_renderer.cpp
layout(push_constant) uniform Push
{
    vec4 place[4];
    vec4 light; // xyz: direction towards the light (model space), w: 0 no lighting, 1 headlight, 2 light in the room
    vec4 color; // solid color
    vec4 size;  // x: length scale, y: 1 uniform length / 0 proportional to |v|, z: shaft radius, w: color map row (< 0 solid)
    vec4 range; // x: min, y: 1 / (max - min) of the color mapped magnitudes, z: depth offset (to_picture())
} pc;

layout(location = 0) out vec3 v_normal;
layout(location = 1) out float v_scalar;

void main()
{
    float magnitude = length(in_vector);
    vec3 d = magnitude > 0.0 ? in_vector / magnitude : vec3(0.0, 0.0, 1.0);
    float len = pc.size.y > 0.5 ? pc.size.x : pc.size.x * magnitude;

    // Short arrows get thinner instead of turning into stubs; the tip takes at most 45 %.
    float shaft = min(pc.size.z, 0.12 * len);
    float tip_radius = 2.4 * shaft;
    float tip = min(2.2 * tip_radius, 0.45 * len);

    float z = in_shape.z < 0.5 ? 0.0 : (in_shape.z < 1.5 ? len - tip : len);
    float r = in_kind.x < 0.5 ? 0.0 : (in_kind.x < 1.5 ? shaft : tip_radius);

    // Orthonormal frame around the vector.
    vec3 t = normalize(abs(d.z) < 0.9 ? cross(d, vec3(0.0, 0.0, 1.0)) : cross(d, vec3(1.0, 0.0, 0.0)));
    vec3 b = cross(d, t);

    vec3 n_local = in_kind.y < 0.5   ? vec3(in_shape.xy, 0.0)
                   : in_kind.y < 1.5 ? normalize(vec3(in_shape.xy * tip, tip_radius))
                                     : vec3(0.0, 0.0, -1.0);
    vec3 p = in_anchor + (in_shape.x * t + in_shape.y * b) * r + d * z;
    gl_Position = to_picture(pc.place, pc.range.z, p);
    v_normal = n_local.x * t + n_local.y * b + n_local.z * d;
    v_scalar = magnitude;
}
