#version 450
#extension GL_GOOGLE_include_directive : require

#include "to_picture.glsl"

// A picture in the scene (RoomRenderer): the unit square, facing +z, as a triangle strip.
layout(push_constant) uniform Push
{
    vec4 place[4];
    vec4 uv;     // left, top, right, bottom of the part of the texture shown
    vec4 params; // x: opacity, y: depth offset (to_picture())
} pc;

layout(location = 0) out vec2 out_uv;

void main()
{
    const vec2 corner = vec2(gl_VertexIndex & 1, gl_VertexIndex >> 1);
    out_uv = mix(pc.uv.xy, pc.uv.zw, corner);
    gl_Position = to_picture(pc.place, pc.params.y, vec3(corner.x - 0.5, 0.5 - corner.y, 0.0));
}
