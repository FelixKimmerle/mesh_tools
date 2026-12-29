#version 450
#extension GL_GOOGLE_include_directive : require

// GPU picking: writes (object id, face id) for every covered pixel.
layout(location = 0) in vec3 in_position;
layout(location = 2) in vec3 in_center;
layout(location = 4) in uint in_face; // second vertex binding

#include "to_picture.glsl"

// Must match PickPushConstants in picking/gpu_picker.cpp
layout(push_constant) uniform Push
{
    vec4 place[4]; // enlarged: the clicked pixel fills the whole 1x1 target
    float depth_offset;
    float shrink;
    uint object;
} pc;

layout(location = 0) flat out uint v_face;

void main()
{
    vec3 p = in_center + (in_position - in_center) * pc.shrink;
    gl_Position = to_picture(pc.place, pc.depth_offset, p);
    v_face = in_face;
}
