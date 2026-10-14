#version 450

// GPU picking: writes (object id, face id) for every covered pixel.
layout(location = 0) in vec3 in_position;
layout(location = 2) in vec3 in_center;
layout(location = 4) in uint in_face; // second vertex binding

// Must match PickPushConstants in picking/gpu_picker.cpp
layout(push_constant) uniform Push
{
    mat4 mvp; // includes the pick matrix (clicked pixel -> whole 1x1 target)
    float shrink;
    uint object;
} pc;

layout(location = 0) flat out uint v_face;

void main()
{
    vec3 p = in_center + (in_position - in_center) * pc.shrink;
    gl_Position = pc.mvp * vec4(p, 1.0);
    v_face = in_face;
}
