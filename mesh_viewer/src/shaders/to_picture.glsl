#ifndef TO_PICTURE_GLSL
#define TO_PICTURE_GLSL

// From a position in a model to clip space (Frustum::to_picture() in render/camera.hpp): `m` holds the rows for x, y
// and w, then the place in the model where the eye is, and what turns w into the depth, together with `depth_offset`.
//
// The difference to the eye comes first: near the eye it is exact. A matrix with the eye's place in it adds and
// subtracts numbers as large as the whole scene, and what is left of them is rounded differently whenever the head
// moves. In a scene enlarged to a few kilometers, everything near the viewer would shake.
vec4 to_picture(vec4 m[4], float depth_offset, vec3 position)
{
    vec4 p = vec4(position - m[3].xyz, 1.0);
    float w = dot(m[2], p);
    return vec4(dot(m[0], p), dot(m[1], p), m[3].w * w + depth_offset, w);
}

#endif
