#ifndef ANAGLYPH_GLSL
#define ANAGLYPH_GLSL

// Two pictures in one for glasses with colored lenses: stereo::Mix (render/anaglyph.hpp).
layout(push_constant) uniform Push
{
    vec4 from_left[3];  // for red, green and blue: rgb: what they take from the light of the left picture, a: the
                        // light that is always there
    vec4 from_right[3]; // the same for the right one; a: curve, then two for the shader
    vec4 a;             // for the shader
    vec4 b;
}
pc;

vec3 to_light(vec3 v)
{
    const vec3 srgb = mix(v / 12.92, pow((v + 0.055) / 1.055, vec3(2.4)), greaterThan(v, vec3(0.04045)));
    return pow(srgb, vec3(pc.from_right[0].a));
}

vec3 to_values(vec3 light)
{
    const vec3 v = pow(clamp(light, 0.0, 1.0), vec3(1.0 / pc.from_right[0].a));
    return mix(12.92 * v, 1.055 * pow(v, vec3(1.0 / 2.4)) - 0.055, greaterThan(v, vec3(0.0031308)));
}

// Light of the two pictures -> values of the display.
vec3 put_together(vec3 left, vec3 right)
{
    vec3 light;
    for (int c = 0; c < 3; ++c)
    {
        light[c] = dot(pc.from_left[c].rgb, left) + dot(pc.from_right[c].rgb, right) + pc.from_left[c].a;
    }
    return to_values(light);
}

#endif
