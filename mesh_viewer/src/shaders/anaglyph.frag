#version 450
#extension GL_GOOGLE_include_directive : require

#include "anaglyph.glsl"

layout(set = 0, binding = 0) uniform sampler2D left_image; // values of a display
layout(set = 1, binding = 0) uniform sampler2D right_image;

layout(location = 0) out vec4 out_color;

// a, b: where a pixel is in the pictures for the left and the right eye, 0..1: xy * pixel + zw.
// from_right[1].a, from_right[2].a: how much of the images the pictures fill.
void main()
{
    const vec2 part = vec2(pc.from_right[1].a, pc.from_right[2].a);
    const vec2 left = pc.a.xy * gl_FragCoord.xy + pc.a.zw, right = pc.b.xy * gl_FragCoord.xy + pc.b.zw;
    // Beside one of them neither shows anything: an edge that only one eye sees is irritating.
    const bool inside = all(greaterThanEqual(min(left, right), vec2(0.0))) && all(lessThanEqual(max(left, right), vec2(1.0)));
    vec4 l = vec4(0.0, 0.0, 0.0, 1.0), r = l;
    if (inside)
    {
        l = textureLod(left_image, left * part, 0.0);
        r = textureLod(right_image, right * part, 0.0);
    }
    out_color = vec4(put_together(to_light(l.rgb), to_light(r.rgb)), max(l.a, r.a));
}
