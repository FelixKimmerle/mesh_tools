#version 450

// Puts the picture for an eye together (EyePicture): the middle, an ellipse, over the whole view, with a wide soft
// border.
layout(set = 0, binding = 0) uniform sampler2D middle_image; // values of a display
layout(set = 1, binding = 0) uniform sampler2D outer_image;  // light: the whole view, maybe with fewer pixels

layout(push_constant) uniform Push
{
    vec4 middle;      // left, top, right, bottom: where it is, px
    vec4 outer;       // xy: px -> texture coordinates of the outer image, zw: the largest that were drawn
    float border;     // of the middle, share of its radius
    float everywhere; // 1: there is only the middle
    float half_outer; // half a pixel of the outer image, px; 0: it is smooth already
    float calm;       // 1: the middle is filtered (calm_middle())
    float sharpness;  // of this filter, 0..1
    float over_time;  // 1: the scene in the middle (alpha 1) is calm already (PictureHistory)
    float outlined;   // 1: only what is inside of the outline, the rest is transparent
    float unused;
    vec4 outline[4];  // xyz: dot(xyz, (px, 1)) is the distance inside of a line, px
}
pc;

layout(location = 0) out vec4 out_color; // linear: the image is sRGB. Premultiplied

vec3 to_light(vec3 v)
{
    return mix(v / 12.92, pow((v + 0.055) / 1.055, vec3(2.4)), greaterThan(v, vec3(0.04045)));
}

// Average of four places, `d` pixels to the side and up or down.
vec3 around(vec2 p, float d)
{
    const vec2 size = vec2(textureSize(middle_image, 0)), last = pc.middle.zw - pc.middle.xy - 0.5; // (drawn)
    vec3 sum = vec3(0.0);
    for (int i = 0; i < 4; ++i)
    {
        const vec2 at = p + d * vec2((i & 1) * 2 - 1, (i >> 1) * 2 - 1);
        sum += textureLod(middle_image, clamp(at, vec2(0.5), last) / size, 0.0).rgb;
    }
    return 0.25 * sum;
}

// A line as thin as a pixel looks different with every tiny movement of the head: now it is on one row of pixels, now
// between two. That flickers, also with a lot of anti-aliasing. Spread over a bit more than a pixel it always looks
// the same; taking a wider average away again brings the contrast of fine details back (like a Lanczos filter does it).
// In the values of a display, where dark lines keep their strength.
vec3 calm_middle(vec2 p)
{
    return clamp(mix(around(p, 1.5), around(p, 0.65), 1.0 + pc.sharpness), 0.0, 1.0);
}

// What is left after many pictures were mixed is calm, but a bit soft.
vec3 sharper(vec2 p, vec3 color)
{
    return clamp(color + pc.sharpness * (color - around(p, 0.65)), 0.0, 1.0);
}

vec3 middle_at(vec2 p)
{
    const vec4 here = texelFetch(middle_image, ivec2(p), 0);
    if (pc.calm == 0.0)
    {
        return here.rgb;
    }
    return pc.over_time > 0.0 && here.a > 0.5 ? sharper(p, here.rgb) : calm_middle(p);
}

vec3 outer_at(vec2 p)
{
    return textureLod(outer_image, min(p * pc.outer.xy, pc.outer.zw), 0.0).rgb;
}

// With one sample per pixel in the outer image, thin lines are rows of dashes that crawl along them when the head
// moves. Two reads between its pixels are an average of the 3x3 around, which makes them lines again.
void main()
{
    const vec2 p = gl_FragCoord.xy;
    if (pc.outlined > 0.0)
    {
        float inside = 1.0;
        for (int i = 0; i < 4; ++i)
        {
            inside = min(inside, dot(pc.outline[i].xyz, vec3(p, 1.0)) + 0.5);
        }
        const vec4 here = texelFetch(middle_image, ivec2(p), 0);
        const float alpha = here.a * clamp(inside, 0.0, 1.0);
        out_color = alpha > 0.0 ? vec4(alpha * to_light(min(here.rgb / here.a, 1.0)), alpha) : vec4(0.0);
        return;
    }
    const float radius = length((2.0 * p - pc.middle.xy - pc.middle.zw) / (pc.middle.zw - pc.middle.xy));
    const float share = max(pc.everywhere, smoothstep(0.0, 1.0, (1.0 - radius) / pc.border));
    vec3 color = vec3(0.0);
    if (share > 0.0)
    {
        color = share * to_light(middle_at(p - pc.middle.xy));
    }
    if (share < 1.0)
    {
        color += (1.0 - share) * 0.5 * (outer_at(p - pc.half_outer) + outer_at(p + pc.half_outer));
    }
    out_color = vec4(color, 1.0);
}
