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
    float sharpness;  // 0..1: the middle is filtered (calm_middle()); below 0: it is not
    float over_time;  // 1: the scene in the middle (alpha 1) is calm already (PictureHistory)
    float outlined;   // 1: only what is inside of the outline, the rest is transparent
    vec2 scale;       // px per pixel of the headset's image: 1, or more if that one is smaller than the picture
    vec4 outline[4];  // xyz: dot(xyz, (px, 1)) is the distance inside of a line, px
}
pc;

layout(location = 0) out vec4 out_color; // linear: the image is sRGB. Premultiplied

vec3 to_light(vec3 v)
{
    return mix(v / 12.92, pow((v + 0.055) / 1.055, vec3(2.4)), greaterThan(v, vec3(0.04045)));
}

bool made_smaller()
{
    return pc.scale != vec2(1.0);
}

vec4 between(vec2 p)
{
    const vec2 last = pc.middle.zw - pc.middle.xy - 0.5; // (drawn)
    return textureLod(middle_image, clamp(p, vec2(0.5), last) / vec2(textureSize(middle_image, 0)), 0.0);
}

// Average of four places, `d` pixels to the side and up or down.
vec4 corners(vec2 p, vec2 d)
{
    return 0.25 * (between(p - d) + between(p + d) + between(p + vec2(d.x, -d.y)) + between(p + vec2(-d.x, d.y)));
}

// Average of what is about `d` pixels of the headset's image around.
vec3 around(vec2 p, float d)
{
    if (!made_smaller())
    {
        return corners(p, vec2(d)).rgb;
    }
    // Between only four places, some of the pixels would be left out. (These nine spread as far as the four.)
    vec3 sum = vec3(0.0);
    for (int i = 0; i < 9; ++i)
    {
        sum += between(p + 1.225 * d * pc.scale * vec2(i % 3 - 1, i / 3 - 1)).rgb;
    }
    return sum / 9.0;
}

// Between the pixels, with all their details (Catmull-Rom): 4x4 of them in nine reads.
vec4 detailed(vec2 p)
{
    const vec2 at = floor(p - 0.5) + 0.5, f = p - at;
    const vec2 w0 = f * (-0.5 + f * (1.0 - 0.5 * f)), w3 = f * f * (-0.5 + 0.5 * f);
    const vec2 w2 = f * (0.5 + f * (2.0 - 1.5 * f)), w12 = 1.0 - w0 - w3;
    const vec2 x[3] = vec2[](at - 1.0, at + w2 / w12, at + 2.0), w[3] = vec2[](w0, w12, w3);
    vec4 sum = vec4(0.0);
    for (int i = 0; i < 9; ++i)
    {
        const int h = i % 3, v = i / 3;
        sum += w[h].x * w[v].y * between(vec2(x[h].x, x[v].y));
    }
    return clamp(sum, 0.0, 1.0);
}

// A pixel of the headset's image: one of the picture, or the average of those that it covers. With only a few more
// than one, that average would be much softer than the pixels themselves, which one would see when the resolution
// changes by itself.
vec4 pixel(vec2 p)
{
    if (!made_smaller())
    {
        return texelFetch(middle_image, ivec2(p), 0);
    }
    const float several = clamp(2.0 * (max(pc.scale.x, pc.scale.y) - 1.0), 0.0, 1.0);
    const vec4 average = corners(p, 0.25 * pc.scale);
    return several < 1.0 ? mix(detailed(p), average, several) : average;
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
    const vec4 here = pixel(p);
    if (pc.sharpness < 0.0)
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
    const vec2 p = gl_FragCoord.xy * pc.scale;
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
