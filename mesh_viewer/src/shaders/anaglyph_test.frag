#version 450
#extension GL_GOOGLE_include_directive : require

#include "anaglyph.glsl"

// Pictures to find out how the glasses and the display get along (StereoPicture::Test).
layout(location = 0) out vec4 out_color;

const int which_eye = 0, ghosts_left = 1, ghosts_right = 2, balance = 3, curve = 4, depth = 5;

// How much of a pixel lies inside, from its distance to the edge (< 0: inside), both in heights of half the picture.
float fill(float distance, float pixel)
{
    return clamp(0.5 - distance / pixel, 0.0, 1.0);
}

float square(vec2 p, float half_side)
{
    const vec2 d = abs(p) - half_side;
    return max(d.x, d.y);
}

// Bright and dark squares, from bright on the left to faint on the right.
float squares(vec2 p, float aspect, float pixel)
{
    const float side = 0.4;
    const vec2 cell = floor(p / side);
    const float level = pow(0.35, floor(1.5 * (p.x / aspect + 1.0)));
    return mod(cell.x + cell.y, 2.0) < 0.5 ? level : 0.0;
}

// a: the size in pixels, the picture to show, and the shift between the eyes, a share of the width.
void main()
{
    const vec2 size = pc.a.xy;
    const int test = int(pc.a.z + 0.5);
    const float aspect = size.x / size.y, pixel = 2.0 / size.y;
    const vec2 p = (2.0 * gl_FragCoord.xy - size) / size.y; // y down
    vec3 left = vec3(0.0), right = vec3(0.0);
    if (test == which_eye)
    {
        left = vec3(mix(0.03, 0.8, fill(length(p + vec2(0.5 * aspect, 0.0)) - 0.35, pixel)));
        right = vec3(mix(0.03, 0.8, fill(square(p - vec2(0.5 * aspect, 0.0), 0.32), pixel)));
    }
    else if (test == ghosts_left)
    {
        right = vec3(squares(p, aspect, pixel));
    }
    else if (test == ghosts_right)
    {
        left = vec3(squares(p, aspect, pixel));
    }
    else if (test == balance)
    {
        left = vec3(0.7 * fill(square(p + vec2(0.45, 0.0), 0.4), pixel));
        right = vec3(0.7 * fill(square(p - vec2(0.45, 0.0), 0.4), pixel));
    }
    else if (test == curve)
    {
        // Lines of white and black are half as bright as white, whatever the curve of the display is.
        const float patch_edge = min(length(p + vec2(0.5 * aspect, 0.0)), length(p - vec2(0.5 * aspect, 0.0))) - 0.35;
        const float lines = mod(floor(gl_FragCoord.y), 2.0);
        out_color = vec4(patch_edge < 0.0 ? to_values(vec3(0.5)) : vec3(lines), 1.0);
        return;
    }
    else // depth: rings from the front to the back
    {
        const float shift = pc.a.w * aspect; // of each eye, there and back: half of twice the width
        for (int i = -2; i <= 2; ++i)
        {
            const vec2 at = vec2(0.38 * aspect * float(i), 0.12 * float(i)), off = vec2(0.25 * shift * float(i), 0.0);
            const float outer = 0.17 * aspect, inner = 0.55 * outer;
            const float l = length(p - at + off), r = length(p - at - off);
            left += 0.7 * vec3(max(fill(max(l - outer, inner - l), pixel), fill(l - 0.2 * outer, pixel)));
            right += 0.7 * vec3(max(fill(max(r - outer, inner - r), pixel), fill(r - 0.2 * outer, pixel)));
        }
        left += 0.03;
        right += 0.03;
    }
    out_color = vec4(put_together(left, right), 1.0);
}
