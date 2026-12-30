#version 450
#extension GL_GOOGLE_include_directive : require

#include "draw_push.glsl"

// How much of the pixel the line covers, seen through a soft (tent) filter of 2 px: summed over the
// pixels across the line this is its width, wherever it lies between them. MSAA knows only a few
// steps in between, so thin lines that move slowly shimmer.
layout(location = 0) noperspective in float in_offset;
layout(location = 1) in vec3 in_position;
layout(location = 0) out vec4 out_color;

float tent_integral(float x)
{
    x = clamp(x, -1.0, 1.0);
    return x < 0.0 ? 0.5 * (1.0 + x) * (1.0 + x) : 1.0 - 0.5 * (1.0 - x) * (1.0 - x);
}

void main()
{
    const float half_width = 0.5 * pc.params.z;
    const float d = abs(in_offset);
    const vec3 around = vec3(pc.params.xy, pc.params.w); // MarkItem::fade
    const float begin = pc.light_dir.w, end = pc.depth.y;
    const float fade = end > 0.0 ? 1.0 - smoothstep(begin, end, distance(in_position, around)) : 1.0;
    const float light = fade * pc.color.a * (tent_integral(half_width - d) - tent_integral(-half_width - d));

    // The image holds display values, and blending those does not blend the light: half the value is
    // only a fifth of the light, so a line between two pixels would be darker than one on a pixel. The
    // opacity that gives the right light on the background:
    const vec3 to_light = vec3(2.2);
    const vec3 background = pc.light_dir.rgb;
    const vec3 wanted = pow(mix(pow(background, to_light), pow(pc.color.rgb, to_light), light), 1.0 / to_light);
    const vec3 span = pc.color.rgb - background;
    const vec3 size = abs(span);
    const int c = size.r > size.g ? (size.r > size.b ? 0 : 2) : (size.g > size.b ? 1 : 2);
    const float alpha = size[c] > 0.02 ? (wanted[c] - background[c]) / span[c] : light;
    if (alpha < 1.0 / 255.0)
        discard; // (PipelineBuilder::Alpha::Clear)
    out_color = vec4(pc.color.rgb, clamp(alpha, 0.0, 1.0));
}
