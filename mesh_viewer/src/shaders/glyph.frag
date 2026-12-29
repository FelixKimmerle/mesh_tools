#version 450
#extension GL_GOOGLE_include_directive : require

layout(location = 0) in vec3 v_normal;
layout(location = 1) in float v_scalar;

// Color map lookup table (render/color_map_texture.hpp), as in surface.frag.
layout(set = 0, binding = 0) uniform sampler2D color_maps;

// Must match GlyphPushConstants in render/viewport_renderer.cpp
layout(push_constant) uniform Push
{
    vec4 place[4];
    vec4 light;
    vec4 color;
    vec4 size;
    vec4 range;
} pc;

#include "lighting.glsl"

layout(location = 0) out vec4 out_color;

vec3 map_scalar(float value)
{
    ivec2 size = textureSize(color_maps, 0);
    int row = int(pc.size.w + 0.5);
    if (isnan(value) || isinf(value))
        return texelFetch(color_maps, ivec2(size.x - 1, row), 0).rgb;
    float t = clamp((value - pc.range.x) * pc.range.y, 0.0, 1.0);
    float lut = float(size.x - 1);
    float u = (0.5 + t * (lut - 1.0)) / float(size.x);
    float v = (float(row) + 0.5) / float(size.y);
    return texture(color_maps, vec2(u, v)).rgb;
}

void main()
{
    vec3 color = pc.size.w >= 0.0 ? map_scalar(v_scalar) : pc.color.rgb;
    if (pc.light.w > 0.5 && dot(v_normal, v_normal) > 0.0)
    {
        // With a small highlight: arrows are closed solids, the shading shows their 3D direction.
        float ndl = light_on(v_normal, pc.light.xyz, pc.light.w > 1.5);
        color = color * (0.25 + 0.75 * ndl) + vec3(0.25) * pow(ndl, 40.0);
    }
    out_color = vec4(color, 1.0);
}
