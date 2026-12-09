#version 450
#extension GL_GOOGLE_include_directive : require

layout(location = 0) in vec3 v_normal;
layout(location = 1) in vec3 v_color;
layout(location = 2) in float v_scalar;

// Color map lookup table (render/color_map_texture.hpp): one row per color map,
// texels [0, w-1) map t = 0 ... 1, the last texel is the NaN color.
layout(set = 0, binding = 0) uniform sampler2D color_maps;

#include "draw_push.glsl"

layout(location = 0) out vec4 out_color;

vec3 map_scalar(float value)
{
    ivec2 size = textureSize(color_maps, 0);
    int row = int(pc.params.w + 0.5);
    if (isnan(value) || isinf(value))
        return texelFetch(color_maps, ivec2(size.x - 1, row), 0).rgb;
    // Interpolated before mapping (smooth for point data); clamp to the range.
    float t = clamp((value - pc.depth.z) * pc.depth.w, 0.0, 1.0);
    float lut = float(size.x - 1);                  // entries without the NaN texel
    float u = (0.5 + t * (lut - 1.0)) / float(size.x); // centers of the first / last entry
    float v = (float(row) + 0.5) / float(size.y);
    return texture(color_maps, vec2(u, v)).rgb;
}

void main()
{
    vec3 color = pc.params.w >= 0.0   ? map_scalar(v_scalar)
                 : pc.params.w > -1.5 ? v_color      // block colors
                                      : pc.color.rgb; // solid color
    const bool lighting = mod(pc.params.z, 2.0) > 0.5;
    const bool tint_back = pc.params.z > 1.5;
    if (tint_back && !gl_FrontFacing)
    {
        // seen from behind: a flipped cell on a closed, outward oriented surface
        color = mix(color, vec3(1.0, 0.0, 0.85), 0.65);
    }
    if (lighting && dot(v_normal, v_normal) > 0.0)
    {
        // Two-sided headlight: faces of surface cells have no inside / outside.
        float diffuse = abs(dot(normalize(v_normal), normalize(pc.light_dir.xyz)));
        color *= 0.25 + 0.75 * diffuse;
    }
    out_color = vec4(color, pc.light_dir.w);
}
