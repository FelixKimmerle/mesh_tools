// Shading of surfaces (surface.frag, cell_surface.frag): color map lookup, block / solid
// colors, back-face tint and a two-sided headlight. Include after draw_push.glsl.

// Color map lookup table (render/color_map_texture.hpp): one row per color map,
// texels [0, w-1) map t = 0 ... 1, the last texel is the NaN color.
layout(set = 0, binding = 0) uniform sampler2D color_maps;

layout(location = 0) out vec4 out_color;

// Back faces lose against front faces close in front of them. All surfaces get a slope-scaled
// depth bias (viewport_renderer.cpp: edges on top of them must not z-fight), so a steep front face
// at a rim (seen nearly edge-on) is pushed back by up to a few pixels' worth of its depth change,
// and the flatter back face just behind it would win a strip along the edge: magenta lines with
// the back-face tint. Back faces are pushed further back: by `back_face_push_px` pixel sizes at
// their eye depth (depth.y: pixel size at eye depth 1), enough for front faces up to ~85 degrees.
// They still show wherever no front face is close in front (a flipped cell).
// depth_greater: early depth tests stay on.
layout(depth_greater) out float gl_FragDepth;
const float back_face_push_px = 30.0;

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

// `normal` in model space, any length and orientation (zero: no lighting). `front`: the face is
// seen from its front side (gl_FrontFacing, or outward for faces of volume cells in the exploded
// view: cell_surface.frag); back faces get the tint and are pushed back in depth.
void shade_surface(vec3 normal, vec3 block_color, float scalar, bool front)
{
    vec3 color = pc.params.w >= 0.0   ? map_scalar(scalar)
                 : pc.params.w > -1.5 ? v_color      // block colors
                                      : pc.color.rgb; // solid color
    const bool lighting = mod(pc.params.z, 2.0) > 0.5;
    const bool tint_back = pc.params.z > 1.5;
    if (tint_back && !front)
    {
        // seen from behind: a flipped cell on a closed, outward oriented surface
        color = mix(color, vec3(1.0, 0.0, 0.85), 0.65);
    }
    if (lighting && dot(normal, normal) > 0.0)
    {
        // Two-sided headlight: faces of surface cells have no inside / outside.
        float diffuse = abs(dot(normalize(normal), normalize(pc.light_dir.xyz)));
        color *= 0.25 + 0.75 * diffuse;
    }
    out_color = vec4(color, pc.light_dir.w);
    gl_FragDepth = gl_FragCoord.z;
    if (!front)
    {
        // eye depth w -> s * w; in depth (perspective, depth.x = P[3][2], gl_FragCoord.w = 1 / w):
        // z' = z - P[3][2] / w * (1 - 1 / s)
        float s = 1.0 + back_face_push_px * pc.depth.y;
        gl_FragDepth = clamp(gl_FragCoord.z - pc.depth.x * gl_FragCoord.w * (1.0 - 1.0 / s), gl_FragCoord.z, 1.0);
    }
}
