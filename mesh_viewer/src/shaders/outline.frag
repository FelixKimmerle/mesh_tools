#version 450

// Screen-space outline of the selection mask: colors every pixel outside the
// mask that has a mask pixel within params.x pixels.
layout(set = 0, binding = 0) uniform sampler2D mask;

// Must match DrawPushConstants in render/vertex_formats.hpp
layout(push_constant) uniform Push
{
    mat4 mvp;
    vec4 light_dir; // xyz: direction towards the light (model space)
    vec4 color;     // uniform color (edges / nodes)
    vec4 params;    // x: shrink factor, y: point size, z: lighting on/off
    vec4 depth;     // x: projection(2,3), y: pull towards the camera (fraction of distance)
} pc;

layout(location = 0) out vec4 out_color;

void main()
{
    ivec2 p = ivec2(gl_FragCoord.xy);
    if (texelFetch(mask, p, 0).r > 0.5)
        discard; // inside: the fill pass covers it

    ivec2 size = textureSize(mask, 0);
    int r = int(pc.params.x + 0.5);
    float best = 1e9;
    for (int dy = -r; dy <= r; ++dy)
        for (int dx = -r; dx <= r; ++dx)
        {
            float d2 = float(dx * dx + dy * dy);
            if (d2 > float(r * r) || d2 >= best)
                continue;
            ivec2 q = clamp(p + ivec2(dx, dy), ivec2(0), size - 1);
            if (texelFetch(mask, q, 0).r > 0.5)
                best = d2;
        }
    if (best > 1e8)
        discard;

    // Slightly soft outer edge.
    float d = sqrt(best);
    float alpha = clamp(pc.params.x + 0.5 - d, 0.0, 1.0);
    out_color = vec4(pc.color.rgb, pc.color.a * alpha);
}
