// For picture_history.frag and picture_history_ms.frag, which define DEPTH_SAMPLER.
// Anti-aliasing over time (PictureHistory): this picture, drawn with everything shifted by a part of a pixel, is mixed
// into what the ones before it have shown at the same places of the scene.
layout(set = 0, binding = 0) uniform sampler2D picture; // values of a display; alpha: 1 where the scene is
layout(set = 1, binding = 0) uniform DEPTH_SAMPLER depths;
layout(set = 2, binding = 0) uniform sampler2D before; // the last result, with the same meaning

layout(push_constant) uniform Push
{
    vec4 there[3];     // from a pixel (x, y, 1) and 1 / its depth to its place in the last result: x, y, both times w
    vec2 from_depth;   // 1 / depth = x * (value in the depth buffer) + y
    vec2 shift;        // what the picture was shifted by, px
    vec2 size;         // of the picture, px
    vec2 size_before;  // and of the last one
    vec2 texel_before; // px -> texture coordinates of `before`
    float share;       // of this picture in the result
    float spread;      // how far a color may be from those around it now, in standard deviations
}
pc;

layout(location = 0) out vec4 result;

// Between the pixels without getting softer each time: Catmull-Rom in 5 reads (without the corners, which hardly
// count).
vec4 read_before(vec2 at)
{
    const vec2 c = floor(at - 0.5) + 0.5, f = at - c;
    const vec2 w0 = f * (-0.5 + f * (1.0 - 0.5 * f));
    const vec2 w1 = 1.0 + f * f * (-2.5 + 1.5 * f);
    const vec2 w2 = f * (0.5 + f * (2.0 - 1.5 * f));
    const vec2 w3 = f * f * (-0.5 + 0.5 * f);
    const vec2 w12 = w1 + w2;
    const vec2 last = pc.size_before - 0.5;
    const vec2 p0 = clamp(c - 1.0, vec2(0.5), last) * pc.texel_before;
    const vec2 p12 = clamp(c + w2 / w12, vec2(0.5), last) * pc.texel_before;
    const vec2 p3 = clamp(c + 2.0, vec2(0.5), last) * pc.texel_before;
    const float top = w12.x * w0.y, left = w0.x * w12.y, middle = w12.x * w12.y, right = w3.x * w12.y,
                bottom = w12.x * w3.y;
    const vec4 sum = top * textureLod(before, vec2(p12.x, p0.y), 0.0) +
                     left * textureLod(before, vec2(p0.x, p12.y), 0.0) + middle * textureLod(before, p12, 0.0) +
                     right * textureLod(before, vec2(p3.x, p12.y), 0.0) +
                     bottom * textureLod(before, vec2(p12.x, p3.y), 0.0);
    return sum / (top + left + middle + right + bottom);
}

void main()
{
    const ivec2 p = ivec2(gl_FragCoord.xy), last = ivec2(pc.size) - 1;
    const vec4 here = texelFetch(picture, p, 0);
    if (here.a < 0.5) // hands, the menu, the floor: they move in their own way and are drawn without the shift
    {
        result = vec4(here.rgb, 0.0);
        return;
    }
    // This picture at the middle of the pixel, and which colors there are around it. The nearest depth: the edge of
    // something moves with it, not with what is behind. Only of the scene, not of a hand or a line beside this pixel.
    vec3 sum = vec3(0.0), mean = vec3(0.0), squares = vec3(0.0);
    float weights = 0.0, count = 0.0, depth = 1.0;
    for (int y = -1; y <= 1; ++y)
    {
        for (int x = -1; x <= 1; ++x)
        {
            const ivec2 at = clamp(p + ivec2(x, y), ivec2(0), last);
            const vec4 there = texelFetch(picture, at, 0);
            if (there.a < 0.5)
                continue;
            const vec3 c = there.rgb;
            const vec2 away = vec2(x, y) + pc.shift;
            const float w = exp(-3.5 * dot(away, away));
            sum += w * c;
            weights += w;
            count += 1.0;
            mean += c;
            squares += c * c;
            if (((x ^ y) & 1) == 0)
            {
                depth = min(depth, texelFetch(depths, at, 0).r);
            }
        }
    }
    const vec3 now = sum / weights;
    mean /= count;
    const vec3 around = pc.spread * sqrt(max(squares / count - mean * mean, vec3(0.0)));

    const float near = pc.from_depth.x * depth + pc.from_depth.y;
    const vec4 at = vec4(p + 0.5, 1.0, near);
    const vec3 h = vec3(dot(pc.there[0], at), dot(pc.there[1], at), dot(pc.there[2], at));
    const vec2 there = h.xy / h.z;
    if (h.z <= 0.0 || any(lessThan(there, vec2(0.0))) || any(greaterThan(there, pc.size_before)))
    {
        result = vec4(now, 1.0); // it has just come into view
        return;
    }
    const vec4 old = read_before(there);
    const vec3 fitting = clamp(old.rgb, mean - around, mean + around); // (else things would leave trails)
    result = vec4(mix(now, fitting, old.a > 0.9 ? 1.0 - pc.share : 0.0), 1.0);
}
