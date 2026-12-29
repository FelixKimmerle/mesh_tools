#version 450

layout(push_constant) uniform Push
{
    vec4 place[4];
    vec4 uv;
    vec4 params;
} pc;

layout(set = 0, binding = 0) uniform sampler2D picture; // premultiplied alpha, no mipmaps

layout(location = 0) in vec2 in_uv;
layout(location = 0) out vec4 out_color;

void main()
{
    // The mean over the pixel, so text does not flicker when the picture is shown smaller than it is.
    const vec2 dx = dFdx(in_uv) / 3.0, dy = dFdy(in_uv) / 3.0;
    vec4 sum = vec4(0.0);
    for (int i = -1; i <= 1; ++i)
    {
        for (int j = -1; j <= 1; ++j)
        {
            sum += textureLod(picture, in_uv + float(i) * dx + float(j) * dy, 0.0);
        }
    }
    sum /= 9.0;
    if (sum.a < 0.01)
    {
        discard; // (no depth there either)
    }
    out_color = vec4(sum.rgb / sum.a, sum.a * pc.params.x);
}
