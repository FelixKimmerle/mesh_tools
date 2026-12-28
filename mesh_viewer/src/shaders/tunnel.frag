#version 450
#extension GL_GOOGLE_include_directive : require

// Beside the middle of the view, the room instead of the scene (RoomRenderer): the background with the grid on
// the floor. Must match TunnelPushConstants.
layout(push_constant) uniform Push
{
    vec4 axes[3];    // of the eye in the room: x right, y up, z back; w: where it is (x, y, z)
    vec4 image;      // middle and half size of the picture at depth 1
    vec4 background; // w: how much of the scene is hidden there
    vec4 line;       // w: opacity
    vec4 params;     // xy: from where to where it fades in (distance from the middle at depth 1),
                     // zw: 2 / size of the picture (pixels)
} pc;

layout(location = 0) out vec4 out_color;

// How much of a pixel lines at the whole numbers cover, `width` wide.
float lines(vec2 at, float width)
{
    const vec2 pixel = max(fwidth(at), vec2(1e-5));
    const vec2 off = abs(fract(at - 0.5) - 0.5) / pixel;
    const vec2 cover = clamp(0.5 * width / pixel + 0.5 - off, 0.0, 1.0) * clamp(2.0 - 8.0 * pixel, 0.0, 1.0);
    return max(cover.x, cover.y);
}

void main()
{
    const vec2 ndc = gl_FragCoord.xy * pc.params.zw - 1.0;
    const vec2 at = pc.image.xy + pc.image.zw * vec2(ndc.x, -ndc.y);
    const float hidden = pc.background.a * smoothstep(pc.params.x, pc.params.y, length(at));

    const vec3 eye = vec3(pc.axes[0].w, pc.axes[1].w, pc.axes[2].w);
    const vec3 ahead = pc.axes[0].xyz * at.x + pc.axes[1].xyz * at.y - pc.axes[2].xyz;
    // (computed everywhere: derivatives do not work beside a branch)
    const float t = eye.y / max(-ahead.y, 1e-3);
    const vec2 floor_at = eye.xz + t * ahead.xz;
    const float grid = lines(2.0 * floor_at, 0.012) * exp(-0.12 * t) * step(ahead.y, -1e-3);
    out_color = vec4(mix(pc.background.rgb, pc.line.rgb, pc.line.a * grid), hidden);
}
