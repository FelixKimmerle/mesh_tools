#version 450

layout(location = 0) in vec3 in_position;
layout(location = 1) in vec3 in_center; // center of the owning cell

// Must match DrawPushConstants in render/vertex_formats.hpp
layout(push_constant) uniform Push
{
    mat4 mvp;
    vec4 light_dir; // xyz: direction towards the light (model space)
    vec4 color;     // uniform color (edges / nodes)
    vec4 params;    // x: shrink factor, y: point size, z: lighting on/off
    vec4 depth;     // x: projection(2,3), y: pull towards the camera (fraction of distance),
                    // z: node diameter in px at eye depth 1 (0: fixed size), w: fade out below this size (px)
} pc;

layout(location = 0) out float out_alpha;

void main()
{
    vec3 p = in_center + (in_position - in_center) * pc.params.x;
    vec4 clip = pc.mvp * vec4(p, 1.0);

    // Pull the node towards the camera by a small fraction of its distance so it
    // wins against the edges ending in it. Scaling the eye-space position by s
    // keeps the screen position and maps to clip space as
    //   clip' = s * clip + (1 - s) * (0, 0, P[3][2], 0).
    // Being relative to the distance, this works at any zoom level / depth range.
    float s = 1.0 - pc.depth.y;
    gl_Position = s * clip + vec4(0.0, 0.0, (1.0 - s) * pc.depth.x, 0.0);

    // World-sized nodes: shrink with distance like the elements, up to the maximum size.
    float size = pc.depth.z > 0.0 ? min(pc.depth.z / max(clip.w, 1e-6), pc.params.y) : pc.params.y;
    float fade = pc.depth.w;
    out_alpha = fade > 0.0 ? smoothstep(0.5 * fade, fade, size) : 1.0;
    if (out_alpha <= 0.0)
        gl_Position = vec4(0.0, 0.0, 2.0, 1.0); // too small: clipped away
    gl_PointSize = max(size, 1.0);
}
